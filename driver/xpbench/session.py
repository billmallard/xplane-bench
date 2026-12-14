# SPDX-License-Identifier: Apache-2.0
"""Fly one scenario profile in X-Plane, unattended, and leave a run directory.

    python -m xpbench.session PROFILE.yaml [--aircraft sr22] [--runs runs]

The run directory holds: the profile, flight.json, plan.fms, timeline.jsonl
(what the driver did and saw, with reasons), truth.jsonl (X-Plane's own
position and navigator at 5 Hz, written by the plugin), and result.json.

Flying rules learned the hard way (SIM0, 2026-10-28):
  * power is the driver's job: the plugin holds a target IAS on the throttle
    before altitude hold is engaged -- altitude hold without it stalls the
    aircraft;
  * the autopilot is engaged only after the sim is unpaused, with joystick
    input overridden so a connected yoke cannot interfere;
  * the plugin's guard pauses the sim on low airspeed, servo drop, or ground
    contact; the driver then ends the session and reports why, rather than
    letting X-Plane crash and silently reset the flight.

An **external-controller session** (``controller={"kind": "external", ...}``,
AFC8b) is the same air start with X-Plane's autopilot left off, so something
outside the sim -- ArduPlane SITL on the Beelink -- flies the aircraft:
  * X-Plane's network data output (``X-Plane.prf`` slot ``data_out_slot``,
    measured as slot 42 on 2026-12-14) is pointed at ``data_out`` for this
    launch only. SITL sends nothing until a DATA packet arrives, and that slot
    otherwise targets the Pi 5, where nothing listens;
  * after the climb to speed the sim is paused, the throttle hold is released
    and the servo guard stays off (the low-airspeed and ground guards stay on,
    and the driver's 500 ft MSL floor);
  * the sim then holds paused until the requester releases it (``release``),
    because SITL writes full-deflection yoke ratios for about 2 s as it boots;
  * the session flies until ``max_s``, which for this kind is the normal end.
"""
import argparse
import datetime as dt
import json
import math
import os
import shutil
import sys
import time
import traceback

from . import fmsplan
from .navdata import NavData, bearing, offset
from .profile import AIRCRAFT, load
from .xplane import TRIPPED, Launcher, XPlaneError

FT_PER_M = 3.28084


def xtk_nm(p, a, b):
    """Signed cross-track of p from the great circle a->b, nm, + = right of course."""
    R = 3440.065
    d13 = _dist(a, p) / R
    t13 = math.radians(bearing(a, p))
    t12 = math.radians(bearing(a, b))
    return math.asin(math.sin(d13) * math.sin(t13 - t12)) * R


def _dist(a, b):
    la1, lo1, la2, lo2 = map(math.radians, (a[0], a[1], b[0], b[1]))
    h = math.sin((la2 - la1) / 2) ** 2 + math.cos(la1) * math.cos(la2) * math.sin((lo2 - lo1) / 2) ** 2
    return 2 * 3440.065 * math.asin(math.sqrt(h))


# Climb speed control (SIM3, Bill 2026-10-29 on AER-809): fly a climb the way a
# pilot flies a missed -- full power, pitch for climb speed, take the rate that
# results. The autopilot here only offers VS, so the driver pitches for speed by
# stepping the commanded rate: down while IAS sags under the target, back up
# (never past the requested rate) once it recovers.
CLIMB_BAND_KT = 3.0     # dead band around the speed target
CLIMB_STEP_FPM = 100.0  # one adjustment
CLIMB_MIN_FPM = 200.0   # never command less than this while climbing
CLIMB_ADJUST_S = 3.0    # at most one adjustment this often


def climb_rate(cmd_fpm, max_fpm, ias, target_kias):
    """Next commanded climb rate for one speed-control step (pure, testable).
    Returns ``cmd_fpm`` unchanged inside the dead band."""
    if ias < target_kias - CLIMB_BAND_KT and cmd_fpm > CLIMB_MIN_FPM:
        return max(CLIMB_MIN_FPM, cmd_fpm - CLIMB_STEP_FPM)
    if ias > target_kias + CLIMB_BAND_KT and cmd_fpm < max_fpm:
        return min(max_fpm, cmd_fpm + CLIMB_STEP_FPM)
    return cmd_fpm


# Logged during climbs: SIM3 asks why the full-power SR22 made only ~700 fpm
# at 87 kt (well under book), and the truth log records none of these.
CONFIG_REFS = {
    "flaps": "sim/cockpit2/controls/flap_handle_deploy_ratio",
    "weight_kg": "sim/flightmodel/weight/m_total",
    "rpm": "sim/cockpit2/engine/indicators/engine_speed_rpm",
    "prop_rpm": "sim/cockpit2/engine/indicators/prop_speed_rpm",
    "map_inhg": "sim/cockpit2/engine/indicators/MPR_in_hg",
    "throttle": "sim/cockpit2/engine/actuators/throttle_ratio_all",
    "prop": "sim/cockpit2/engine/actuators/prop_ratio_all",
    "mixture": "sim/cockpit2/engine/actuators/mixture_ratio_all",
}

# External-controller sessions (AFC8b). The slot was measured on 2026-12-14:
# with Bill's preferences unchanged, DATA reached the Pi 5 on UDP 49001 from
# slot 42 and nothing reached the Beelink. On 2026-12-14 Bill's slot 42 was
# retargeted to the Beelink gateway's 49001; a session still edits and restores it.
DATA_OUT_SLOT = 42
HOLD_S = 900            # default wait, paused, for the controller's go
HOLD_MAX_S = 1800
FLOOR_FT_MSL = 500      # the driver's altitude guard, as in the coupled kinds
STATUS_EVERY_S = 30     # a timeline row this often while the controller flies


def parse_controller(c):
    """``None`` for an X-Plane-autopilot session, else the checked
    external-controller settings. Raises ValueError on anything else, so a
    bad request is refused at submit time, not at the air start."""
    if not c:
        return None
    if not isinstance(c, dict) or c.get("kind") != "external":
        raise ValueError('controller must be {"kind": "external", "data_out": "HOST:PORT", ...}')
    host, _, port = str(c.get("data_out", "")).rpartition(":")
    parts = host.split(".")
    if len(parts) != 4 or not all(p.isdigit() and 0 <= int(p) <= 255 for p in parts):
        raise ValueError("controller.data_out must be an IPv4 HOST:PORT, e.g. 10.110.10.241:49005")
    if not port.isdigit() or not 1024 <= int(port) <= 65535:
        raise ValueError("controller.data_out port must be 1024-65535")
    hold_s = float(c.get("hold_s", HOLD_S))
    if not 0 < hold_s <= HOLD_MAX_S:
        raise ValueError(f"controller.hold_s must be 1-{HOLD_MAX_S}")
    slot = int(c.get("data_out_slot", DATA_OUT_SLOT))
    rate = int(c.get("data_rate_hz", 50))
    if not 1 <= rate <= 99:
        raise ValueError("controller.data_rate_hz must be 1-99")
    return {"kind": "external", "data_out": f"{host}:{int(port)}", "hold_s": hold_s,
            "data_out_slot": slot, "data_rate_hz": rate}


def data_out_prefs(controller):
    """The ``X-Plane.prf`` lines that send network data output to the
    controller's host and port for one launch."""
    host, _, port = controller["data_out"].rpartition(":")
    n = controller["data_out_slot"]
    return {f"_snd_use_ip_{n}": "1", f"_snd_ip_str_{n}": host, f"_snd_pt_str_{n}": port}


class Session:
    def __init__(self, profile_path, aircraft="sr22", runs="runs", xplane_root=r"C:\X-Plane 12",
                 requester="cli", issue=None, controller=None):
        self.p = load(profile_path)
        self.controller = parse_controller(controller)
        self.external = self.controller is not None
        self.ac = AIRCRAFT[aircraft]
        self.aircraft = aircraft
        stamp = dt.datetime.now(dt.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        self.dir = os.path.abspath(os.path.join(runs, f"{stamp}-{self.p.name}"))
        os.makedirs(self.dir, exist_ok=True)
        shutil.copy2(profile_path, os.path.join(self.dir, "profile.yaml"))
        self.nav = NavData(xplane_root)
        self.launcher = Launcher(xplane_root, log=self.note)
        self.requester, self.issue = requester, issue
        self.xp = None
        self.kias = None  # current speed target, set by speed()
        self.should_stop = lambda: False
        self.should_release = lambda: False   # external kind: the requester's go
        self.on_phase = lambda phase: None    # the service shows it at /sessions/{id}
        self.t0 = time.time()
        self.result = {"profile": self.p.name, "aircraft": aircraft, "requester": requester,
                       "issue": issue, "run_dir": self.dir, "controller": self.controller,
                       "xplane_nav_cycle": self.nav.cycle, "profile_cifp_cycle": self.p.cifp_cycle,
                       "events": {}, "sequence": [], "outcome": None, "reason": None}
        self._tl = open(os.path.join(self.dir, "timeline.jsonl"), "a", encoding="utf-8")

    # ---- logging -------------------------------------------------------------
    def note(self, msg, **kw):
        row = {"t": round(time.time() - self.t0, 1), "msg": msg, **kw}
        self._tl.write(json.dumps(row) + "\n")
        self._tl.flush()
        print(f"[{row['t']:7.1f}] {msg}" + (f" {kw}" if kw else ""), flush=True)

    # ---- autopilot helpers ---------------------------------------------------
    def set_bug(self, hdg_mag):
        """The plugin walks the bug there with heading_up/down (a direct write
        can make HDG mode turn the long way round)."""
        self.xp.set("xpbench/ap/bug_target", float(hdg_mag % 360))

    def steer_track(self, trk_mag, st):
        """Hold a magnetic *track*: correct the bug by the current wind
        correction angle (X-Plane's live weather is not calm)."""
        psi_true = self.xp.get("sim/flightmodel/position/psi")
        wca = (st["trk"] - psi_true + 540) % 360 - 180
        self.set_bug(trk_mag - wca)

    def hdg_mode(self):
        self.xp.cmd("sim/autopilot/heading_sync")
        self.set_bug(self.xp.get("sim/cockpit2/autopilot/heading_dial_deg_mag_pilot"))
        if self.xp.get("sim/cockpit2/autopilot/heading_mode") != 1:
            self.xp.cmd("sim/autopilot/heading")

    def nav_mode(self):
        self.xp.set("xpbench/ap/bug_target", -1.0)
        self.xp.set("sim/cockpit2/radios/actuators/HSI_source_select_pilot", 2)  # GPS
        if self.xp.get("sim/cockpit2/autopilot/heading_mode") != 2:
            self.xp.cmd("sim/autopilot/NAV")

    def goto_alt(self, alt_ft, fpm, max_fpm=None):
        """Climb or descend to ``alt_ft`` at ``fpm`` with altitude capture armed.
        In a climb, ``supervise_vertical`` then trims the rate for the speed
        target, up to ``max_fpm`` (default ``fpm``).

        Order matters (learned 2026-10-28): ``alt_vs`` engages VS at the
        *current* vertical speed, so the rate is written after the command,
        never before -- otherwise the aircraft keeps its old rate and flies
        straight through (or away from) the armed altitude."""
        cur = self.xp.get("sim/flightmodel/position/elevation") * FT_PER_M
        self.xp.set("sim/cockpit2/autopilot/altitude_dial_ft", float(alt_ft))
        self.vert = {"alt": float(alt_ft), "fpm": abs(max_fpm or fpm), "cmd": abs(fpm),
                     "climb": alt_ft > cur, "t": time.time(), "wrong_since": None,
                     "adjusted": 0.0, "logged": 0.0}
        if abs(cur - alt_ft) < 60:
            if self.xp.get("sim/cockpit2/autopilot/altitude_hold_status") != 2:
                self.xp.cmd("sim/autopilot/altitude_hold")
            return
        self.xp.cmd("sim/autopilot/alt_vs")
        time.sleep(0.5)
        self.xp.set("sim/cockpit2/autopilot/vvi_dial_fpm", float(abs(fpm) if alt_ft > cur else -abs(fpm)))
        self.note("vertical", to_ft=alt_ft, fpm=fpm, from_ft=round(cur))
        if self.vert["climb"]:
            self.log_config("climb start")

    def log_config(self, why):
        """Flaps, weight, power settings into the timeline (first engine only)."""
        row = {}
        for key, ref in CONFIG_REFS.items():
            try:
                v = self.xp.get(ref)
                v = v[0] if isinstance(v, list) else v
                row[key] = round(float(v), 3)
            except Exception:
                row[key] = None
        self.note(f"config ({why})", **row)

    def supervise_vertical(self, st):
        """Pitch for the speed target in a climb; re-command if the aircraft
        moves away from the armed altitude for 5 s."""
        v = getattr(self, "vert", None)
        if not v or st["alt_status"] == 2:
            return
        now = time.time()
        if v["climb"] and self.kias and now - v["adjusted"] >= CLIMB_ADJUST_S:
            new = climb_rate(v["cmd"], v["fpm"], st["ias"], self.kias)
            if new != v["cmd"]:
                v["cmd"], v["adjusted"] = new, now
                self.xp.set("sim/cockpit2/autopilot/vvi_dial_fpm", float(new))
                self.note("climb rate trimmed for speed", fpm=new, ias=round(st["ias"]), target=self.kias)
        if v["climb"] and now - v["logged"] >= 15:
            v["logged"] = now
            self.log_config("climbing")
        err = v["alt"] - st["alt_ft"]
        wrong = abs(err) > 100 and (err * st["vs_fpm"] < 0 or abs(st["vs_fpm"]) < 0.3 * v["cmd"])
        if not wrong:
            v["wrong_since"] = None
            return
        v["wrong_since"] = v["wrong_since"] or now
        if now - v["wrong_since"] >= 5:
            self.note("vertical not converging -- re-commanding", alt_ft=round(st["alt_ft"]),
                      vs=round(st["vs_fpm"]), target=v["alt"])
            self.goto_alt(v["alt"], v["cmd"], max_fpm=v["fpm"])

    def speed(self, kias):
        self.kias = float(kias)
        self.xp.set("xpbench/speed/target_kias", float(kias))

    # ---- the flight ------------------------------------------------------------
    def _expand_route(self, near):
        """The profile's en-route items as plan entries (ident, kind, via, lat,
        lon), every airway expanded to the fixes it passes through."""
        out = []
        for item in self.p.enroute:
            if item["kind"] == "waypoint":
                lat, lon, kind = self.nav.point(item["fix"], near=near)
                out.append((item["fix"], kind, "DRCT", lat, lon))
                near = (lat, lon)
                continue
            for ident, region in self.nav.airway(item["id"], out[-1][0], item["exit"])[1:]:
                lat, lon, kind = self.nav.point(ident, near=near, region=region)
                out.append((ident, kind, item["id"], lat, lon))
                near = (lat, lon)
        return out

    def setup(self):
        p, nav = self.p, self.nav
        if p.cifp_cycle and p.cifp_cycle != nav.cycle:
            self.note("nav cycle mismatch: X-Plane flies its own data", xplane=nav.cycle, profile=p.cifp_cycle)
        self.app = nav.approach(p.airport, p.approach, p.transition) if p.approach else None
        self.legs = [l.fix for l in self.app.legs] if self.app else []
        dep = p.departure or ("KSBA" if p.airport != "KSBA" else "KSMX")
        dep_pos = nav.runway(dep, self._any_rwy(dep))
        self.route = self._expand_route(dep_pos) if p.enroute else []
        route_ids = [r[0] for r in self.route]
        self.start_route_idx = self.start_idx = None
        if p.start_fix in route_ids:
            # start on the en-route part, inbound to that fix along the route
            k = self.start_route_idx = route_ids.index(p.start_fix)
            fix_ll = self.route[k][3:5]
            prev_ll = self.route[k - 1][3:5] if k else dep_pos
            self.note("route", fixes=route_ids, start_at=p.start_fix)
        else:
            if not self.app:
                raise XPlaneError(f"start fix {p.start_fix} is not on the route {route_ids}")
            i = self.start_idx = self.app.index_of(p.start_fix)
            prev, fix = self.app.legs[i - 1], self.app.legs[i]
            prev_ll, fix_ll = (prev.lat, prev.lon), (fix.lat, fix.lon)
        crs = bearing(prev_ll, fix_ll)
        start = offset(fix_ll, (crs + 180) % 360, p.start_before_nm)
        flight = {"aircraft": {"path": self.ac["path"]},
                  "lle_air_start": {"latitude": start[0], "longitude": start[1],
                                    "elevation_in_meters": p.start_alt_ft / FT_PER_M,
                                    "heading_true": crs,
                                    "speed_in_meters_per_second": self.ac["cruise_kias"] * 0.514444}}
        self.xp = self.launcher.start(
            flight, self.dir, prefs_edit=data_out_prefs(self.controller) if self.external else None)
        xp = self.xp
        # power first; the air start only initialises on the first unpaused
        # frame, so let it fly a moment, then pause to set everything up
        xp.set("sim/operation/override/override_joystick", 1)
        xp.set("xpbench/guard/min_kias", 0.0)
        xp.cmd("xpbench/guard/reset")
        self.speed(self.ac["cruise_kias"])
        # the first unpause after launch is the slow one (cold start: X-Plane
        # was still settling 30 s after it began flying, 2026-10-29 04:00Z)
        # and the first climb to speed can be slow too: on 2026-11-18 the first
        # launch after the 12.4.4 update took 68 s to fly and then failed a 60 s
        # speed wait. 180 s covers a slow cold start; the timeline keeps the
        # real times so a creeping start shows before it fails again.
        t_unpause = time.time()
        xp.pause(False, wait_s=120)
        t_speed = xp.wait_flying(0.8 * self.ac["cruise_kias"], wait_s=180)
        self.note("up to speed", unpause_s=round(time.time() - t_unpause - t_speed, 1),
                  speed_s=round(t_speed, 1))
        xp.pause(True)
        if xp.stalls:
            # X-Plane stopped answering for a while as it settled (SIM3c); kept
            # so the timeline shows how often, and the wait budget absorbed it
            self.note("web api stalls", n=xp.stalls)
        if self.external:
            # the controller flies headings and altitudes it is sent; X-Plane's
            # navigator and plan play no part, so none is loaded
            self._start_truth_log()
            return
        # flight plan
        rwy = next((l.fix for l in self.app.legs if l.fix.startswith("RW")), None) if self.app else None
        dest_pos = nav.runway(p.airport, rwy or self._any_rwy(p.airport))
        if self.route:
            plan = fmsplan.route_plan(nav.cycle, dep, dep_pos, p.airport, dest_pos, self.route,
                                      p.approach, p.transition, rwy)
        else:
            plan = fmsplan.approach_plan(nav.cycle, dep, dep_pos, p.airport, dest_pos,
                                         p.approach, p.transition, rwy)
        with open(os.path.join(self.dir, "plan.fms"), "w") as f:
            f.write(plan)
        xp.set_str("xpbench/fms/plan_in", plan)
        xp.cmd("xpbench/fms/load")
        time.sleep(4)
        if self.app:
            loaded = self.entries("A")
            self.note("fms loaded", approach=loaded)
            want = [l for l in self.legs if l]
            if [x for x in loaded if x and not x.startswith("(")] != want:
                raise XPlaneError(f"X-Plane's approach {loaded} differs from the CIFP legs {want}")
        if self.route:
            primary = self.entries("P")
            self.note("fms loaded (en route)", primary=primary)
            want = [dep] + route_ids + [p.airport]
            if primary != want:
                raise XPlaneError(f"X-Plane's primary plan {primary} differs from the route {want}")
        if self.start_route_idx is not None:
            xp.set("xpbench/fms/plan_sel", 0)
            xp.set("xpbench/fms/dest", self.start_route_idx + 1)  # entry 0 is the departure airport
        else:
            xp.set("xpbench/fms/plan_sel", 2)
            xp.set("xpbench/fms/dest", self.start_idx)
        self._start_truth_log()

    def _start_truth_log(self):
        self.xp.set_str("xpbench/log/path", os.path.join(self.dir, "truth.jsonl"))
        self.xp.cmd("xpbench/log/start")

    def _any_rwy(self, apt):
        with open(os.path.join(self.nav.cifp_dir, f"{apt}.dat"), encoding="latin-1") as f:
            for line in f:
                if line.startswith("RWY:"):
                    return line[4:].split(",")[0].strip()
        raise KeyError(apt)

    def entries(self, tag):
        for plan in self.xp.get_str("xpbench/fms/entries").split(";"):
            t, _, body = plan.partition("|")
            if t == tag:
                return [e.split(":")[1] for e in body.split(",")] if body else []
        return []

    def engage(self):
        xp = self.xp
        xp.set("sim/cockpit2/autopilot/altitude_dial_ft", self.p.start_alt_ft)
        xp.pause(False)
        xp.wait_flying(0.8 * self.ac["cruise_kias"])
        xp.cmd("sim/autopilot/servos_on")
        self.hdg_mode()
        time.sleep(0.5)
        if xp.get("sim/cockpit2/autopilot/altitude_hold_status") != 2:
            xp.cmd("sim/autopilot/altitude_hold")
        self.nav_mode()
        for _ in range(30):
            time.sleep(1)
            st = xp.state()
            if st["servos"] == 1 and st["hmode"] == 2:
                break
        st = xp.state()
        if not (st["servos"] == 1 and st["hmode"] == 2):
            raise XPlaneError(f"autopilot did not couple: servos={st['servos']} hmode={st['hmode']}")
        xp.set("xpbench/guard/min_kias", float(round(1.3 * self.ac["vs0"])))
        xp.set("xpbench/guard/watch_servos", 1)
        xp.set("xpbench/guard/watch_ground", 1)
        self.note("autopilot coupled to GPS", ias=round(st["ias"]), alt_ft=round(st["alt_ft"]))

    def fly_enroute(self):
        """Fly the en-route entries on the primary plan, coupled to GPSS.

        Returns (outcome, reason) to end the session -- after ``end.after_fix``,
        at the end of a route with no procedure, or on a guard -- or None once
        the last en-route fix is behind, after activating the approach for
        ``fly()``. The approach is activated by the driver, as a pilot would,
        rather than relying on X-Plane to move from the primary plan into the
        approach plan on its own."""
        p, xp = self.p, self.xp
        ids = [r[0] for r in self.route]
        last = len(ids)                       # primary-plan index of the last en-route entry
        end_k = ids.index(p.end_after_fix) + 1 if p.end_after_fix in ids else None
        last_dest, dme_hist = None, []
        while True:
            time.sleep(1.0)
            st = xp.state()
            now = time.time()
            if st["tripped"]:
                return "aborted", TRIPPED.get(int(st["tripped"]), "guard")
            if now - self.t_fly > p.max_s:
                return "timeout", f"max_s {p.max_s} reached"
            if self.should_stop():
                return "cancelled", "cancelled by the requester"
            self.supervise_vertical(st)
            dest = int(st["dest"])
            coupled = st["hmode"] == 2
            if dest != last_dest:
                name = ids[dest - 1] if 1 <= dest <= last else p.airport
                self.note("sequence", plan="primary", dest=dest, fix=name)
                self.result["sequence"].append({"t": round(now - self.t0, 1), "plan": "primary",
                                                "dest": dest, "fix": name})
                last_dest, dme_hist = dest, []
            if end_k is not None and dest > end_k:
                return "complete", None
            if dest > last:
                if not self.app:
                    return "complete", None
                xp.set("xpbench/fms/plan_sel", 2)
                xp.set("xpbench/fms/direct_to", 0)
                self.note("approach activated", direct_to=self.app.legs[0].fix)
                return None
            # flying away from the active entry while coupled: not navigating
            dme_hist.append((now, st["dme_nm"], coupled))
            dme_hist[:] = [h for h in dme_hist if now - h[0] <= 60]
            if coupled and len(dme_hist) > 50 and all(h[2] for h in dme_hist) \
                    and st["dme_nm"] - dme_hist[0][1] > 1.0:
                return "aborted", f"flying away from {ids[dest - 1] if 1 <= dest <= last else dest} for 60 s while coupled"
            if st["alt_ft"] < 500:
                xp.pause(True)
                return "aborted", f"below 500 ft MSL ({st['alt_ft']:.0f})"

    def fly(self):
        p, xp, legs = self.p, self.xp, self.app.legs
        faf = next(i for i, l in enumerate(legs) if l.role == "FAF")
        map_i = next(i for i, l in enumerate(legs) if l.role == "MAP")
        first_missed_fix = next(i for i, l in enumerate(legs) if l.missed and l.fix)
        events = {e["id"]: {"spec": e, "state": "wait", "t": None} for e in p.events}
        order = [e["id"] for e in p.events]
        last_dest, leg_t = None, time.time()
        t_map, missed_flown = None, False
        offset_ctl = None
        vert_done = set()
        dme_hist, from_since, abeam_done = [], None, set()
        t_start = self.t_fly
        while True:
            time.sleep(1.0)
            st = xp.state()
            now = time.time()
            if st["tripped"]:
                return "aborted", TRIPPED.get(int(st["tripped"]), "guard")
            if now - t_start > p.max_s:
                return "timeout", f"max_s {p.max_s} reached"
            if self.should_stop():
                return "cancelled", "cancelled by the requester"
            self.supervise_vertical(st)
            dest = int(st["app_dest"])
            coupled = st["hmode"] == 2
            # passed abeam the active fix without X-Plane sequencing it (it was
            # off course in HDG mode): go direct to it, so the next leg starts
            in_hold = 0 <= dest < len(legs) and legs[dest].path == "HM"
            if coupled and int(st["fromto"]) == 2 and not in_hold and 0 <= dest < len(legs) and legs[dest].fix:
                from_since = from_since or now
                if now - from_since >= 10 and dest not in abeam_done:
                    abeam_done.add(dest)
                    xp.set("xpbench/fms/direct_to", dest)
                    self.note("passed abeam without sequencing -- direct to", fix=legs[dest].fix)
            else:
                from_since = None
            # flying away from the active waypoint while coupled: not navigating
            dme_hist.append((now, st["dme_nm"], dest, coupled))
            dme_hist[:] = [h for h in dme_hist if now - h[0] <= 60]
            if (coupled and not in_hold and len(dme_hist) > 50 and all(h[2] == dest and h[3] for h in dme_hist)
                    and st["dme_nm"] - dme_hist[0][1] > 1.0):
                return "aborted", f"flying away from {legs[dest].fix or dest} for 60 s while coupled"
            if dest != last_dest:
                name = legs[dest].fix if 0 <= dest < len(legs) else "?"
                self.note("sequence", dest=dest, fix=name or f"(leg {legs[dest].path})")
                self.result["sequence"].append({"t": round(now - self.t0, 1), "dest": dest, "fix": name})
                last_dest, leg_t = dest, now

            # vertical profile: hold the start altitude to the FAF, then step down
            if dest == faf and "faf" not in vert_done:
                vert_done.add("faf")
                self.goto_alt(2200, 500)
            if faf < dest <= map_i and "final" not in vert_done:
                vert_done.add("final")
                self.speed(self.ac["approach_kias"])
                self.goto_alt(1000, 600)

            # MAP: X-Plane may suspend there; we go missed missed_after_map_s later
            if t_map is None and (dest > map_i or (dest == map_i and st["dme_nm"] < 0.2)):
                t_map = now
                self.note("MAP", dme_nm=round(st["dme_nm"], 2))
            if t_map and not missed_flown and now - t_map >= p.missed_after_map_s:
                missed_flown = True
                self.speed(self.ac["climb_kias"])
                self.goto_alt(4000, 700)
                if dest <= first_missed_fix - 1 or dest == map_i:
                    xp.set("xpbench/fms/direct_to", first_missed_fix)
                self.note("missed approach", direct_to=legs[first_missed_fix].fix)
                self.nav_mode()

            # events, in profile order
            for eid in order:
                ev = events[eid]
                if ev["state"] != "wait":
                    continue
                at = ev["spec"].get("at", {})
                ready = False
                if "leg" in at:
                    a, b = at["leg"].split("-")
                    ready = (0 < dest < len(legs) and legs[dest].fix == b and legs[dest - 1].fix in (a, "")
                             and now - leg_t >= at.get("after_s", 0)) or (
                        legs[dest].fix == b and a == legs[first_missed_fix].fix and missed_flown
                        and now - leg_t >= at.get("after_s", 0))
                elif "after" in at:
                    ready = events[at["after"]]["state"] == "done"
                elif "hold_at" in at:
                    ready = legs[dest].path == "HM" or (dest < len(legs) and legs[dest].fix == at["hold_at"]
                                                        and st["dme_nm"] < 0.3)
                if ready:
                    ev["state"], ev["t"] = "run", now
                    self.note("event start", id=eid, do=ev["spec"]["do"])
                break  # strictly one event at a time

            for eid in order:
                ev = events[eid]
                if ev["state"] != "run":
                    continue
                do = ev["spec"]["do"]
                if "offset_nm" in do:
                    done = self.step_offset(ev, do, st, dest)
                elif "hold_min" in do:
                    done = now - ev["t"] >= do["hold_min"] * 60
                else:
                    self.note("event kind not supported in v0 -- skipped", id=eid)
                    done = True
                if done:
                    ev["state"] = "done"
                    self.result["events"][eid] = {"start": round(ev["t"] - self.t0, 1),
                                                  "end": round(now - self.t0, 1)}
                    self.note("event done", id=eid)
            if p.end_after_event and events.get(p.end_after_event, {}).get("state") == "done":
                return "complete", None
            if st["alt_ft"] < 500:
                xp.pause(True)
                return "aborted", f"below 500 ft MSL ({st['alt_ft']:.0f})"

    def step_offset(self, ev, do, st, dest):
        """Fly to ``offset_nm`` right (+) / left (-) of the active leg in HDG
        mode, hold ``hold_s``; offset 0 re-couples GPSS and is done on capture."""
        legs = self.app.legs
        a, b = legs[dest - 1], legs[dest]
        if not a.fix:  # leg from a fixless leg (e.g. after CA): use the fix before that
            a = legs[dest - 2]
        x = xtk_nm((st["lat"], st["lon"]), (a.lat, a.lon), (b.lat, b.lon))
        dtk = st["gps_crs_mag"]
        target = float(do["offset_nm"])
        c = ev.setdefault("ctl", {"phase": "intercept"})
        if c["phase"] == "intercept":
            if "began" not in c:
                c["began"] = True
                self.hdg_mode()
            err = target - x
            if abs(err) <= 0.15:
                if target == 0.0:
                    self.nav_mode()
                    c["phase"] = "recouple"
                else:
                    self.steer_track(dtk, st)
                    c["phase"], c["t_hold"] = "hold", time.time()
                self.note("offset reached", target=target, xtk=round(x, 3))
            else:
                # 45 deg intercept, easing to 20 deg inside 0.4 nm
                self.steer_track(dtk + math.copysign(45 if abs(err) > 0.4 else 20, err), st)
            return False
        if c["phase"] == "hold":
            # track-hold on the offset line: 20 deg per nm of error, at most 20 deg
            corr = max(-20.0, min(20.0, -20.0 * (x - target)))
            self.steer_track(dtk + corr, st)
            return time.time() - c["t_hold"] >= do.get("hold_s", 0)
        if c["phase"] == "recouple":
            return st["hmode"] == 2

    # ---- external controller (AFC8b) ---------------------------------------------
    def hand_over(self):
        """Paused, after the climb to speed: give the aircraft to the outside
        controller. X-Plane's autopilot is never engaged in this kind."""
        xp = self.xp
        self.speed(0.0)   # <= 0 turns the plugin's throttle hold off
        xp.set("sim/network/dataout/network_data_rate", self.controller["data_rate_hz"])
        xp.set("xpbench/guard/watch_servos", 0)
        xp.set("xpbench/guard/min_kias", float(round(1.3 * self.ac["vs0"])))
        xp.set("xpbench/guard/watch_ground", 1)
        xp.cmd("xpbench/guard/reset")
        self.note("handed over: X-Plane autopilot off, throttle hold off, servo guard off",
                  data_out=self.controller["data_out"], slot=self.controller["data_out_slot"],
                  data_rate_hz=self.controller["data_rate_hz"])

    def hold_for_controller(self):
        """Stay paused until the requester releases the session (its
        controller is running and has settled), or give up after hold_s.
        Returns None on release, else (outcome, reason)."""
        hold_s = self.controller["hold_s"]
        self.on_phase("holding")
        self.note("holding paused for the external controller", hold_s=hold_s)
        t0 = time.time()
        while True:
            # a release is honoured before the timeout is judged, so one that
            # came in before the hold began is never lost to the clock
            if self.should_stop():
                return "cancelled", "cancelled by the requester"
            if self.should_release():
                self.note("released by the requester", waited_s=round(time.time() - t0, 1))
                return None
            if time.time() - t0 >= hold_s:
                return "aborted", f"the controller did not release the hold within {hold_s:.0f} s"
            time.sleep(1.0)

    def fly_external(self):
        """Unpause and let the controller fly until max_s, ending early on a
        guard, the altitude floor or a cancel. A status row every
        STATUS_EVERY_S keeps the timeline readable without the truth log."""
        xp, p = self.xp, self.p
        self.on_phase("flying")
        xp.pause(False)
        self.t_fly = t_status = time.time()
        self.note("unpaused: the external controller is flying")
        while True:
            time.sleep(1.0)
            st = xp.state()
            now = time.time()
            if st["tripped"]:
                return "aborted", TRIPPED.get(int(st["tripped"]), "guard")
            if st["alt_ft"] < FLOOR_FT_MSL:
                xp.pause(True)
                return "aborted", f"below {FLOOR_FT_MSL} ft MSL ({st['alt_ft']:.0f})"
            if self.should_stop():
                return "cancelled", "cancelled by the requester"
            if now - t_status >= STATUS_EVERY_S:
                t_status = now
                self.note("status", ias=round(st["ias"]), alt_ft=round(st["alt_ft"]),
                          hdg=round(st["hdg_mag"]), trk=round(st["trk"]),
                          roll=round(st["roll"], 1), vs_fpm=round(st["vs_fpm"]))
            if now - self.t_fly >= p.max_s:
                return "complete", f"max_s {p.max_s:.0f} flown by the external controller"

    @staticmethod
    def _keep_awake(on):
        """Hold the PC awake (and the display on: X-Plane renders) for the
        session -- Bill's ruling 3, 2026-10-28. Windows only; no-op elsewhere."""
        try:
            import ctypes
            ES_CONTINUOUS, ES_SYSTEM, ES_DISPLAY = 0x80000000, 0x00000001, 0x00000002
            ctypes.windll.kernel32.SetThreadExecutionState(
                ES_CONTINUOUS | (ES_SYSTEM | ES_DISPLAY if on else 0))
        except Exception:
            pass

    def run(self):
        outcome, reason = "error", None
        self._keep_awake(True)
        try:
            self.setup()
            if self.external:
                self.hand_over()
                ended = self.hold_for_controller()
                outcome, reason = ended or self.fly_external()
            else:
                self.engage()
                self.t_fly = time.time()
                ended = self.fly_enroute() if self.start_route_idx is not None else None
                outcome, reason = ended or self.fly()
        except Exception as e:
            # keep the raising line: "TimeoutError: timed out" alone cannot say
            # which call timed out (SIM3c, 2026-11-03)
            outcome, reason = "error", f"{type(e).__name__}: {e}"
            self.result["traceback"] = traceback.format_exc()
            self.note("exception", traceback=self.result["traceback"])
        finally:
            try:
                if self.xp:
                    self.xp.pause(True)
                    self.xp.cmd("xpbench/log/stop")
            except Exception:
                pass
            self.result.update(outcome=outcome, reason=reason,
                               duration_s=round(time.time() - self.t0, 1))
            self.note("session end", outcome=outcome, reason=reason)
            self.launcher.stop(self.xp)
            with open(os.path.join(self.dir, "result.json"), "w") as f:
                json.dump(self.result, f, indent=2)
            self._tl.close()
            self._keep_awake(False)
        return self.result


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("profile")
    ap.add_argument("--aircraft", default="sr22", choices=sorted(AIRCRAFT))
    ap.add_argument("--runs", default="runs")
    ap.add_argument("--xplane", default=r"C:\X-Plane 12")
    ap.add_argument("--external", metavar="HOST:PORT",
                    help="external-controller session: send X-Plane's data output here, leave "
                         "X-Plane's autopilot off (AFC8b)")
    ap.add_argument("--hold-s", type=float, default=HOLD_S,
                    help="external: longest wait, paused, for the release")
    ap.add_argument("--release-after", type=float, metavar="S",
                    help="external: release the hold by itself S seconds after it starts "
                         "(by hand; the service releases on the requester's call)")
    a = ap.parse_args(argv)
    controller = {"kind": "external", "data_out": a.external, "hold_s": a.hold_s} \
        if a.external else None
    s = Session(a.profile, a.aircraft, a.runs, a.xplane, controller=controller)
    if a.release_after is not None:
        held = {}
        s.on_phase = lambda ph: held.setdefault(ph, time.time())
        s.should_release = lambda: "holding" in held and time.time() - held["holding"] >= a.release_after
    r = s.run()
    print(json.dumps({k: r[k] for k in ("outcome", "reason", "run_dir", "events")}, indent=2))
    return 0 if r["outcome"] == "complete" else 1


if __name__ == "__main__":
    sys.exit(main())
