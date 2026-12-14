# SPDX-License-Identifier: Apache-2.0
"""External-controller sessions (AFC8b): X-Plane's autopilot stays off and
something outside the sim flies the aircraft."""
import json
import os

import pytest

from xpbench import session as session_mod
from xpbench.service import DEFAULTS, Bench
from xpbench.session import Session, data_out_prefs, parse_controller
from xpbench.xplane import Launcher, XPlaneError

from test_session_error import PROFILE, fake_xplane

BEELINK = "10.110.10.241"


# ---- the request ---------------------------------------------------------------------
def test_controller_defaults():
    c = parse_controller({"kind": "external", "data_out": f"{BEELINK}:49005"})
    assert c == {"kind": "external", "data_out": f"{BEELINK}:49005", "hold_s": 900.0,
                 "data_out_slot": 42, "data_rate_hz": 50}


def test_no_controller_is_the_autopilot_kind():
    assert parse_controller(None) is None
    assert parse_controller({}) is None


@pytest.mark.parametrize("bad", [
    {"kind": "sitl", "data_out": f"{BEELINK}:49005"},
    {"kind": "external", "data_out": "beelink:49005"},
    {"kind": "external", "data_out": "10.110.10:49005"},
    {"kind": "external", "data_out": f"{BEELINK}:80"},
    {"kind": "external", "data_out": f"{BEELINK}"},
    {"kind": "external", "data_out": f"{BEELINK}:49005", "hold_s": 7200},
    {"kind": "external", "data_out": f"{BEELINK}:49005", "data_rate_hz": 500},
    "external",
])
def test_bad_controllers_are_refused(bad):
    with pytest.raises(ValueError):
        parse_controller(bad)


def test_data_out_prefs_name_one_slot():
    c = parse_controller({"kind": "external", "data_out": f"{BEELINK}:49005"})
    assert data_out_prefs(c) == {"_snd_use_ip_42": "1", "_snd_ip_str_42": BEELINK,
                                 "_snd_pt_str_42": "49005"}


# ---- one launch only: the edit is undone with the rest of the preferences -------------
PRF = "I\r\n10 Version\r\n_snd_use_ip_42 1\r\n_snd_ip_str_42 10.110.10.199\r\n_snd_pt_str_42 49001\r\n"


def _prefs(tmp_path):
    root = tmp_path / "xp"
    (root / "Output" / "preferences").mkdir(parents=True)
    prf = root / "Output" / "preferences" / "X-Plane.prf"
    prf.write_bytes(PRF.encode("latin-1"))
    return Launcher(str(root), log=lambda *a, **k: None), prf


def test_edit_prefs_replaces_adds_and_is_restored(tmp_path):
    la, prf = _prefs(tmp_path)
    run = tmp_path / "run"
    run.mkdir()
    la.snapshot_prefs(str(run))
    la.edit_prefs({"_snd_ip_str_42": BEELINK, "_snd_pt_str_42": "49005", "_new_key": "7"})
    text = prf.read_bytes().decode("latin-1")
    assert f"_snd_ip_str_42 {BEELINK}\r\n" in text
    assert "_snd_pt_str_42 49005\r\n" in text
    assert text.endswith("_new_key 7\r\n")       # added, CRLF and the final newline kept
    assert "10.110.10.199" not in text
    la.restore_prefs()
    assert prf.read_bytes().decode("latin-1") == PRF


def test_edit_prefs_refuses_without_a_snapshot(tmp_path):
    la, _ = _prefs(tmp_path)
    with pytest.raises(XPlaneError):
        la.edit_prefs({"_snd_pt_str_42": "49005"})


# ---- the service ------------------------------------------------------------------------
@pytest.fixture
def bench(tmp_path):
    cfg = {**DEFAULTS, "runs": str(tmp_path / "runs"), "hands_off_file": str(tmp_path / "HANDS_OFF"),
           "data_out_hosts": [BEELINK]}
    return Bench(cfg)


EXT = {"kind": "external", "data_out": f"{BEELINK}:49005", "hold_s": 600}


def test_submit_keeps_the_controller_and_counts_the_hold(bench):
    s, _ = bench.submit("AVIONICS", {"profile_yaml": PROFILE, "controller": EXT})
    plain, _ = bench.submit("AVIONICS", {"profile_yaml": PROFILE})
    assert s["controller"]["data_out_slot"] == 42
    assert s["estimate_s"] - plain["estimate_s"] == 600
    assert plain["controller"] is None


def test_a_host_off_the_list_is_refused(bench):
    with pytest.raises(ValueError, match="data_out_hosts"):
        bench.submit("AVIONICS", {"profile_yaml": PROFILE,
                                  "controller": {**EXT, "data_out": "10.110.10.199:49005"}})


def test_release_only_the_flying_external_session(bench):
    ext, _ = bench.submit("AVIONICS", {"profile_yaml": PROFILE, "controller": EXT})
    plain, _ = bench.submit("AVIONICS", {"profile_yaml": PROFILE})
    with pytest.raises(ValueError, match="not flying"):
        bench.release(ext["id"])                  # still queued
    with pytest.raises(ValueError, match="external"):
        bench.release(plain["id"])
    assert bench.release("nope") is None
    bench.current = ext
    assert bench.release(ext["id"])["release"] is True
    with bench.lock:
        bench._save()
    with open(bench.state_file, encoding="utf-8") as f:
        saved = json.load(f)["sessions"][ext["id"]]
    assert "release" not in saved                 # a signal, never persisted


# ---- the session, against a fake X-Plane ---------------------------------------------------
class FakeXP:
    def __init__(self, alt_ft=3000.0, tripped=0):
        self.sets, self.cmds, self.pauses = {}, [], []
        self.alt_ft, self.tripped = alt_ft, tripped

    def set(self, name, value):
        self.sets[name] = value

    def set_str(self, name, text):
        self.sets[name] = text

    def cmd(self, name, duration=0):
        self.cmds.append(name)

    def pause(self, on=True, wait_s=30):
        self.pauses.append(on)

    def state(self):
        return {"tripped": self.tripped, "alt_ft": self.alt_ft, "ias": 110.0, "hdg_mag": 270.0,
                "trk": 268.0, "roll": 0.5, "vs_fpm": 0.0}


@pytest.fixture
def ext_session(tmp_path, monkeypatch):
    profile = tmp_path / "p.yaml"
    profile.write_text(PROFILE, encoding="utf-8")
    s = Session(str(profile), runs=str(tmp_path / "runs"), xplane_root=fake_xplane(tmp_path),
                controller={**EXT, "hold_s": 3})
    xp = FakeXP()
    monkeypatch.setattr(s, "setup", lambda: setattr(s, "xp", xp))
    monkeypatch.setattr(s.launcher, "stop", lambda xp=None: None)
    monkeypatch.setattr(session_mod.time, "sleep", lambda s: None)
    return s, xp


def _timeline(s):
    with open(os.path.join(s.dir, "timeline.jsonl"), encoding="utf-8") as f:
        return [json.loads(line) for line in f]


def test_hand_over_never_engages_xplanes_autopilot(ext_session):
    s, xp = ext_session
    s.should_release = lambda: True
    s.p.max_s = 0
    r = s.run()
    assert r["outcome"] == "complete"
    assert xp.sets["xpbench/speed/target_kias"] == 0.0      # throttle hold off
    assert xp.sets["xpbench/guard/watch_servos"] == 0
    assert xp.sets["xpbench/guard/watch_ground"] == 1
    assert xp.sets["xpbench/guard/min_kias"] == 78.0         # 1.3 x vs0 (SR22)
    assert xp.sets["sim/network/dataout/network_data_rate"] == 50
    assert "sim/autopilot/servos_on" not in xp.cmds
    assert False in xp.pauses                                # unpaused only after the release
    assert r["controller"]["data_out"] == f"{BEELINK}:49005"


def test_no_release_ends_paused_and_aborted(ext_session, monkeypatch):
    s, xp = ext_session
    clock = iter(range(0, 10_000))
    monkeypatch.setattr(session_mod.time, "time", lambda: float(next(clock)))
    r = s.run()
    assert r["outcome"] == "aborted"
    assert "did not release" in r["reason"]
    assert False not in xp.pauses                            # never unpaused


def test_phases_are_reported(ext_session):
    s, _ = ext_session
    seen = []
    s.on_phase = seen.append
    s.should_release = lambda: True
    s.p.max_s = 0
    s.run()
    assert seen == ["holding", "flying"]


def test_the_floor_ends_the_flight(ext_session):
    s, xp = ext_session
    xp.alt_ft = 400.0
    s.should_release = lambda: True
    r = s.run()
    assert r["outcome"] == "aborted" and "500 ft MSL" in r["reason"]


def test_a_guard_trip_ends_the_flight(ext_session):
    s, xp = ext_session
    xp.tripped = 1
    s.should_release = lambda: True
    r = s.run()
    assert (r["outcome"], r["reason"]) == ("aborted", "low airspeed")


def test_status_rows_while_the_controller_flies(ext_session, monkeypatch):
    s, _ = ext_session
    clock = iter(range(0, 10_000, 10))
    monkeypatch.setattr(session_mod.time, "time", lambda: float(next(clock)))
    s.should_release = lambda: True
    s.p.max_s = 95
    r = s.run()
    assert r["outcome"] == "complete"
    assert sum(1 for row in _timeline(s) if row["msg"] == "status") >= 2
