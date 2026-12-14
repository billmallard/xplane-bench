# xplane-bench

Fly scripted test flights in X-Plane 12 with nobody at the controls, and keep
X-Plane's own view of the flight as the independent "truth" to test an avionics
stack against.

It was built for the MakerPlane / pyEfis open avionics stack: an agent queues a
scenario ("start 2 nm before PAMJI at 2,500 ft, fly the RNAV 30 at KSMX, go
missed, fly 1 nm either side of the HANNU-WINCH leg, hold at WINCH"), and the
bench flies it overnight, logs what X-Plane's navigator saw, and hands back a
run directory. Scenario profiles use the same format as fix-gateway's synthetic
flight generator (`src/fixgw/sim/PROFILE_FORMAT.md`), so one scenario runs
cheaply in CI and, when it matters, for real in X-Plane.

## Parts

| Part | What it does |
|---|---|
| `plugin/` | A small X-Plane plugin (C, XPLM SDK 4.2). Loads `.fms` flight plans with procedures, holds airspeed on the throttle, steps the heading bug, guards against stalls / autopilot drops / ground contact by pausing the sim, and writes a 5 Hz truth log. Everything is exposed as `xpbench/...` datarefs and commands, so the driver needs only X-Plane's web API. |
| `driver/xpbench/session.py` | Flies one profile: launches X-Plane straight into the air start, loads and verifies the approach, couples the autopilot to GPS, flies the vertical profile, the missed approach, offsets and holds, then quits X-Plane and restores its preferences. |
| `driver/xpbench/service.py` | The shared bench: an HTTP API with per-requester tokens, a first-in-first-out queue, one session at a time, a flying window, a hands-off switch, and "owner first" (never touches an X-Plane it did not start). |

## Why it works the way it does

Findings from bringing it up on X-Plane 12.4.3 (2026-10-28), each now a rule in the code:

- **Start flights from the command line** (`X-Plane.exe --new_flight_json=<file>`).
  Starting a flight through the web API (`POST /api/v3/flight`) deadlocked X-Plane
  4 times out of 4 on the reference machine.
- **The driver owns engine power.** Altitude hold with no speed loop trades
  airspeed for altitude until the wing stalls and the autopilot lets go. The
  aircraft we fly (SR22, C172) have no autothrottle, so the plugin holds IAS on
  the throttle.
- **Never write the heading bug directly.** A direct write can make HDG mode turn
  the long way round; the plugin walks the bug with the cockpit's own
  heading-up/down commands.
- **Steer by track, not heading.** X-Plane's weather is live; the driver applies
  the wind-correction angle.
- **Command the mode, then the rate.** `alt_vs` engages vertical speed at the
  *current* rate, so the target rate is set after the command.
- **Wait for unpause to land.** An air start is only initialised on the first
  unpaused frame, and a pause toggle can take seconds to apply after launch.
- **X-Plane 12 keeps procedure legs in a separate approach flight plan**
  (`xplm_Fpl_Pilot_Approach`); the `.fms` keywords are `APP` / `APPTRANS`
  (not `APPTP`). A plan X-Plane cannot parse raises a modal alert in the sim.
- **Restore preferences.** A command-line start changes preferences, and X-Plane
  rewrites them on exit; the launcher snapshots and restores them every session.

## External-controller sessions (AFC8b)

A session can leave X-Plane's autopilot off so that a controller outside the
sim flies the aircraft, for example ArduPlane SITL with its X-Plane backend.
Request it with a `controller` block:

```json
{"profile": "...", "issue": "AER-123",
 "controller": {"kind": "external", "data_out": "10.110.10.241:49005", "hold_s": 900}}
```

- **Data output.** For that launch only, X-Plane's network data output
  (`X-Plane.prf` slot 42, the "IP of data receiver") is pointed at `data_out`;
  the launcher restores the owner's preferences afterwards. SITL sends nothing
  until a DATA packet arrives. The host must be listed in the service's
  `data_out_hosts`. Measured on 2026-12-14: with the owner's preferences, slot 42
  sends DATA to the Pi 5 on UDP 49001; the smoke session moved all of it to the
  Beelink's 49005 and none reached the Pi. Since 2026-12-14 the owner's slot 42
  points at the Beelink's gateway on 49001 instead (the Pi no longer takes
  X-Plane), so between these sessions the gateway gets the DATA rows its `recv:`
  table maps, AOA among them; a session still moves it to 49005 and back.
- **Hand-over.** After the usual air start and climb to speed the sim is paused,
  the throttle hold is released, the servo guard is off, and the low-airspeed and
  ground guards stay on (plus the driver's 500 ft MSL floor).
- **Hold, then release.** The sim stays paused until the requester calls
  `POST /sessions/{id}/release` (its controller is up and settled), or `hold_s`
  passes and the session ends `aborted`. `GET /sessions/{id}` shows `phase`:
  `holding`, then `flying`. SITL writes full-deflection yoke ratios for about 2 s
  as it boots, so start it during the hold.
- **End.** The session flies until `max_s` and ends `complete`; a guard, the
  floor or a cancel end it early.

By hand: `python -m xpbench.session PROFILE.yaml --external HOST:PORT
--release-after 20` releases itself 20 s into the hold.

## Build and run (Windows)

```bat
plugin\build.bat "C:\X-Plane 12"         :: builds and installs Resources\plugins\xpbench
cd driver
python -m xpbench.session ..\path\to\profile.yaml --aircraft sr22
python -m xpbench.service --config ..\config.local.yaml
```

Requirements: X-Plane 12.1+ (XPLM 4.1), Visual Studio Build Tools (MSVC),
Python 3.11+ with PyYAML (and `tzdata` on Windows if `zoneinfo` cannot find
America/Chicago).

Tests (no X-Plane needed): `cd driver && python -m pytest tests`.

The service keeps its queue and every session record in `<runs>/bench_state.json`,
so a restart (which any driver change needs) loses nothing. A session that was
flying when the service stopped comes back as `error` and is never re-flown
unasked.

## Licence

Apache-2.0. The X-Plane SDK is fetched at build time under Laminar Research's
own licence and is not part of this repository.
