# Flight tests

What to check before and during the first flights with the FMS, in order, and what to expect.
Expected values come from SITL and the simulator (`docs/testing.md`); the real plane will differ,
which is what the tests are for. Fill in the result column, with the date, the flight log
(`logs/fms-NNNN.tlog`) and the commit, then copy what matters into `docs/testing.md`.

Rules for every flight:

- Within sight, at a safe altitude, with geofence and return to launch set up in ArduPilot.
- The pilot selects GUIDED, and takes control back with the mode switch at any moment. The FMS
  never selects GUIDED itself.
- One new thing per flight. Stop at the first surprise and read the log before going on.

## 1. On the bench: FMS on the Pi, plane simulated

SITL on the Mac, the real Pi connected to it through an SSH tunnel (done once, `docs/testing.md`,
"Platforms"). Repeat with the current build before the field.

| Check | Expected | Result |
|-------|----------|--------|
| `./deploy.sh` builds and runs on the Pi | FMS starts, finds the aircraft | |
| `./deploy.sh --service`, then a reboot of the Pi | `journalctl -u fms` shows the FMS started at boot and found the aircraft | Done with SITL through a tunnel, 2027-01-02: started 9 s into the boot |
| `pkill -9 fms` with a route flown in GUIDED | Back 2 s later: "GUIDED: FMS is steering", the route starts again from waypoint 1 | Done with SITL, 2027-01-02: first command 3.1 s after the kill |
| `fms.env` set to the flight controller's port (`serial:/dev/serial0:921600`), UART enabled (`raspi-config`: serial login shell off, hardware on) | "Aircraft found" in `journalctl -u fms` | |
| A route flown in SITL from the Pi | Same as on the Mac | |
| CDU reached from a phone on the Pi's network | Map, modes and log update twice a second; the flight plan table and the BATTERY section fit the screen | |

## 2. On the ground: the real board

Plane on the ground, propeller off or motor disarmed. Pi wired to a TELEM port.

| Check | Expected | Result |
|-------|----------|--------|
| `SERIALx_PROTOCOL = 2` on the Pi's port | FMS prints "Aircraft found" and the GPS fix | |
| Failsafe check at startup | No `WARNING:` lines: `FS_LONG_ACTN = 1`, `THR_FAILSAFE = 1`, `MAV_GCS_SYSID` not covering 1 | |
| Guided commands check at startup | "Guided commands: present (GUIDED_P ...)" and no `WARNING:`: the firmware has the commands, and `GUIDED_P`, `TECS_SINK_MAX`, `TECS_CLMB_MAX` match `heading_gain`, `sink_limit_mps`, `climb_limit_mps`, `ROLL_LIMIT_DEG` is at least `max_bank_deg` | |
| Battery check at startup | "Battery: monitor N, capacity ... mAh" with the pack's capacity, no `WARNING:` (SITL: 4, 3300) | |
| Battery failsafe | ArduPilot's `BATT_LOW_MAH` / `BATT_FS_LOW_ACT` set (RTL): the FMS only warns | |
| Airspeed check at startup | "Airspeed: cruise ... m/s, range ...-... m/s" with the real plane's values (SITL: 22, 10-30); no `WARNING:` for the mission's speeds | |
| Plan uploaded from QGroundControl, GUIDED selected on the ground | "Mission: N route waypoints, altitudes ..." as planned; "Altitudes not checked ...: not flying yet" if the altitudes change | |
| Guided commands accepted (GUIDED on the ground, GPS fix) | No "... refused" note | |
| Switch out of GUIDED | "Not GUIDED: FMS only watches", commands stop | |
| Flight log | A new `logs/fms-NNNN.tlog`, replays on the Mac with "No differences" at 1x | |
| Pi power | Pi on its own 5 V regulator; no brown-out with servos moving | |

For the calibration later the log needs the plane's roll. The FMS asks only for positions, GPS and
wind; `ATTITUDE` comes if the port's stream rates send it (`SRx_EXTRA1`). Otherwise use the board's
own DataFlash log for roll and altitude.

## 3. In the air: ArduPilot alone

No FMS commands yet (it may run and watch: it commands only in GUIDED).

| Check | Expected | Result |
|-------|----------|--------|
| Manual and stabilized flight, trim | ArduPilot tuned, the plane flies straight hands off | |
| LOITER, RTL | Circles and returns as set | |
| Geofence | Breach action as set | |
| RC loss (transmitter off briefly, high up) | RTL about 5 s after the loss (`FS_LONG_ACTN = 1`; SITL 5.2 s) | |
| Airspeed and sink rate in a descent | Note cruise airspeed (SITL 22 m/s) and the steepest steady sink (SITL ~5 m/s) | |
| Climb rate at cruise, full throttle | The steepest steady climb: set `TECS_CLMB_MAX` and `climb_limit_mps` to it (SITL 5 m/s) | |

## 4. In the air: FMS

Each step on its own flight or at least its own GUIDED engagement. Set the plan in
QGroundControl, climb to a safe altitude, select GUIDED, watch the CDU and the plane, take back
control after the step.

| # | Step | Expected (SITL / simulator) | Result |
|---|------|-----------------------------|--------|
| 4.1 | Engage and release on a straight leg ahead | "GUIDED: FMS is steering", turns onto the route; back to the pilot on the switch; GUIDED again resumes the route | |
| 4.2 | Straight leg, a few hundred meters | Cross-track within ~5 m (SITL legs 1-8 m) | |
| 4.3 | Direct-to from flying away from waypoint 1 | Entry turn, within ~16 m of it (SITL 198° turn: 16 m) | |
| 4.4 | Square of 90° corners, calm | Trails the arcs outside by ~20 m (SITL 17-19 m, simulator 22 m) | |
| 4.5 | Same in wind | Worst turn ~23 m (SITL, 7 m/s), upwind turns ~12 m | |
| 4.6 | Climb and descent, e.g. 80 → 120 → 60 m | No altitude `WARNING:` on engaging; climbs at once; descent starts at the top of descent (`groundspeed × height / 3 m/s`: 440 m for 60 m at 22 m/s), ~9 m high where due, there 60-150 m later | |
| 4.7 | Hold at the route's end | Right-hand orbit at the last altitude, within ~21 m in 7 m/s of wind | |
| 4.8 | Plan changed in flight (new upload, then out of GUIDED and back) | "Plan changed", the new plan starts | |
| 4.9 | Reversal (teardrop), calm, with room | ~435 m out from the waypoint, within ~20 m of the path (SITL 19 m). Check the fence and line of sight first | |
| 4.10 | Teardrop in wind | Up to ~720 m out, within ~36 m (SITL, 8 m/s) | |
| 4.11 | Speed changes: a leg at a slow speed (e.g. 16 m/s), then a turn onto a fast one (e.g. 28 m/s), within `AIRSPEED_MIN`..`MAX` | "airspeeds: ..." when the plan loads, no "refused"; slows down within 1 m/s in ~13 s, speeds up in ~11 s (SITL); the speed-up turn within ~20 m (SITL 18 m); cruise again after leaving GUIDED | |
| 4.12 | RC loss in GUIDED, high up | RTL about 5 s after the loss; FMS: "Not GUIDED: FMS only watches" | |
| 4.13 | A route of several legs, calm if possible | On engaging "Battery: ... mAh left at home after the route and the way back ...: hold up to N min", no battery `WARNING:`; "Cruise current: ... A" after two minutes of level flight: put it in `fms.toml` (`battery.cruise_current_a`) and compare the predicted "mAh left" at the end with ArduPilot's; a "WPn reached" note per waypoint; from the start within ~2%, legs within ~3% once the wind is settled (SITL). Keep the log: it calibrates the predictions | |

Not to provoke in flight, checked in SITL only: position lost (the FMS stops commanding after 2 s,
ArduPlane keeps the last targets), a ground station lost (`FS_GCS_ENABL`).

## 5. After the flights

- Replay each log on the Mac, at 1x: "No differences" means the FMS did what the code says.
- Calibrate the simulator's `Model::default()` (`src/sim.rs`) from the logs, the same way it was
  fitted to SITL (`docs/testing.md`, "Simulator"):
  - `turn_efficiency`: turn rate flown against `g tan(bank) / airspeed` (SITL 80%).
  - `roll_time_s`, `roll_rate_max_dps`: how fast the bank follows, and reverses (SITL 1.0 s, 11°/s).
  - `alt_time_s`, `sink_max_mps`, `climb_max_mps`: the descent lag and limits (SITL ~3 s, 5 m/s).
  - `airspeed_mps`.
  Then rerun `cargo test` and set limits that fail from the new values, as the tests say.
- Decide with the calibrated model:
  - `teardrop_bank_deg` (22.5°): 25° if the plane turns better than SITL's.
  - Leading the descent path by the lag (`CLAUDE.md`, "Known weaknesses").
  - Starting arcs earlier if the plane still trails them.
- Record the real plane's results in `docs/testing.md` and update "Known weaknesses" in
  `CLAUDE.md`.
