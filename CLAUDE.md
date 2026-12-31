# FMS for an ArduPilot RC plane

A hobby flight management system in Rust. It runs on a Raspberry Pi Zero in an RC plane and
sends targets to an ArduPilot board over MAVLink. ArduPilot could fly missions by itself;
writing our own FMS is the point of the project.

## Working with me

- I know Python and am using this project to learn Rust. Explain Rust concepts as they come up,
  comparing with Python where that helps.
- Work in small steps, each one runnable or testable.
- Use English for code, comments and conversation.

## Architecture

- **ArduPilot flies**: stabilization, altitude and speed control, failsafes, geofence.
- **The FMS decides where to go**: route, LNAV, VNAV, flight phases. Its loop runs at about 5-10 Hz.
- **The RC transmitter has the last word**: its mode switch goes straight to ArduPilot.
- Proposed control level: course, altitude and speed targets in GUIDED mode
  (`GUIDED_CHANGE_HEADING`, `GUIDED_CHANGE_ALTITUDE`, `GUIDED_CHANGE_SPEED`), sent as `COMMAND_INT`.
  Not plain waypoints (ArduPilot would do the navigation) and not attitude targets (sensitive to latency).
- Keep navigation math free of MAVLink and I/O so it can be unit tested.

## Current state

- `src/fms.rs`: flight phases, `enum Phase { Standby, Enroute { route, vnav }, Hold { orbit, vnav } }`, and `Fms` with
  `set_plan` (a changed plan returns to Standby), `engage` (pilot selected GUIDED: resume an Enroute route,
  otherwise start direct to waypoint 1; returns an `Engage` enum) and `update`. The direct-to begins with an
  entry turn (`lnav::direct_to_arc`, radius for full tailwind) from the aircraft's track onto the line to
  waypoint 1, and the first leg starts where it rolls out; no turn below 10° or 5 m/s groundspeed, or if
  waypoint 1 is too close (then the leg starts at the aircraft). After the
  last waypoint it holds: a right-hand orbit tangent to the last leg at the last waypoint, radius planned
  for full tailwind, at the altitude of the last waypoint passed. `update` returns an `Output`: lateral
  `Guidance` plus a `vnav::Target`. Phases only move on while in control. 7 tests.
- `src/vnav.rs`: altitude target from the waypoint altitudes ahead (meters above home). Climbs at once to
  the next altitude; descends on a path `h + distance × descent_rate / groundspeed` (3 m/s, groundspeed at
  least 10 m/s), level until it drops below the current level (top of descent); otherwise holds the last
  waypoint's altitude. Never below `min_alt_m` (30 m). Mode Climb / Level / Descent (±5 m band). 5 tests.
- `src/lnav.rs`: guidance along a leg, an `Arc` and an `Orbit` (cross-track, remaining distance, desired course),
  turn geometry (radius, anticipation, `turn_arc` joining two legs), `wrap_360`, and wind: `Velocity`
  (ground velocity or wind, `ground - wind` = air), `groundspeed_on_track`, `max_groundspeed_in_turn`.
  `direct_to_arc`: arc from a position and track onto the tangent line to a point, the shorter way round;
  `None` if the point is inside the turn circle or the turn exceeds 270° (the arc's progress wraps at
  -90..270; from inside one circle the other way is always ≥ 270°). `Arc::end`.
  `turn_arc` above 120° of course change: the anticipation stays capped at `R tan 60°` and the radius is
  tightened to `anticipation / tan(Δ/2)` so the arc still ends on the next leg, down to the radius of
  `sharp_turn_bank_deg`. Beyond that the arc ends beside the next leg by `(R tan(Δ/2) - anticipation) sin Δ`,
  which tends to 2R at a reversal. 26 tests.
  On an arc the course leads the tangent by the error ArduPlane needs to hold the arc's bank at the current
  groundspeed: bank `atan(v²/gR)`, error `bank_cd / GUIDED_P` rad (`lead_for_bank_deg`). ArduPlane banks
  in proportion to course error, so a steady turn needs a steady error.
- `src/route.rs`: `Route` of waypoints with the active leg and an optional turn `Arc`. At the anticipation
  distance it starts the arc onto the next leg, flies it, then the leg. `None` when finished. Each arc is
  planned for the highest groundspeed of its turn (airspeed + wind if it passes downwind), so it can be held
  at full tailwind. Settings in `Tuning` (from `fms.toml`, defaults in `Tuning::default()`): lookahead time (5 s × groundspeed, at least 30 m), arc bank (20°),
  sharp turn bank (25°: tightened arcs above 120°, closes the gap up to ~131°), heading gain (`GUIDED_P`, 5000), descent rate and minimum altitude. `resume()` drops a turn in progress.
  `distances_ahead` gives, per waypoint ahead, the distance to where its altitude is due: where the turn
  after it starts (fly-by waypoints are never overflown), the last waypoint itself. 9 tests.
- `src/mission.rs`: downloads ArduPilot's mission (MISSION_REQUEST_LIST / COUNT / REQUEST_INT / ITEM_INT /
  ACK, 1 s timeout, 3 attempts) and picks the route: `NAV_WAYPOINT` items in global frames, without item 0
  (home on ArduPilot) and without 0,0 positions, as `Waypoint { point, alt_m }`. Altitude above home:
  relative frames as they are, absolute frames minus item 0's altitude, terrain frames `None` (reported).
  Replies come through a channel (`is_reply` picks them: MISSION_COUNT, MISSION_ITEM_INT); stale ones are
  dropped before each download. 4 tests.
- `src/config.rs`: `Settings { max_bank_deg, web_address, tuning }` (not `Copy`: it holds a `String`) read from `fms.toml` with `serde` + `toml`. Keys left out
  take the defaults; unknown keys, wrong types and out-of-range values (also NaN, a sharp turn bank not below the
  bank limit, an arc bank above the sharp turn bank) are errors: custom `enum Error { Read, Parse, Invalid }` with `Display` and `From` for `?`.
  `web_address` must parse as `SocketAddr`. `load` gives `Ok(None)` for a missing file. A test keeps `fms.toml`
  equal to the defaults. 9 tests.
- `src/link.rs`: `recv`, which handles the read timeouts.
- `src/guided.rs`: builds `GUIDED_CHANGE_HEADING` (course over ground, bank limit) and `GUIDED_CHANGE_ALTITUDE`
  (relative frame, rate 0) as `COMMAND_INT`, 3 tests.
- `src/main.rs`: reads the settings, waits for ArduPilot's heartbeat, requests `GLOBAL_POSITION_INT` (10 Hz),
  `GPS_RAW_INT` and `WIND` (1 Hz; ArduPilot's estimate, direction it blows from), starts the web CDU thread
  first, then runs three scoped threads
  (`thread::scope`, so they borrow the connection without `Arc`; it locks reading and writing separately):
  `receive` reads everything, sending mission replies to `serve_downloads` and the rest to the control loop as
  `Event`s over `mpsc` channels; `serve_downloads` downloads on request and sends back `Event::Mission`; the
  main thread runs `run_control`: a tick every 500 ms on its own clock, events handled between ticks.
  Usage `fms [ADDRESS] [SETTINGS_FILE]`: reads the settings before connecting and prints them. A named file
  must exist; without one, `./fms.toml` is used if present, else the defaults. Any settings error stops it.
  `main` prints errors with `Display` (a `main` returning `Result` would print `Debug`).
  `GUIDED_P` is `heading_gain` in `fms.toml`: change it there if the parameter is changed on the aircraft.
- `src/control.rs`: `Control`, the control loop's state, owned by the main thread only (no locks). Messages only
  update it (mode, GPS fix, wind, position with its arrival time); `tick` runs `Fms::update` and, while GUIDED,
  sends course and altitude. On a switch into GUIDED it engages at once with the plan it has (the mode change
  cleared ArduPlane's targets) and requests a download; a changed plan arriving while GUIDED restarts the route.
  A position older than 2 s is not used: no commands (ArduPlane keeps the last targets), reported once, and
  "Position back" when it returns. Prints phase changes, refused `COMMAND_ACK`s, VNAV mode and target, track
  over ground and wind. Arcs are planned at 20° bank while ArduPlane may use 30°. Every tick (also with a
  stale position) it publishes a `web::Snapshot` with `watch::Sender::send_replace`, which never blocks.
  `note()` prints notable events and keeps the last 50 (`VecDeque`) with a sequence number and wall-clock
  time for the CDU's log: GUIDED on/off, route started/resumed, mission contents, plan changed, phase
  changes, refused commands, GPS fix, position lost/back, download failures.
- `src/web.rs`: the web CDU, read-only, and the only async code: a current-thread `tokio` runtime in its own
  thread (`web::start`, `block_on`), `axum` with `GET /` (the page, compiled in with `include_str!`) and
  `GET /api/state` (the latest `Snapshot` as JSON, for `curl`) and `GET /api/events` (server-sent events:
  the current snapshot, then each new one, via `tokio_stream::wrappers::WatchStream`; a slow client skips to
  the latest; keep-alive comments). View types of its own (`Snapshot`, `RouteView`,
  `ArcView`, ...) with `Serialize` and `From` conversions, so the JSON does not follow internal changes. If it
  cannot start (port taken) it prints why and the FMS carries on. Started before connecting. 4 tests.
- `src/cdu.html`: the page. Self-contained (no internet: works on a phone at the field), listens to
  `/api/events` with `EventSource` (reconnects by itself; "FMS not responding" after 3 s of silence), draws on a canvas in metres around the first point: route (active leg and turn in
  magenta), plan waypoints with altitudes, hold, aircraft and its trail (kept in the browser, 5 min), commanded
  course; panel with control (GUIDED / pilot), phase, LNAV, VNAV, aircraft, wind, position age, and the event
  log, newest first, in local time (refusals and losses red, GUIDED green, pilot amber). Canvas angle =
  bearing - 90°. About 6 KB per snapshot with a full log, 2 a second per browser.
- ArduPlane (this version, and this crate without MAVLink 2 extensions) gives no notice of a new upload,
  hence the download on entering GUIDED.
- Hold tested in SITL, wind 7 m/s: orbit held within 21 m, groundspeed 15-30 m/s around it.
- Tested in SITL at Budkovice, square of 90° right turns (airspeed ~22 m/s):
  calm: turns within 17-19 m outside the arc, legs within ~5 m, no overshoot.
  wind 7 m/s from 120° (`SIM_WIND_SPD`/`SIM_WIND_DIR`): worst turn (crosswind to downwind) 46 m before the
  wind work, 23 m after; upwind turns ~12 m; legs within 1-8 m.
  The remaining error: the plane trails the arc on the outside. The SITL plane commanded 30° turned only as
  fast as a coordinated 25° bank (~80% of the ideal turn rate) and the FMS assumes the ideal; a real plane
  will differ, so calibrate in flight. Roll-in lag adds to it; starting arcs 1-2 s earlier would help.
  The load-factor limit was not the cause (AIRSPEED_MIN 10, airspeed 22).
- VNAV tested in SITL (square at 80/120/60/60/100 m, wind 4 m/s): climbs and level-offs on time; the 120→60
  descent starts at its top of descent and trails the path by ~10 m (ArduPlane's sink limit), 70 m at the turn
  start, 60 m soon after. No command refused. Lateral within 12-24 m apart from the direct-to leg.
- Web CDU tested in SITL: events every 0.5 s; during a 4 s SITL pause they kept coming with the position age
  growing; the log held the flight's events (entry turns, plan change, position lost/back).
- Threads tested in SITL: ticks 0.495-0.505 s apart. Plan changed in flight (new upload, LOITER, GUIDED):
  resumed the old route at once, switched to the new plan 160 ms later when the download arrived. SITL
  container paused 4 s (`docker pause`): "No position for 2.1 s: not commanding", "Position back" on resume.
- Mission tested in SITL: triangle uploaded with takeoff and RTL items, flown with a LOITER interruption and
  resume.
- Direct-to tested in SITL: GUIDED while flying away from waypoint 1 (track 265°, waypoint at 107°) swung
  232 m off the direct leg; with the entry turn (left 198°) within 16 m, and 14 m for a 96° entry turn.
- Sharp corners tested in SITL (zig-zag, wind 4 m/s, turns planned for 26.7 m/s: R 200 m at 20°, 156 m at
  25°), gap from the end of the arc to the next leg, as predicted by the formula: 135°: 96 m with
  `sharp_turn_bank_deg = 20` (the old behaviour), 34 m with 25. 150°: 190 → 117 m. 177°: 372 → 298 m.
- Known weakness: corners above ~131° and especially reversals. A fly-by arc cannot end on a nearly reversed
  leg: a U-turn is 2R wide. The entry turn can create one at waypoint 1 (in the zig-zag test the direct leg
  arrived at 77° and leg 2 left at 260°: 177°). Options: more sharp bank, starting sharp turns earlier where the
  legs are long enough, or a different path for reversals (fly over, then turn back onto the leg).
- `recv()` in `link.rs` retries on read timeouts: `mavlink` gives up after 100 ms on TCP and 1 ms on serial.
- Runs against SITL in Docker, on the Mac and on the simulated Pi; checked with a takeoff in SITL.
  Real Pi Zero 2 W (Pi OS Lite 64-bit, trixie): reached as `ssh fms`, an alias in the Mac's `~/.ssh/config`
  (address, user and a key of its own, `~/.ssh/id_ed25519_fms`). Runs against SITL on the Mac through an SSH
  tunnel (`ssh -R 5760:127.0.0.1:5760 fms`, then `cd fms && ./fms tcpout:127.0.0.1:5760 fms.toml`).
  `deploy.sh` builds and copies the binary (via a rename, so a running FMS is not disturbed); it copies
  `fms.toml` only if the Pi has none, or with `--config`. **Not yet run** on a real board.
- Positions are ignored until `GPS_RAW_INT.fix_type >= 3`. Before that SITL reports lat/lon near, not exactly, 0,0.

## Roadmap

1. Read `lnav.rs`, add a test. (structs, `impl`, tests)
2. Send `GUIDED_CHANGE_HEADING` in SITL. (`Result`, `?`, conversions) Done.
3. Multi-leg route with turn anticipation, then wind. (`Vec`, borrowing, `Option`) Done: route, turn arcs,
   route from ArduPilot's mission (drawn in QGroundControl's Plan view; flown in GUIDED, not AUTO), wind.
4. Flight phases as a state machine, plus VNAV. (`enum` with data, `match`) Done: Standby / Enroute / Hold,
   VNAV from the waypoint altitudes (`GUIDED_CHANGE_ALTITUDE`).
5. FMS settings from a file (`fms.toml` on the Pi: lookahead, banks, `GUIDED_P`, VNAV), so tuning at the
   field needs no rebuild; a broken file stops the FMS before it flies. (`serde`, custom errors) Done.
   The route is *not* loaded from a file: the plan stays in ArduPilot's mission (see below).
6. Separate receiving from control. (threads, `mpsc`) Done: receive, mission and control threads; 2 Hz tick
   on its own clock; no commands on a stale position; steering continues during mission downloads.
7. Web CDU: map and active modes in a browser. (`async`, `tokio`, `axum`) Done: read-only page with canvas
   map, modes panel and event log, pushed by server-sent events. Possible later: map tiles when online.

Where the plan lives: in ArduPilot's mission, uploaded by QGroundControl (USB at the field, or telemetry
radio, also in flight), stored on the board, downloaded by the FMS on every switch into GUIDED. No network
to the Pi needed; QGroundControl shows exactly what the FMS flies; the same mission can be flown in AUTO
by ArduPilot alone, as a fallback and for comparison. Save plans as `.plan` files on the computer.

Avoid `async` before step 7. After SITL works: run the FMS on the Pi with the plane still simulated,
then fly ArduPilot alone, and only then fly with the FMS, at a safe altitude and within sight.

## Formulas

- Course: `track - atan(cross_track / lookahead)`, cross-track positive when right of track.
- Turn radius: `R = v^2 / (g * tan(bank))`; about 33 m at 15 m/s and 35 deg.
- Turn anticipation distance: `R * tan(course_change / 2)`.
- Top of descent: `groundspeed * height_to_lose / descent_rate`; 100 m to 40 m at 3 m/s and 15 m/s is 300 m.
- Compare against course over ground, not heading, so wind is handled.

## Safety rules for the code

- Send flight commands only while ArduPilot reports GUIDED (`HEARTBEAT.custom_mode == 15` on ArduPlane).
- Never switch the aircraft into GUIDED automatically. The pilot does that.
- Assume that if the FMS crashes, the plane keeps flying the last commanded heading. ArduPilot documents
  a timeout only for attitude targets.
- FMS heartbeats may hide a lost ground station from ArduPilot's GCS failsafe. Settle the IDs and
  test this on the ground before flying.
- Geofence and return-to-launch are configured in ArduPilot, independent of this code.
- The web CDU is read-only and listens on every network by default (`web_address`). Before it accepts any
  input (plan changes, tuning), decide who may use it: anyone on the Pi's network could reach it.

## MAVLink notes

- Crate `mavlink` 0.21. Its API changes between versions, so many online examples will not compile.
  Default features are off; only `std`, `dialect-ardupilotmega` (includes common) and the TCP, UDP and
  serial transports are on. Its `serde` feature stays off: the settings and the CDU's view types use `serde`
  directly. Turn it on only if the web CDU needs to serialize MAVLink messages.
- The connection ignored MAVLink 1 in testing. Real board: set `SERIALx_PROTOCOL = 2` on the Pi's port.
- `MavHeader.system_id` is `u32`, but `target_system` in messages is `u8`.
- Without default features there are no MAVLink 2 extension fields (feature `mav2-message-extensions`):
  e.g. no `mission_type` or `MISSION_CURRENT.mission_id`.
- The `_INT` mission frames (e.g. 6, `GLOBAL_RELATIVE_ALT_INT`) are deprecated in the crate, but QGroundControl
  still sends them.
- We send with the aircraft's system ID and component ID 191.
- `MAV_CMD_GUIDED_CHANGE_HEADING` (43002), checked in the ArduPlane source: `COMMAND_INT` only, GUIDED only.
  param1 = `HEADING_TYPE` (0 course over ground, 1 heading), param2 = degrees in [0, 360) (360 is DENIED),
  param3 = centripetal acceleration in m/s² (not deg/s): bank limit `atan(a/g)`, capped by `ROLL_LIMIT_DEG`,
  minimum 0.05. Each command resets the heading integrator, so send at ~2 Hz, not 10. Any mode change
  clears the target.
- Generated enums have an `Unknown(..)` variant, so use `.to_raw()` instead of `as u32`.
- ArduPlane's guided heading controller: `GUIDED_P` = 5000 cd of bank per radian of course error, so
  errors above ~35° already ask for the full 30° bank.
- `MAV_CMD_GUIDED_CHANGE_ALTITUDE` (43001), checked in the source: `COMMAND_INT` only, GUIDED only, z = altitude
  in the command's frame (relative, absolute, terrain all accepted; z 0 and -1 DENIED). param3 "rate", 0 = max.
  But ArduPlane sets its demand to *current altitude* + rate × dt each update, so a few m/s barely moves the
  plane (SITL: 0.6 m/s sink with 6 m/s). Send 0 and shape the descent by moving the target. Cleared by mode change.
- `MAV_CMD_GUIDED_CHANGE_SPEED` (43000): param1 = airspeed or groundspeed, param2 = m/s, param3 = acceleration.
- These commands may be missing from firmware for boards with little flash. Check `COMMAND_ACK`.
- Reference: https://ardupilot.org/dev/docs/plane-commands-in-guided-mode.html

## Hardware

- Suggested, not confirmed as bought: Pi Zero 2 W, Raspberry Pi OS Lite 64-bit
  (`aarch64-unknown-linux-gnu`). Use the Debian 13 trixie based release so its glibc matches the build container. An original Zero needs a different target (ARMv6).
- UART to a free TELEM port (TX, RX, ground). Power the Pi from its own 5 V regulator, not the board.
- No real-time Linux needed; the fast loops run in ArduPilot.

## Development environment

Apple Silicon Mac. Rust runs natively; Docker runs through Colima (VM set to 4 CPUs, 6 GB).

- `docker/sitl`: ArduPlane SITL (tag `ArduPlane-stable`) with the built-in plane model, plus MAVProxy.
  Starts at the Budkovice model airfield (49.0804986, 16.3547408, 265 m, heading 120); override with
  `HOME_LOCATION=lat,lon,alt,heading docker compose up`. The ground station cannot move the simulated plane.
  SERIAL0 = TCP 5760 for the FMS, SERIAL1 = TCP 5762 for a ground station. SITL waits for a client
  on 5760 before it starts.
- Docker (Colima) mounts only the home directory: a `-v` volume from `/tmp` or the scratchpad arrives as an
  empty directory. Put files to mount under the project, e.g. in `target/` (ignored by git).
- `docker/pi`: stand-in for the Pi. Debian 13 trixie arm64 (what Pi OS Lite 64-bit is based on), user `pi`.
  Same architecture and glibc as the real Pi; no Pi kernel, UART or GPIO.
- The `pi` service runs with 512 MB and 1 CPU. Compiling `mavlink` needs more than 512 MB, so the
  `build` service compiles without limits. Don't plan on compiling on the real Pi either.
- Linux build output lives in a Docker volume (`CARGO_TARGET_DIR=/home/pi/target`), apart from the Mac's `target/`.

## Commands

```sh
cargo test                                     # on the Mac
cargo clippy
docker compose run --rm build                  # compile the FMS for the Pi (arm64 Linux)
docker compose up                              # SITL + FMS on the simulated Pi; CDU on http://localhost:8080
docker compose up sitl                         # SITL only; then run the FMS on the Mac:
cargo run -- tcpout:127.0.0.1:5760
docker compose exec sitl mavproxy.py --master tcp:127.0.0.1:5762   # ground station to arm, takeoff, set modes
docker compose run --rm pi bash                # shell on the simulated Pi
./deploy.sh [HOST] [--config]                  # build for the Pi and copy it to ~/fms on the real Pi (default host "fms")
./fms serial:/dev/serial0:921600 fms.toml      # on the real Pi (binary built above); match the board's baud rate
```

`cargo run` without an argument listens on `udpin:0.0.0.0:14550`. The settings file is the second
argument; on the Mac `cargo run` picks up the repo's `fms.toml`, and `docker compose up` passes it to the
simulated Pi. On the real Pi edit it over SSH (or copy it with `scp`) and restart the FMS.
The web CDU is at `http://<computer>:8080/` (`web_address` in `fms.toml`): `localhost` on the Mac, the Pi's
address on its network.

`docker compose up` does not recompile: after a code change run `docker compose run --rm build` first,
or the simulated Pi runs the old binary. Likewise `docker/sitl/run-sitl.sh` is copied into the image:
after editing it run `docker compose build sitl`.
