# FMS for an ArduPilot RC plane

A hobby flight management system in Rust. It runs on a Raspberry Pi Zero 2 W in an RC plane and
sends targets to an ArduPilot board over MAVLink. Writing our own FMS is the point of the project.
See `README.md` for the overview, code layout, setup and commands, and `docs/testing.md` for SITL
results. Add new test results there, not here. `docs/flight-tests.md` is the checklist for the real
plane: keep its expected values in step when SITL or simulator results change.

## Working with me

- I know Python and am using this project to learn Rust. Explain Rust concepts as they come up,
  comparing with Python where that helps.
- Work in small steps, each one runnable or testable.
- Use English for code, comments and conversation.
- Keep `README.md` up to date when behaviour, settings or commands change.

## Architecture rules

- **ArduPilot flies**: stabilization, altitude and speed control, failsafes, geofence.
- **The FMS decides where to go**: route, LNAV, VNAV, flight phases. Its loop runs at 2 Hz.
- **The RC transmitter has the last word**: its mode switch goes straight to ArduPilot.
- Control level: course, altitude and airspeed targets in GUIDED mode, sent as `COMMAND_INT`.
  Airspeed only where the mission sets one (`DO_CHANGE_SPEED`), for the legs after it.
  Not plain waypoints (ArduPilot would do the navigation) and not attitude targets (latency).
- Keep navigation math (`lnav`, `vnav`, `route`, `fms`) free of MAVLink and I/O so it can be unit tested.
  `sim.rs` (test-only) flies routes through `Fms` with a plane model calibrated to SITL; its limits
  have a margin over what it flew when set. Re-calibrate `Model::default()` against SITL or the real
  plane rather than loosening a limit to make a test pass. `fake.rs` (test-only) runs `Control`
  itself against a fake connection (`FakeLink`) and a rig playing the aircraft and the other
  threads, with the same plane: MAVLink-level behaviour (modes, fix, timeouts, requests) goes there.
- The plan lives in ArduPilot's mission (uploaded by QGroundControl), downloaded on every switch into
  GUIDED. It is *not* loaded from a file. ArduPlane (this version, without MAVLink 2 extensions)
  gives no notice of a new upload, hence the download on entering GUIDED.
- The control loop's state (`Control`) is owned by the main thread only: no locks. Other threads talk
  to it over `mpsc` channels: the request thread does mission downloads and the
  parameter check (failsafe, guided commands) (`Request` in, `Event` back), one at a time, with replies routed to it by the
  receive thread; the web CDU gets snapshots through a `watch` channel (`send_replace`,
  never blocks). `async` only in `web.rs`, in its own thread.
- The flight log is a wrapper around the connection (`tlog::Logged`, implementing `MavConnection`):
  everything sent or received through it is logged, so new code needs nothing extra. Logging
  never stops the FMS: a failed write ends the log only. `replay:FILE` as the address swaps in
  `replay::Replay`, which plays a log back; `fly` in `main.rs` is generic over both.
  The FMS's own messages (component 191, `link::FMS_COMPONENT`) are skipped on replay, but its
  course and altitude commands are kept and compared with the replay's (`compare.rs`, pure logic).
  At 1× the comparison is exact; faster, a tick may see the next 10 Hz position (~1° in turns).
- Time comes from `clock::Clock` (real time, or N× for `--speed` in a replay), never from
  `Instant::now()` directly. `Control::handle` and `tick` take `now` as an argument. Durations are
  in clock time; convert with `clock.real_time()` only for actual waiting (`recv_timeout`, sleep).
- The web CDU has view types of its own, so its JSON does not follow internal changes.
- Settings errors stop the FMS before it connects. A broken `fms.toml` must never fly.
  A test keeps `fms.toml` equal to `Tuning::default()`.

## Design notes (non-obvious, keep in mind when changing them)

- Compare against course over ground, not heading, so wind is handled.
- Turn arcs, entry turns and the hold are planned for the highest groundspeed of the turn (airspeed +
  wind if it passes downwind), so they can be held at full tailwind. A turn onto a faster leg is
  planned for that leg's airspeed (SITL speeds up 16 → 28 m/s in ~11 s, most of a 90° turn).
- On an arc the commanded course leads the tangent by the error ArduPlane needs to hold the arc's bank:
  bank `atan(v²/gR)`, error `bank_cd / GUIDED_P` rad (`lead_for_bank_deg`). ArduPlane banks in
  proportion to course error, so a steady turn needs a steady error.
- Above 120° of course change the anticipation is capped at `R tan 60°` and the radius tightened, down
  to `sharp_turn_bank_deg`. Beyond that the arc ends beside the next leg by `(R tan(Δ/2) - anticipation) sin Δ`.
- From 150° (`route::TEARDROP_FROM_DEG`) a corner is a teardrop instead (`lnav::teardrop`): a fly-by
  turning away by `240° - Δ` at the waypoint, an outbound line of `R |tan 120°|` ≈ 1.7 R, and a 240°
  turn back that ends on the next leg's line before the waypoint, which is then flown over again.
  Radius: `max(R(airspeed, turn_bank_deg), R(highest groundspeed of the 240°, teardrop_bank_deg))`,
  so a tailwind grows it only until its fastest point needs `teardrop_bank_deg` (22.5°). A route's
  turn is a list of segments (arc, line, arc) flown in order. Sweep and bank were picked in the
  simulator: at 25° the SITL plane (80% of the turn rate) has no bank left and trails by ~60 m;
  a minimum straight line before the turn back helped less than a lower bank.
- Fly-by waypoints are never overflown: a waypoint's altitude is due where the turn after it starts.
- Arcs are planned at 20° bank while ArduPlane may use 30°, leaving bank to correct with.
- A position older than 2 s is not used: no commands are sent (ArduPlane keeps the last targets).
  GUIDED selected without a usable position: the route starts with the first one that comes.
- Positions are ignored until `GPS_RAW_INT.fix_type >= 3`. Before that SITL reports lat/lon near,
  not exactly, 0,0.
- `main` prints errors with `Display` (a `main` returning `Result` would print `Debug`).
  Exit code 2 (`SETTINGS_ERROR`) for a command line, address or `fms.toml` that cannot be used,
  1 for the rest: the systemd service restarts on anything but 2 (`RestartPreventExitStatus`).
  A connection that will not open is retried inside the FMS, not by restarting it.

## Formulas

- Course: `track - atan(cross_track / lookahead)`, cross-track positive when right of track.
- Turn radius: `R = v^2 / (g * tan(bank))`; about 33 m at 15 m/s and 35 deg.
- Turn anticipation distance: `R * tan(course_change / 2)`.
- Top of descent: `groundspeed * height_to_lose / descent_rate`; 100 m to 40 m at 3 m/s and 15 m/s is 300 m.

## Known weaknesses

- Predictions are only as good as ArduPilot's wind estimate, which settles slowly after takeoff
  (SITL, 8 m/s: 3.4 m/s on selecting GUIDED, 7 m/s after 30 s). Then a route into the wind is
  predicted 10% early. Without an airspeed sensor it may be slower still: check on the real plane.
  Engaged straight after a takeoff downwind, the first turn was planned for that low wind and
  overshot by 247 m (SITL, 8 m/s). Predictions measure from abeam, so they leave out the way back
  to the track.
- Corners of ~131-150° are still fly-bys that end beside the next leg (42 m at 135° in the simulator).
- Teardrops are large: 435 m from the waypoint calm, up to 722 m with 8 m/s of wind (SITL). Mind
  the geofence and line of sight. In that wind they trail by up to 36 m (SITL at 22.5°; 67 m at
  25°). Recheck `teardrop_bank_deg` once the real plane's turn rate is known: a plane that turns
  better could use 25°.
- The plane trails arcs on the outside: SITL turned at ~80% of the ideal rate, plus roll-in lag.
  Calibrate on the real plane.
- Descents trail the path by ~10 m (ArduPlane's lag; SITL and simulator agree), so the plane is
  ~9 m high where a waypoint's altitude is due and gets there 60-150 m later. Leading the path by
  the lag would fix it, once the real plane's lag is known. A descent steeper than ArduPlane's
  sink limit (`sink_limit_mps`, `TECS_SINK_MAX`) arrives late (47 m high for 140 m in 400 m,
  simulator), as does a climb steeper than `climb_limit_mps` (`TECS_CLMB_MAX`). The FMS warns
  on engaging in the air when the predicted altitude misses by more than 15 m
  (`Fms::altitude_misses`); on the ground the airspeed is unknown, so it says they were not
  checked.

## Roadmap

Steps 1-7 are done (LNAV with turns and wind, phases, VNAV, settings file, threads, web CDU).
In progress (branch `predictions`): step 8, predictions, advisory only (never change a command):

1. Path ahead along the real turns and teardrops (`Route::path_ahead`); VNAV's distances use it. Done.
2. Time to go per waypoint (`predict.rs`, `Fms::predict`): within 3% of `sim.rs` flights; legs
   without a mission speed at `AIRSPEED_CRUISE` (read at startup), made true airspeeds by the
   ratio measured from `VFR_HUD` (`predict::AirspeedRatio`). Flown in SITL. Done.
3. Flight plan table on the CDU (distance, ETE, ETA, altitude, speed). Done; check it on a phone.
4. Vertical: climb limit (`TECS_CLMB_MAX`), altitudes predicted by flying a copy of VNAV ahead,
   T/C and T/D on the map, warning on engaging for altitudes missed by more than 15 m (replaced
   `vnav::steep_descents`). Done; within 0.6 m of SITL.
5. Battery (electric plane): `BATTERY_STATUS`, mAh per waypoint and at the end (done: the
   current measured in GUIDED level flight, starting from `cruise_current_a`, typical 10 A;
   SITL within 15 mAh once measured), hold endurance and reserve check including the way home
   (done: `Fms::reserve`, warned once when short; SITL within 8 mAh), CDU (done). Check the
   cruise current and the reserve on the real plane.
6. Predicted vs actual waypoint times in the event log, for calibration: from the start and per
   leg (`predict::EtaCheck`). Done; SITL calm within 2.5 s, legs in settled wind within 3%.

Candidates next:

- Fully deterministic replay at any speed would need the threads to run in lockstep on log time.
- Resume the route after a restart (the service restarts a crashed FMS in 2 s, which then flies
  back to waypoint 1): e.g. from the leg the aircraft is on, or saved progress.
- Reconnect after the link ends, inside the FMS (`fly`'s threads surviving a new connection),
  instead of exiting for the service to restart: the route's progress would be kept. Opening a
  connection is already retried (`link::open_with_retry`).
- More phases, CDU input (decide access first).

Flight order: FMS on the Pi with the plane simulated, then ArduPilot alone, then the FMS, at a safe
altitude and within sight.

## Safety rules for the code

- Send flight commands only while ArduPilot reports GUIDED (`HEARTBEAT.custom_mode == 15` on ArduPlane).
- Never switch the aircraft into GUIDED automatically. The pilot does that.
- Assume that if the FMS crashes, the plane keeps flying the last commanded heading. ArduPilot documents
  a timeout only for attitude targets.
- The FMS must not hide a lost ground station from ArduPilot's GCS failsafe. ArduPlane 4.7.3 resets
  it only on `HEARTBEAT`, `RC_CHANNELS_OVERRIDE` or `MANUAL_CONTROL` from a system ID in
  `MAV_GCS_SYSID`..`_HI` (default 255 only). The FMS sends as system 1 and sends none of these:
  keep it so, and never let `MAV_GCS_SYSID`/`_HI` cover 1. Checked in SITL (`docs/testing.md`).
- ArduPlane's defaults do nothing in GUIDED: `FS_GCS_ENABL = 0`, and `FS_LONG_ACTN = 0` means
  "continue", so a long failsafe (GCS, or RC loss) in GUIDED would keep the FMS flying. The real
  plane needs `FS_LONG_ACTN = 1` (RTL).
- Geofence and return-to-launch are configured in ArduPilot, independent of this code.
- The web CDU is read-only and listens on every network by default (`web_address`). Before it accepts any
  input (plan changes, tuning), decide who may use it: anyone on the Pi's network could reach it.

## MAVLink notes

- Crate `mavlink` 0.21. Its API changes between versions, so many online examples will not compile.
  Default features are off; only `std`, `dialect-ardupilotmega` (includes common) and the TCP, UDP and
  serial transports are on. Its `serde` feature stays off. Turn it on only if the web CDU needs to
  serialize MAVLink messages.
- `recv()` in `link.rs` retries on read timeouts: `mavlink` gives up after 100 ms on TCP and 1 ms on serial.
- The connection ignored MAVLink 1 in testing. Real board: set `SERIALx_PROTOCOL = 2` on the Pi's port.
- `MavHeader.system_id` is `u32`, but `target_system` in messages is `u8`.
- Without default features there are no MAVLink 2 extension fields (feature `mav2-message-extensions`):
  e.g. no `mission_type` or `MISSION_CURRENT.mission_id`.
- The `_INT` mission frames (e.g. 6, `GLOBAL_RELATIVE_ALT_INT`) are deprecated in the crate, but QGroundControl
  still sends them.
- We send with the aircraft's system ID and component ID 191.
- Generated enums have an `Unknown(..)` variant, so use `.to_raw()` instead of `as u32`.
- `MAV_CMD_GUIDED_CHANGE_HEADING` (43002), checked in the ArduPlane source: `COMMAND_INT` only, GUIDED only.
  param1 = `HEADING_TYPE` (0 course over ground, 1 heading), param2 = degrees in [0, 360) (360 is DENIED),
  param3 = centripetal acceleration in m/s² (not deg/s): bank limit `atan(a/g)`, capped by `ROLL_LIMIT_DEG`,
  minimum 0.05. Each command resets the heading integrator, so send at ~2 Hz, not 10. Any mode change
  clears the target.
- ArduPlane's guided heading controller: `GUIDED_P` = 5000 cd of bank per radian of course error, so
  errors above ~35° already ask for the full 30° bank. `GUIDED_P` is `heading_gain` in `fms.toml`.
- `MAV_CMD_GUIDED_CHANGE_ALTITUDE` (43001), checked in the source: `COMMAND_INT` only, GUIDED only, z = altitude
  in the command's frame (relative, absolute, terrain all accepted; z 0 and -1 DENIED). param3 "rate", 0 = max.
  But ArduPlane sets its demand to *current altitude* + rate × dt each update, so a few m/s barely moves the
  plane (SITL: 0.6 m/s sink with 6 m/s). Send 0 and shape the descent by moving the target. Cleared by mode change.
- Airspeed parameters, read by `params.rs`: `AIRSPEED_CRUISE`, `AIRSPEED_MIN`, `AIRSPEED_MAX`
  (m/s; before 4.5 `TRIM_ARSPD_CM` in cm/s, `ARSPD_FBW_MIN`, `ARSPD_FBW_MAX`). SITL: 22, 10-30.
- Parameters (`params.rs`): `PARAM_REQUEST_READ` by name, index -1. ArduPlane 4.7 answers a missing
  name with `PARAM_ERROR`; older versions don't answer at all, so a timeout means "missing" too.
  Values are `f32` whatever the type. `param_id` is a `CharArray<16>`: `"NAME".into()`, `.to_str()`.
- `MAV_CMD_GUIDED_CHANGE_SPEED` (43000), checked in the source: `COMMAND_INT` only, GUIDED only.
  param1 must be 0 (`SPEED_TYPE_AIRSPEED`, else DENIED), param2 = m/s (FAILED outside
  `AIRSPEED_MIN`..`AIRSPEED_MAX`), param3 = acceleration, 0 = max. Cleared by mode change (back to
  `AIRSPEED_CRUISE`); a repeat of the same value is ignored, so sending it every tick is harmless.
- Mission `DO_CHANGE_SPEED`: param1 0 airspeed / 1 groundspeed, param2 m/s (-1 no change,
  -2 back to default), param3 throttle.
- These commands may be missing from firmware for boards with little flash (built without
  `AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED`): then they are answered `UNSUPPORTED`, and the
  `GUIDED_` parameters are missing too. The startup check reads `GUIDED_P` to tell, rather than
  sending a flight command outside GUIDED. A `COMMAND_ACK` other than ACCEPTED is noted too.
- Reference: https://ardupilot.org/dev/docs/plane-commands-in-guided-mode.html

## Hardware

- Pi Zero 2 W, Raspberry Pi OS Lite 64-bit (`aarch64-unknown-linux-gnu`), the Debian 13 trixie based
  release so its glibc matches the build container. An original Zero would need ARMv6.
- The real Pi is reached as `ssh fms`, an alias in the Mac's `~/.ssh/config` with a key of its own.
- No real-time Linux needed; the fast loops run in ArduPilot.

## Development environment

Apple Silicon Mac. Rust runs natively; Docker runs through Colima (VM set to 4 CPUs, 6 GB).

- SITL keeps its parameters and mission between runs, inside the container: `docker compose restart
  sitl` keeps them, `up --force-recreate` or `down` loses them (the mission can be re-uploaded from a
  flight log's `MISSION_ITEM_INT`s). `RTL_AUTOLAND = 1` is set there: the stored mission has a
  DO_LAND_START, and ArduPlane refuses to arm without it. A `pymavlink` script run in the `sitl`
  container (`docker exec`) can act as the pilot: mode TAKEOFF, arm, then GUIDED.
- Docker (Colima) mounts only the home directory: a `-v` volume from `/tmp` or the scratchpad arrives as an
  empty directory. Put files to mount under the project, e.g. in `target/` (ignored by git).
- SITL: SERIAL0 = TCP 5760 for the FMS, SERIAL1 = TCP 5762 for a ground station. SITL waits for a client
  on 5760 before it starts. The ground station cannot move the simulated plane.
- The `pi` service runs with 512 MB and 1 CPU. Compiling `mavlink` needs more than 512 MB, so the
  `build` service compiles without limits. Don't plan on compiling on the real Pi either.
- Linux build output lives in a Docker volume (`CARGO_TARGET_DIR=/home/pi/target`), apart from the Mac's `target/`.
- `docker compose up` does not recompile: after a code change run `docker compose run --rm build` first.
  After editing `docker/sitl/run-sitl.sh` run `docker compose build sitl`.

## Commands

```sh
cargo test
cargo clippy
docker compose up sitl                         # SITL only, then:
cargo run -- tcpout:127.0.0.1:5760             # FMS on the Mac; CDU on http://localhost:8080
cargo run -- replay:logs/fms-0001.tlog         # play a flight log back in real time
cargo run -- replay:logs/fms-0001.tlog --speed 10   # ... ten times as fast (at most 100)
docker compose exec sitl mavproxy.py --master tcp:127.0.0.1:5762   # arm, takeoff, set modes
docker compose run --rm build && docker compose up                 # SITL + FMS on the simulated Pi
./deploy.sh [HOST] [--config] [--service]      # build and copy to the real Pi; --service installs it
```
