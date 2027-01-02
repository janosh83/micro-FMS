# micro-FMS

A hobby flight management system (FMS) for an RC plane, written in Rust. It runs on a Raspberry Pi
Zero 2 W in the plane and steers an ArduPilot flight controller over MAVLink. It flies the
waypoints of ArduPilot's mission with its own lateral (LNAV) and vertical (VNAV) navigation.

ArduPilot could fly the mission by itself in AUTO mode. Writing the FMS is the point of the project
(and a way to learn Rust).

Status: flown in ArduPlane SITL (software in the loop), on the Mac and on a real Pi Zero 2 W
through an SSH tunnel. **Not yet flown with a real flight controller.**

## How it works

Three parties share the job:

- **ArduPilot flies**: stabilization, altitude and speed control, failsafes, geofence, return to launch.
- **The FMS decides where to go**: route, turns, wind correction, altitude profile, flight phases.
  Its loop runs at 2 Hz.
- **The pilot has the last word**: the RC transmitter's mode switch goes straight to ArduPilot.
  The FMS commands only while ArduPilot is in GUIDED mode, and it never switches into GUIDED itself.

The FMS sends course over ground, bank limit and altitude targets as `COMMAND_INT`
(`MAV_CMD_GUIDED_CHANGE_HEADING`, `MAV_CMD_GUIDED_CHANGE_ALTITUDE`). It doesn't send plain
waypoints (ArduPilot would then do the navigation) or attitude targets (too sensitive to latency
on a 2 Hz link).

If the FMS stops, ArduPlane keeps flying the last commanded course and altitude until the pilot
changes mode.

### The flight plan

The plan lives in ArduPilot's mission:

1. Draw it in QGroundControl's Plan view and upload it (USB at the field, or the telemetry radio,
   also in flight). Save plans as `.plan` files on the computer.
2. Switch to GUIDED with the transmitter. The FMS downloads the mission on every switch into GUIDED
   and flies it.

The FMS uses the `NAV_WAYPOINT` items in global frames and skips the rest (takeoff, RTL and so on).
Altitudes are taken above home. A speed change (`DO_CHANGE_SPEED`, "Change speed" in
QGroundControl, or a waypoint's "Flight speed") sets the airspeed from the next waypoint's leg on;
the FMS sends it with the course and altitude. Without one it sends no speed and ArduPlane flies its
cruise airspeed (`AIRSPEED_CRUISE`). Groundspeed changes and "back to default" are skipped, as is
throttle. Keep speeds within `AIRSPEED_MIN`..`AIRSPEED_MAX`: ArduPlane refuses others. The FMS
warns about them when it downloads the mission, and notes a refusal. The same mission can be flown in AUTO by ArduPilot alone, as a
fallback and for comparison. No network to the Pi is needed.

### Flight phases

- **Standby**: no route yet, or not in control.
- **Enroute**: on switching into GUIDED, a route already in progress is resumed. Otherwise the plane
  turns from its current track onto a direct line to waypoint 1, then flies the legs. Corners are
  flown as fly-by arcs started at the turn anticipation distance and planned for the full tailwind
  of the turn. Corners of 150° and more, where a fly-by would end far beside the next leg, are
  flown as a teardrop: past the waypoint, out at an angle, a 240° turn back onto the next leg, and
  over the waypoint again. It takes the plane about 400 m from the waypoint in calm air, more in
  wind.
- **Hold**: after the last waypoint, a right-hand orbit tangent to the last leg, at the last
  waypoint's altitude.

Turns onto a faster leg are planned for its speed: the plane speeds up in the turn.

VNAV climbs at once to the next waypoint's altitude. It descends on a path at a set sink rate
(3 m/s), starting at the top of descent. It never commands lower than a minimum altitude (30 m).

Distances ahead, for VNAV and the predictions, are measured along the path as it will be flown:
round the turn arcs and through teardrops.

### Predictions

While enroute the FMS predicts the time to each waypoint and to the end of the route, from the
path ahead, each leg's airspeed (the mission's, or ArduPlane's `AIRSPEED_CRUISE` where it sets none) and the
current wind. ArduPlane's airspeeds are equivalent airspeeds; in thinner air (higher, warmer)
the plane is faster through it. The FMS measures the ratio in flight, true airspeed (groundspeed
minus wind) against ArduPlane's (`VFR_HUD`), averaged over about a minute, and predicts with
true airspeeds. The console line shows the next waypoint and the end: `WP2 in  45 s, end  310 s`.

It predicts the altitudes too: a copy of VNAV is flown ahead along the same path and times, with
the aircraft following its targets at most at `climb_limit_mps` and `sink_limit_mps`. That gives
the altitude where each waypoint's is due, and where each climb ends (top of climb) and each
descent starts (top of descent).

And the battery: the charge used so far (`BATTERY_STATUS`) plus the cruise current for the
time ahead, less ArduPilot's `BATT_CAPACITY`, gives what is left at the end of the route,
shown on the console line: `end  210 s, 2498 mAh left` (`mAh used` if the capacity is not
known). The cruise current starts at `cruise_current_a` in `fms.toml` (10 A, a typical value)
and is then measured: in GUIDED, after 5 s of level flight (the current stays up for a few
seconds after a climb, and a takeoff run is level too, at full throttle), averaged over about
two minutes. Once two minutes are in, the event log says it once: `Cruise current: 11.4 A, two
minutes' average in level flight`, the value to put in `fms.toml`. Climbs take more and descents
less; only the level current is predicted with, so a route mostly climbing is predicted short.

After the route, the FMS keeps `reserve_percent` of the capacity (25%) for landing, and counts
the way home: straight from the last waypoint to ArduPilot's home (the mission's item 0), at
cruise airspeed in the current wind, as an RTL would fly it. On engaging it notes what that
leaves, and how long the hold at the end may last:

```
Battery: 2582 mAh left at home after the route and the way back, reserve 825 mAh (25%): hold up to 9 min
```

When less than the reserve would be left, on engaging or later in flight (a higher current, a
headwind, a long hold), it warns once:

```
WARNING: Battery: 700 mAh left at home after the route and the way back, reserve 825 mAh (25%), 125 mAh short: shorten the route or come back
```

and once more when it is met again, with a minute of hold to spare. The console line shows the
hold time too (`hold 9 min`); in the hold, what is left of it (`hold 56 s to the reserve`). The
hold is taken at the level current: its bank costs a little more. The FMS only warns: coming
back is the pilot's call, as is ArduPilot's own battery failsafe (`BATT_LOW_MAH`,
`BATT_FS_LOW_ACT`), which should stay set.

Each waypoint reached (where the route moves on, at its turn) is noted in the event log against
the predictions, for calibrating them on the real plane:

```
WP3 reached at 67.5 s, predicted 49.7 s (+17.7 s, +36%); leg 30.5 s, predicted 25.4 s (+5.1 s, +20%); at 100 m, predicted 100 m
```

The first time counts from when the route started or resumed, predicted then. The leg is from
the waypoint before, predicted when that was reached, with the wind estimate of that moment: a
leg that is off where the whole is not means the model is; the whole off where the legs are not
means the wind estimate was, at the start. Predictions measure along the path from abeam the
aircraft, so a plane far off the track arrives later than predicted.
They are advice only and never change a command. In the simulator they come within 3% of the
flown times (`docs/testing.md`, "Predictions"). More to come: see the roadmap in `CLAUDE.md`.

### Web CDU

A read-only page served by the FMS, at `http://<pi address>:8080/` (`http://localhost:8080` when
running on the Mac). It shows the route, the active leg and what is left of the turn onto it (a
teardrop's arcs and line too), the next turn dashed as planned for the current wind, the hold, the
aircraft and its trail, the commanded course, the tops of climb and descent, phases and modes, wind, position age, and an event log. It is self-contained (no
internet needed at the field) and updates twice a second by server-sent events. `GET /api/state`
gives the same data as JSON.

The flight plan table lists every waypoint with its altitude and speed (`—`: none set, cruise).
While enroute it adds the predictions for the waypoints ahead: distance along the path (to abeam
the waypoint, halfway round its turn), time to go (ETE) and clock time of arrival (ETA, by the
phone's or computer's clock), and a total to the end of the route. Passed waypoints are dimmed,
the next one is magenta. Where the predicted altitude misses the plan's by more than 15 m (the
same as the `WARNING:`), the ALT cell turns amber as planned→predicted, e.g. `60→83`. The map
marks the tops of climb and descent ahead (T/C, T/D, amber) with the altitude there. BATT is
the charge predicted left at each waypoint and at the end (USED, the charge used, if
`BATT_CAPACITY` is not known). The BATTERY section below shows the charge used, the current
predicted with ("(setting)" until measured), what is left at home after the route and the way
back against the reserve, and how long the hold may last (in the hold: how much longer); the
last two turn amber when short. The times are rough for the first half minute or so after takeoff, while
ArduPilot's wind estimate settles (see "Predictions").

It listens on every network by default. It accepts no input.

### Flight log

Every MAVLink message to and from the aircraft is written to a numbered `.tlog` file
(`logs/fms-0001.tlog`, ...), a new one per run, in `log_dir` relative to where the FMS was started
(`~/fms/logs` on the Pi). That's about 6 MB an hour. The format is the one QGroundControl and
MAVProxy write: QGroundControl can replay it, MAVExplorer can plot it, and in Python:

```python
from pymavlink import mavutil
log = mavutil.mavlink_connection("logs/fms-0001.tlog")
while (msg := log.recv_match(type=["GLOBAL_POSITION_INT", "COMMAND_INT"])) is not None:
    print(msg._timestamp, msg)
```

The FMS's own messages come from component 191. Files are numbered rather than dated because
the Pi has no clock of its own away from a network. A log that can't be written is reported, and
the FMS flies on without it.

### Replay

```sh
cargo run -- replay:logs/fms-0003.tlog
cargo run -- replay:logs/fms-0003.tlog --speed 10   # ten times as fast
```

This plays a flight log back through the whole FMS (control loop, mission downloads, web CDU) in
real time, instead of connecting to an aircraft. `--speed N` (above 0, at most 100) runs the whole
FMS on a clock N times as fast: ticks, position age, mission timeouts and the replay's pace
together. Change the code or `fms.toml` and replay the same flight to see what the FMS would have
decided. The replaying FMS's commands go nowhere, the original FMS's messages in the log are left
out, and no new log is written.

At the end the replay compares its course and altitude commands with the original FMS's in the
log, pairing each with the one sent within 0.25 s of log time:

```
Commands, replay against the original:
  course   961 original, 961 replayed: 938 the same, 23 differ (at most 0.9°), 0 only in the original, 0 only in the replay
  altitude 961 original, 961 replayed: 961 the same, 0 differ (at most 0.0 m), 0 only in the original, 0 only in the replay
  First 10 of 23 differences:
     233.8 s  course   247.3° at 5.66 m/s² -> 247.8° at 5.66 m/s²
```

"The same" means within 0.5° or 0.5 m, with the same bank limit (as m/s²). At 1x an unchanged FMS
commands exactly what it did in flight. Faster, a tick may use the next position (they come at
10 Hz), so in turns a few courses differ by up to about 1°: that log, at 10x. The aircraft in the log
doesn't react to the replay's commands, so a replay shows the decisions, not their effect. Logs
from QGroundControl or MAVProxy can be replayed too.

## Code layout

| File | Contents |
|------|----------|
| `src/main.rs` | Startup, connection, threads (receive, requests, control loop) |
| `src/control.rs` | Control loop state: messages in, commands out, event log |
| `src/fms.rs` | Flight phases (Standby / Enroute / Hold), engage, update |
| `src/route.rs` | Route through the waypoints: active leg, turn arcs, tuning |
| `src/lnav.rs` | Lateral navigation math: legs, arcs, orbits, turns, wind |
| `src/vnav.rs` | Vertical navigation: altitude target, top of descent |
| `src/predict.rs` | Predictions: time to each waypoint and to the end of the route |
| `src/mission.rs` | Mission download from ArduPilot and waypoint selection |
| `src/params.rs` | Startup check of ArduPilot's failsafe settings |
| `src/guided.rs` | Building the GUIDED `COMMAND_INT` messages |
| `src/config.rs` | Settings from `fms.toml` |
| `src/link.rs` | MAVLink receive with timeout handling, request/reply with retries |
| `src/tlog.rs` | Flight log: a connection wrapper that writes every message to a `.tlog` file, and a reader |
| `src/replay.rs` | A connection that plays a `.tlog` back at the clock's pace |
| `src/compare.rs` | Comparing a replay's commands with the original flight's |
| `src/clock.rs` | The FMS's clock: real time, or faster for a replay |
| `src/sim.rs` | Closed-loop simulator for tests: a simple plane flying the FMS's commands |
| `src/fake.rs` | The control loop against a fake connection and that plane, for tests |
| `src/web.rs`, `src/cdu.html` | Web CDU |
| `tools/failsafe_test.py` | SITL test: the GCS and RC failsafes still work with the FMS steering |

The navigation math (`lnav`, `vnav`, `route`, `fms`) has no MAVLink or I/O in it and is unit tested.
`cargo test` also flies whole routes with the FMS in the loop (`sim.rs`): a simple plane that
responds like ArduPlane in GUIDED, calibrated to SITL. It flies a square, corners and reversals,
the SITL reversal mission, and descents (calm, in wind, into a turn, too steep, below the minimum
altitude), and checks the predicted times against the flights. `cargo test sim -- --nocapture` prints what
each simulated flight did (path error, bank, altitudes). It is a model: check in SITL what matters.

`fake.rs` runs the control loop itself the same way, through a fake connection: heartbeats, GPS,
wind and positions go in as the aircraft would send them, and the plane flies the MAVLink commands
that come out. It checks that commands go out only in GUIDED, stop on leaving it and with a stale
position, wait for a 3D fix, that GUIDED fetches the mission and checks the settings, that a
refused command and a new plan are handled, and that the square is flown as in `sim.rs`.

## Settings

`fms.toml` holds the tuning (bank limits, lookahead, `GUIDED_P`, descent rate, minimum altitude),
the cruise current the battery predictions start from and the reserve to land with, the web address and the flight log directory. Every key is documented in the file. Keys left out take the defaults, which are the
values in the repo's file. A misspelled key or an unusable value stops the FMS before it connects.
The FMS reads the file at startup, so restart it after a change.

Set `heading_gain` to the aircraft's `GUIDED_P` parameter, `sink_limit_mps` to its
`TECS_SINK_MAX` and `climb_limit_mps` to its `TECS_CLMB_MAX` (which should be what the plane can
climb). When a route starts or resumes in the air, the FMS predicts the altitudes (see
"Predictions") and gives a `WARNING:` for each waypoint it would miss by more than 15 m, high
after a descent or low after a climb steeper than those limits at the current airspeed and wind:
`WARNING: WP2 predicted at 83 m where 60 m is due, 23 m high: steeper than the sink limit at this
airspeed and wind`. Move the waypoints apart or change their altitudes in QGroundControl. (Every
descent arrives ~9 m high, ArduPlane's lag: hence the 15 m.) On the ground the airspeed is
unknown, so it only says the altitudes were not checked. `teardrop_bank_deg` trades a teardrop's
size in wind against how well the plane can hold it: recheck it once the real plane's turn rate is
known.

## Development

Requirements: Rust, and Docker for SITL and the Pi build (on the Mac this runs through Colima).

```sh
cargo test                     # unit tests
cargo clippy

docker compose up sitl         # ArduPlane SITL only, waiting on TCP 5760
cargo run -- tcpout:127.0.0.1:5760      # FMS on the Mac against SITL
docker compose exec sitl mavproxy.py --master tcp:127.0.0.1:5762   # ground station: arm, takeoff, modes
```

QGroundControl can connect to TCP 5762 to upload missions.

SITL starts at the Budkovice model airfield. Another start position:
`HOME_LOCATION=lat,lon,alt,heading docker compose up`. Wind is set with the SITL parameters
`SIM_WIND_SPD` and `SIM_WIND_DIR`.

### Simulated Pi

`docker/pi` is a Debian 13 trixie arm64 container with 512 MB and one CPU: same architecture and
glibc as Raspberry Pi OS Lite 64-bit.

```sh
docker compose run --rm build  # compile for arm64 Linux (needs more memory than the Pi has)
docker compose up              # SITL plus the FMS on the simulated Pi; CDU on http://localhost:8080
docker compose run --rm pi bash
```

`docker compose up` doesn't recompile, so run the build first after a code change.

### Real Pi

```sh
./deploy.sh [HOST] [--config] [--service]  # build and copy to ~/fms on the Pi (default host "fms")
```

`deploy.sh` copies `fms.toml` only if the Pi has none (tuning edited at the field is kept), or
when given `--config`; the same for `fms.env` (below), without a way to replace it. If the FMS
runs as a service, it stops it, and the service starts the new binary 2 s later (no sudo
needed); otherwise restart the FMS by hand. Not with the plane in the air: a restart starts the
route again (see "Service").

#### Service

`./deploy.sh --service` (once) installs the FMS as a systemd service (`deploy/fms.service`), so it
starts at boot, with no one logged in:

- It connects to `FMS_ADDRESS` in `~/fms/fms.env` (`serial:/dev/serial0:921600` to begin with:
  set the flight controller's port baud rate), with `~/fms/fms.toml`, logging to `~/fms/logs`.
- A connection that cannot be opened (the UART not enabled yet, a TCP server not listening) is
  tried again every 2 s by the FMS itself, which says so once: `Cannot connect: Connection
  refused (os error 111). Trying again every 2 s`, then `Connected`. A serial port opens whether
  or not the board is powered, so with the board wired it just waits for its heartbeats.
- A crash or a lost link: it starts again 2 s later, without ever giving up. It never changes
  the flight mode, so it takes over only if the pilot has GUIDED selected, and then it starts
  the route again from waypoint 1 (SITL: killed on leg 4, back in command 2 s later, turning
  back to waypoint 1). The plane flies its last heading in between.
- A command line, an address (e.g. `tcput:...`) or `fms.toml` that cannot be used (exit code 2)
  stops it for good: wrong settings must never fly. `systemctl status fms` then says "failed"; fix the file and
  `sudo systemctl restart fms`.

```sh
journalctl -u fms -f                 # its console (the Pi's user is in group adm)
sudo systemctl restart fms           # after editing fms.toml or fms.env
sudo systemctl disable --now fms     # stop it, and not at boot either
```

Run it by hand (below) only with the service stopped: both would use the serial port.

Against SITL on the Mac, through an SSH tunnel:

```sh
ssh -R 5760:127.0.0.1:5760 fms
cd fms && ./fms tcpout:127.0.0.1:5760 fms.toml
```

With the flight controller on the Pi's UART (match the board's baud rate):

```sh
./fms serial:/dev/serial0:921600 fms.toml
```

Usage: `fms [ADDRESS] [SETTINGS_FILE] [--speed N]`. ADDRESS is a MAVLink address as above, or
`replay:FILE` to play back a flight log, `--speed N` times as fast as real time (replay only). Without an address it listens on `udpin:0.0.0.0:14550`.
Without a settings file it uses `./fms.toml` if present, else the defaults.

## Hardware

- Raspberry Pi Zero 2 W, Raspberry Pi OS Lite 64-bit (trixie).
- UART (TX, RX, ground) to a free TELEM port on the flight controller. Set that port's
  `SERIALx_PROTOCOL = 2` (MAVLink 2).
- Power the Pi from its own 5 V regulator, not from the flight controller.

## Before flying

1. Run the FMS on the Pi with the plane still simulated.
2. Fly the plane with ArduPilot alone.
3. Only then fly with the FMS, at a safe altitude and within sight, with geofence and return to
   launch set up in ArduPilot.

`docs/flight-tests.md` lists the checks for each stage, with what SITL and the simulator expect,
and what to calibrate from the logs afterwards.

ArduPilot settings to check, because the defaults do nothing in GUIDED:

- `FS_LONG_ACTN = 1`: return to launch on a long failsafe. The default 0 means "continue", so
  in GUIDED the plane would go on following the FMS after losing the RC link or the ground station
  (seen in SITL: RC lost, still GUIDED 30 s later).
- `FS_GCS_ENABL = 1` if a ground station is used in flight (it is off by default).
- `MAV_GCS_SYSID` = the ground station's ID (255 for QGroundControl), with `MAV_GCS_SYSID_HI`
  not covering 1. The FMS sends as system 1, so it then can't count as the ground station:
  tested in SITL, the failsafe still switched to RTL with the FMS connected and steering.
- `THR_FAILSAFE = 1` (the default): a lost RC link is detected and acted on.

The FMS reads these when it connects and on every switch into GUIDED. It prints a summary line
(again only if something changed), plus a `WARNING:` for
`FS_LONG_ACTN = 0`, `THR_FAILSAFE` 0 or 2, or ground station IDs that include its own. They
appear in the CDU's event log too. It only warns: it flies whatever the settings. Older
firmware calls `MAV_GCS_SYSID` `SYSID_MYGCS`, which is read instead.

It checks the guided commands the same way, with a second summary line:

```
Guided commands: present (GUIDED_P 5000), TECS_SINK_MAX 5 m/s, TECS_CLMB_MAX 5 m/s, ROLL_LIMIT_DEG 65°
```

- `GUIDED_P` missing: the firmware was built without the guided heading and altitude commands
  (builds for boards with little flash leave them out), and the FMS cannot steer it. Use a full
  ArduPlane build. Reading the parameter tells without sending a flight command.
- `GUIDED_P`, `TECS_SINK_MAX` or `TECS_CLMB_MAX` different from `heading_gain`,
  `sink_limit_mps` or `climb_limit_mps` in `fms.toml`: set the `fms.toml` value to the aircraft's.
- `ROLL_LIMIT_DEG` below `max_bank_deg`: ArduPlane will bank less than the FMS plans for.

And the airspeeds, with a third line (SITL's values):

```
Airspeed: cruise 22 m/s, range 10-30 m/s
```

- `AIRSPEED_CRUISE` is what the predictions fly legs at where the mission sets no speed. Not
  read: they use the current airspeed, with a `WARNING:`.
- A mission speed outside `AIRSPEED_MIN`..`AIRSPEED_MAX` gets a `WARNING:` naming the waypoint
  it starts at: ArduPlane would refuse it and keep its speed. Checked on each download once the
  settings are known.
- Older firmware (before 4.5) calls them `TRIM_ARSPD_CM` (in cm/s), `ARSPD_FBW_MIN` and
  `ARSPD_FBW_MAX`, which are read instead.

And the battery (SITL's):

```
Battery: monitor 4, capacity 3300 mAh
```

- `BATT_MONITOR = 0`: no battery monitor, so no battery predictions (`WARNING:`).
- `BATT_CAPACITY` not read or 0: the charge used is predicted, not what is left (`WARNING:`).

Test results so far are in [docs/testing.md](docs/testing.md).
