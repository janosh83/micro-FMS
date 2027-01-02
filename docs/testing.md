# Test results

Flights in ArduPlane SITL (`ArduPlane-stable`, built-in plane model) at the Budkovice model
airfield, airspeed about 22 m/s, unless noted. Errors are distances from the planned path.
New results go at the end of their section. Note the date and the commit when adding them.

## Lateral navigation (LNAV)

**Square of 90° right turns.**

- Calm: turns within 17-19 m outside the arc, legs within ~5 m, no overshoot.
- Wind 7 m/s from 120° (`SIM_WIND_SPD` / `SIM_WIND_DIR`): worst turn (crosswind to downwind) was
  46 m before the wind work, 23 m after it. Upwind turns ~12 m. Legs within 1-8 m.

The remaining error is that the plane trails the arc on the outside. The SITL plane, commanded 30°,
turned only as fast as a coordinated 25° bank (~80% of the ideal turn rate), and the FMS assumes
the ideal. A real plane will differ, so calibrate in flight. Roll-in lag adds to it, and starting arcs
1-2 s earlier would help. The load-factor limit was not the cause (`AIRSPEED_MIN` 10, airspeed 22).

**Direct-to.** GUIDED selected while flying away from waypoint 1 (track 265°, waypoint at 107°):

- Without an entry turn: swung 232 m off the direct leg.
- With the entry turn (left 198°): within 16 m. A 96° entry turn: within 14 m.

**Sharp corners.** Zig-zag, wind 4 m/s, turns planned for 26.7 m/s (R 200 m at 20°, 156 m at 25°).
Gap from the end of the arc to the next leg, as predicted by the formula:

| Corner | `sharp_turn_bank_deg = 20` (old behaviour) | `= 25` |
|--------|------|------|
| 135°   | 96 m  | 34 m  |
| 150°   | 190 m | 117 m |
| 177°   | 372 m | 298 m |

## Hold

Wind 7 m/s: orbit held within 21 m, groundspeed 15-30 m/s around it.

## Vertical navigation (VNAV)

Square at 80 / 120 / 60 / 60 / 100 m, wind 4 m/s:

- Climbs and level-offs on time.
- The 120 → 60 m descent starts at its top of descent and trails the path by ~10 m (ArduPlane's sink
  limit): 70 m at the turn start, 60 m soon after.
- No command refused. Lateral within 12-24 m apart from the direct-to leg.

## Mission

Triangle uploaded with takeoff and RTL items, flown with a LOITER interruption and a resume.

## Threads and timing

- Ticks 0.495-0.505 s apart.
- Plan changed in flight (new upload, LOITER, GUIDED): resumed the old route at once, switched to the
  new plan 160 ms later when the download arrived.
- SITL container paused 4 s (`docker pause`): "No position for 2.1 s: not commanding", then
  "Position back" on resume.

## Web CDU

Events every 0.5 s. During a 4 s SITL pause they kept coming with the position age growing. The log
held the flight's events (entry turns, plan change, position lost and back).

Flight plan table, 2027-01-02: `fms-0035.tlog` replayed at 10x, `/api/state` on leg 4 of 6: WP4-6
ahead at 806 m / 35 s, 1.7 km / 77 s, 2.9 km / 128 s; the page's table code, run in Node on that
snapshot, dimmed WP1-3, marked WP4 next and ended with END 2.9 km 2:08. Not yet seen in a browser.

Battery on the CDU, live SITL (3300 mAh), `/api/state` and the page's code in Node: on leg 4,
BATT 2794 / 2662 / 2497 mAh at WP4-6 and END 2497; BATTERY: 420 mAh of 3300, 11.5 A, 2463 mAh
at home (reserve 825), hold 8:32. In the hold: 885 mAh used, 2389 mAh at home, hold 8:14 left.
Set short by hand: END, "at home" and "short" in amber; "10.0 A (setting)" before measuring.
A replay showed no "at home": its second mission download (on GUIDED) is not answered, and the
first was made before ArduPilot had a fix, with home at 0,0.

## Flight log and replay

2026-12-31: a 45 s run logged 1,736 messages (both directions, about 6 MB an hour), read back by
`pymavlink` with no bad data. A SITL flight (takeoff, then GUIDED for 90 s with an entry turn of 46°)
replayed from its log: the same notes in the same order (mission, GUIDED, route started, phases),
179 commanded ticks against 180 in the original. A log cut mid-record replays to its end.

`--speed`, same log (`fms-0003.tlog`, 102.5 s at 1x), commands compared with the 1x replay:

| Speed | Took | Commands differing (of 179) | Notes |
|-------|------|-----------------------------|-------|
| 10x   | 10.5 s | 0 | same |
| 50x   | 2.0 s  | 1 (a position 0.1 s earlier) | same |
| 200x  | 0.5 s  | 26 | same |
| 1000x | 0.1 s  | 90 | a mission download timed out |

Hence the limit of 100x.

## GCS failsafe

2026-12-31, ArduPlane 4.7.3 SITL. The FMS on 5760, steering in GUIDED. `tools/failsafe_test.py gcs`, a ground station
(system 255) on 5762, set `FS_GCS_ENABL = 1` and `FS_LONG_ACTN = 1`, took off, selected GUIDED,
then stopped its heartbeats:

- In the air, 44-50 m: "GCS Failsafe On: switched to RTL" 5.4 s after the heartbeats stopped
  (`FS_LONG_TIMEOUT` 5 s, heartbeats at 1 Hz). The FMS commanded throughout (50 commands), then
  reported "Not GUIDED: FMS only watches". Same on the ground, 4.8 s.
- Heartbeats resumed: "GCS Failsafe Cleared" within a second; the plane stayed in RTL.

So the FMS's traffic (system 1, component 191, no heartbeats) does not hide a lost ground station.

RC link lost (`tools/failsafe_test.py rc`, `SIM_RC_FAIL = 1`) in GUIDED at ~45 m, FMS steering:

| `FS_LONG_ACTN` | ArduPlane | FMS |
|----------------|-----------|-----|
| 0 (default) | "RC Short Failsafe On" after 1 s, "RC Long Failsafe On: switched to Guided" after 5 s: stayed GUIDED | steered on, still GUIDED 30 s later |
| 1 | RTL 5.2 s after the loss | "Not GUIDED: FMS only watches" |

With the default, losing RC does not take control from the FMS. RC back: "RC Long Failsafe
Cleared", the mode unchanged.

Startup check of the failsafe settings (`params.rs`), SITL:

- Defaults: "Failsafe: long action 0 (continue), RC failsafe 1 (on), GCS failsafe 0 (off),
  ground station ID 255" and the `FS_LONG_ACTN = 0` warning, a second after connecting.
- `FS_LONG_ACTN = 1`, `MAV_GCS_SYSID = 1`: no long action warning, the ground station ID one instead.
- `SYSID_MYGCS` (the pre-4.7 name) asked of 4.7.3: `PARAM_ERROR`, error 1 (does not exist).
- Replays at 50x: an older log without parameter replies gives "failsafe settings not checked";
  a new one replays the check as it ran.
- Checked again on GUIDED: `FS_LONG_ACTN` set to 1 after the FMS connected (warning at startup)
  gave "Failsafe: long action 1 (RTL), ..." on entering GUIDED. An unchanged result is not noted
  again (replay of an old log: one warning).

Guided commands check, 2027-01-02, SITL: "Guided commands: present (GUIDED_P 5000), TECS_SINK_MAX
5 m/s, ROLL_LIMIT_DEG 65°" at startup, no warning. With `heading_gain` 4000, `sink_limit_mps` 4 and
`max_bank_deg` 50 in the settings: warnings for `GUIDED_P` and `TECS_SINK_MAX` (50° is within 65°).
A log from before the check (`fms-0018`) replays with "not checked (GUIDED_P not answered)", not
"missing". Firmware without the commands was not tried; ArduPlane's source answers them
`UNSUPPORTED` and has no `GUIDED_` parameters then.

## Teardrops in SITL

2027-01-01, commit f70ab8e (branch `reversals`). A route from home along the runway heading (120°):
WP1 1400 m out, back to WP2 300 m out (180° at WP1), WP3 1 km east (150° right at WP2), WP4 1 km
towards 285° (165° left at WP3). Measured as in `sim.rs`: the FMS's printed leg and cross-track,
paired with its course commands in the flight log for the positions.

| Corner | Wind | In turn: off path | Extent | After: worst | Within 5 m from |
|--------|------|-------------------|--------|--------------|-----------------|
| 180° at WP1 | calm | 19 m | 434 m | 15 m | -103 m |
| 150° at WP2 | calm | 19 m | 438 m | 16 m | -95 m |
| 165° at WP3 | calm | 19 m | 439 m | 15 m | -107 m |
| 180° at WP1 | 8 m/s from 300° (tail into it) | 49 m | 667 m | 5 m | -357 m |
| 150° at WP2 | same | 21 m | 542 m | 22 m | -64 m |
| 165° at WP3 | same | 67 m | 677 m | 5 m | -346 m |

Calm matches the simulator (19-23 m, 415 m). The calm run flew at 30 m (the mission's altitudes
went up in the wrong frame, the FMS's minimum altitude held it), the wind run at 80 m.

In wind two teardrops trailed by 49 and 67 m, the simulator said ~30 m. In the 165° one: 34 m
outside the out arc (right, 75°), then, with the outbound line nearly used up by that arc (about
1 R of 1.7 R left, 6 s at 30 m/s), the back arc (left) began while the plane was still banked
right. It swung 67 m outside at the fastest point of the turn, where the arc needs the full 25°.
The simulator's roll model (a first-order lag, no roll rate limit) reverses bank too quickly.

## Platforms

- SITL in Docker with the FMS on the Mac and on the simulated Pi. Checked with a takeoff.
- Real Pi Zero 2 W (Pi OS Lite 64-bit, trixie) against SITL on the Mac through an SSH tunnel.
- Not yet run with a real flight controller.

## Simulator

2027-01-01, `sim.rs` against the SITL results above. Plane model: P-only course control with
`GUIDED_P` 5000 (as ArduPlane 4.7.3), 80% of the coordinated turn rate, 22 m/s. The roll time
constant was chosen to match SITL:

| Roll time constant | Square calm, worst turn | Square, 8 m/s wind, worst turn |
|--------------------|-------------------------|--------------------------------|
| 0.5 s | 13.1 m | 16.0 m |
| 1.0 s | 15.9 m | 19.2 m |
| **1.2 s** (default) | **18.8 m** | **21.3 m** |
| 1.5 s | 22.4 m | 32.5 m |

SITL: 17-19 m calm, 23 m worst with 7 m/s. With 1.2 s, the fly-away entry turn (about 180°)
trails by 16.2 m (SITL, 198°: 16 m). The hold in wind is held better than in SITL (16.8 m, SITL
21 m). Planning arcs at 35° instead of 20° made three of the four simulator tests fail.

Corners and reversals (`reversal_corners_today`), 2027-01-01: north 1500 m, then a leg turned by
the corner angle. Measured on the next leg's own line after the turn: the furthest off, and how far
along it the plane is before it stays within 5 m.

| Corner | Wind | Worst after the turn | Within 5 m after |
|--------|------|----------------------|------------------|
| 90°  | calm | 14 m  | 392 m |
| 120° | calm | 9 m   | 482 m |
| 135° | calm | 42 m  | 544 m |
| 150° | calm | 100 m | 637 m |
| 165° | calm | 160 m | 671 m |
| 177° | calm | 207 m | 693 m |
| 180° | calm | 220 m | 685 m |
| 150° | 8 m/s tail into the corner | 153 m | 661 m |
| 177° | 8 m/s tail into the corner | 373 m | 719 m |

The gap formula of `lnav::turn_arc` gives 80 m at 150° and 199 m at 177° (22 m/s, sharp bank 25°);
the trailing on arcs adds the rest.

Teardrops from 150° (`corners_and_reversals`), 2027-01-01, same corners. Columns: during the turn,
the furthest off the planned path and from the waypoint; after it, the furthest off the next leg,
and where along it (from the waypoint, negative = before it) the plane stays within 5 m.

| Corner | Wind | In turn: off path | Extent | After: worst | Within 5 m from |
|--------|------|-------------------|--------|--------------|-----------------|
| 135° (fly-by) | calm | 39 m | 238 m | 42 m | 544 m |
| 150° | calm | 23 m | 414 m | 10 m | 13 m |
| 165° | calm | 21 m | 415 m | 11 m | -4 m |
| 180° | calm | 19 m | 415 m | 11 m | -4 m |
| 150° | 8 m/s tail | 22 m | 771 m | 3 m | -435 m |
| 177° | 8 m/s tail | 21 m | 768 m | 3 m | -436 m |

Sweep of the turn back, calm / tailwind, for 150-180°:

| Sweep | In turn: off path | Extent | Within 5 m from (calm) |
|-------|-------------------|--------|------------------------|
| 210° | 17-19 m | 671 / 1240 m | -260 m |
| 225° | 16-19 m | 500 / 925 m  | -85 m  |
| 240° (chosen) | 19-23 m | 415 / 771 m | about 0 |
| 255° | 27-43 m | 370 / 680 m  | +70 m  |

With the teardrop turned off (threshold above 180°) the test fails. Not yet flown in SITL.

Teardrop radius at a higher bank, 2027-01-01. Extent and error off the planned path in the turn,
for 150-180°, with the model's 80% turn rate (SITL) and, for comparison, with a plane turning at
the full rate:

| Teardrop radius | Calm: off path, extent | 8 m/s tail: off path, extent | Full turn rate, calm |
|-----------------|------------------------|------------------------------|----------------------|
| 20° at highest groundspeed | 19-23 m, 415 m | 21-22 m, 770 m | 12-14 m, 409 m |
| 25° at highest groundspeed | 53-61 m, 370 m | 30-31 m, 608 m | 24-27 m, 321 m |
| **20° at airspeed, at most 25° at highest groundspeed** (chosen) | 19-23 m, 415 m | 30-31 m, 608 m | - |

In calm air 25° saves ~40 m but the SITL-like plane cannot keep up: it has no bank left.

Roll rate limit, 2027-01-01. The teardrops in SITL's wind (above, "Teardrops in SITL") trailed
more than the simulator said: it reversed bank too quickly. `sitl_route_as_flown_in_sitl` flies
the same mission and wind. Sweep of roll time constant and rate limit (off the planned path, m):

| Roll time, rate limit | Square calm | Square wind | Teardrops calm | Teardrops wind |
|-----------------------|-------------|-------------|----------------|----------------|
| 1.2 s, none (before) | 18.8 | 21.3 | 18/23/23 | 39/17/53 |
| 0.6 s, 12°/s | 17.4 | 20.0 | 17/17/19 | 42/15/45 |
| 0.8 s, 12°/s | 20.6 | 20.2 | 18/21/22 | 44/17/54 |
| **1.0 s, 11°/s** (chosen) | 22.1 | 23.8 | 22/28/23 | 48/17/63 |
| SITL | 17-19 | 23 (7 m/s) | 19/19/19 | 49/21/67 |

No setting matches everything; the chosen one matches the wind teardrops and errs a few meters
pessimistic in calm air. Furthest from the waypoint in wind: 612/539/638 m (SITL 667/542/677 m).
The limits of the simulator tests were reset to the new values plus a margin.

Teardrop bank in wind, 2027-01-01, calibrated simulator, SITL reversal mission, 8 m/s from 300°.
Off the planned path in the turn and furthest from the waypoint, for the three corners:

| Teardrop turn back, at its fastest point | Off path | Extent |
|------------------------------------------|----------|--------|
| 25° (f70ab8e) | 48 / 17 / 63 m | 612 / 539 / 638 m |
| 25°, straight line of at least 8 s | 43 / 17 / 51 m | 628 / 604 / 658 m |
| 25°, at least 12 s | 36 / 17 / 44 m | 716 / 692 / 738 m |
| **22.5°** (`teardrop_bank_deg`, chosen) | 35 / 16 / 29 m | 676 / 606 / 674 m |
| 22.5°, at least 8 s | 35 / 16 / 29 m | 676 / 662 / 695 m |
| 20° | 20 / 15 / 23 m | 768 / 689 / 766 m |

The bank at the fastest point, not the short straight line, is what the plane cannot hold: a longer
line buys less accuracy per meter of size than a lower bank. Calm air is unchanged (20°).

Flown in SITL, 2027-01-01 (`fms-0018.tlog`), same mission, 8 m/s from 300°, `teardrop_bank_deg`
22.5°:

| Corner | Off path in the turn | Extent | SITL at 25° | Simulator at 22.5° |
|--------|----------------------|--------|-------------|--------------------|
| 180° at WP1 | 26 m | 722 m | 49 m, 667 m | 35 m, 676 m |
| 150° at WP2 | 20 m | 608 m | 21 m, 542 m | 16 m, 606 m |
| 165° at WP3 | 36 m | 712 m | 67 m, 677 m | 29 m, 674 m |

The bad corners trail by about half as much as at 25°, and the teardrops are 35-55 m larger. The
simulator's prediction was within 9 m; it puts the teardrops ~45 m closer to the waypoint than SITL.

Descents (`descents`), 2027-01-02: north from home to a waypoint, then on. No SITL flight log has
a path descent, so the model's altitude response (3 s lag, 5 m/s sink) is checked only against the
VNAV notes above: SITL trailed the path by ~10 m, 70 m at the turn start for 60 m.

| Case | Top of descent before the waypoint | Altitude where due | At target (±2 m) after that | Trail |
|------|-----------------------------------|--------------------|------------------------------|-------|
| 120 → 60 m, calm | 437 m (formula 440) | 69.3 m | 110 m | 9.7 m |
| 8 m/s tail | 600 m (600) | 69.7 m | 150 m | 9.7 m |
| 8 m/s head | 277 m (280) | 69.0 m | 63 m | 9.7 m |
| then 90° right | 569 m (440 + anticipation) | 68.8 m | 95 m | 9.7 m |
| 200 → 60 m in 400 m (needs 7.7 m/s) | at once | 107.5 m | 275 m | 85.5 m |
| 80 → 20 m (min alt 30 m) | 437 m | 33.0 m | 33 m | 9.7 m |

Never below the target. The too-steep case arrives 47 m high, with no warning from the FMS.

Steep descents, 2027-01-02, SITL (`fms-0021.tlog`): a plan of 150 m, then 60 m 400 m on. On the
download at startup, on the ground: "Descents not checked against the sink limit: not flying yet".
On selecting GUIDED after takeoff: "WARNING: WP1 150 m to WP2 60 m in 400 m needs 6.0 m/s of sink
at 26 m/s in this wind, more than the 5 m/s limit: it will arrive late". Replays of older flights
(level or gentle descents): no warning.

Control loop through a fake connection (`fake.rs`), 2027-01-02: the square flown through `Control`,
positions at 10 Hz and ticks at 2 Hz: hold at 141.5 s, worst 22.4 m (`sim.rs`, driving `Fms`
directly: 141.5 s, 22.1 m). It found that GUIDED selected before a 3D fix never started the route,
even once positions came: the FMS waited for the pilot to select GUIDED again. Now the route starts
with the first usable position.

## Replay against the original commands

2027-01-02. The replay compares its course and altitude commands with the original FMS's in the
log (`src/compare.rs`). Unchanged code:

| Log | Speed | Course: same / differ (max) | Altitude: same / differ | Missing / extra |
|-----|-------|-----------------------------|-------------------------|-----------------|
| fms-0003 | 1x | 179 / 0 | 179 / 0 | 0 / 0 |
| fms-0011 | 1x | 123 / 0 | 123 / 0 | 0 / 0 |
| fms-0018 (teardrops, wind) | 10x | 938 / 23 (0.9°) | 961 / 0 | 0 / 0 |
| fms-0018 | 50x | 948 / 13 (0.9°) | 961 / 0 | 0 / 0 |

At 1x exact. Faster, the differences are all in turns: a tick used the position report before or
after the original's (10 Hz), about 5°/s × 0.1 s. (`fms-0007` has no commands: not in GUIDED.)

## Predictions

Time to each waypoint, 2027-01-02, `sim.rs` (`predictions_match_the_flights`): predicted on
engaging, against when the route moved on past the waypoint in the flight (turn start; the
hold for the last one). Seconds, predicted / flown:

| Flight | WP1 | WP2 | WP3 | WP4 |
|---|---|---|---|---|
| Square, calm | 30.2 / 30.5 | 63.9 / 65.5 | 97.6 / 100.5 | 137.5 / 141.5 (-2.8%) |
| Square, 8 m/s from the west | 26.5 / 27.0 | 51.6 / 53.0 | 87.9 / 90.5 | 148.2 / 151.5 (-2.2%) |
| Reversals, calm | 48.7 / 49.0 | 146.2 / 146.0 | 243.8 / 241.5 | 344.4 / 341.0 (+1.0%) |
| Reversals, 8 m/s from 300° | 34.1 / 34.5 | 192.9 / 192.0 | 319.0 / 310.0 | 486.2 / 475.0 (+2.4%) |
| Speed changes, calm | 68.2 / 68.5 | 148.2 / 145.5 (+1.9%) | 206.3 / 207.0 | |

Within 3% everywhere; the test's limit is 4%. Each 90° corner of the square takes ~1 s more
than planned: the plane trails the arc and rolls in late. Slowing from 22 to 16 m/s takes ~13 s,
flown faster than the instant change predicted. Not yet checked in SITL.

Measuring VNAV's distances along the path (round arcs, through teardrops) instead of along the
legs left every simulator test within its limits.

Flown in SITL, 2027-01-02: the stored mission (six waypoints, about 5 km, 50 → 100 → 50 m, no
speeds), GUIDED at 42 m after takeoff. Predicted arrival at the end of the route = the tick's
time + the predicted time to go, against when the hold began:

| Flight | Log | Hold at | On engaging | From 40 s on |
|---|---|---|---|---|
| Calm | `fms-0032.tlog` | 212.0 s | 213 s (+1 s) | 212-217 s (up to +5 s) |
| 8 m/s from 300° | `fms-0033.tlog` | 249.0 s | 224 s (-25 s) | 249-252 s (up to +3 s) |

- **The true airspeed is higher than ArduPlane's.** `AIRSPEED_CRUISE` and `VFR_HUD.airspeed`
  are equivalent airspeeds: calm, the plane flew 22.03 m/s by `VFR_HUD` but 22.72 m/s over the
  ground (wind estimate 0.3 m/s), 3.1% faster, at 340 m above sea level in SITL's air. Predicted
  at 22 m/s, the route came out a few seconds long.
- **ArduPilot's wind estimate takes time.** On engaging in wind it said 3.4 m/s (SITL: 8), 6.9 m/s
  after 30 s and 7.6 m/s after 80 s. The long leg into the wind was predicted too fast: 25 s
  early (10%). Once the estimate had settled, within 3 s (1.2%).

The FMS now measures the ratio of true to equivalent airspeed in flight (`predict::AirspeedRatio`,
from `VFR_HUD`) and predicts with true airspeeds. Replayed through the filter, the two logs settle
at 1.02-1.03 (the calm flight's steady legs: 1.031); the single samples of the wind flight
scatter from 0.71 to 1.13, so samples outside 0.85-1.25 are dropped. The same calm flight again
(the console rounds to whole seconds):

| FMS | Log | Hold at | On engaging | From 40 s on |
|---|---|---|---|---|
| Cruise airspeed as is | `fms-0032.tlog` | 212.0 s | +1.0 s | -0.5 to +4.0 s |
| Measured ratio | `fms-0034.tlog` | 211.0 s | +15.0 s | -0.5 to +3.5 s |
| Ratio, with the climb rate | `fms-0035.tlog` | 211.5 s | -3.5 s | -1.0 to +1.0 s |

The second flight's ratio was 0.941 on engaging: the takeoff climbs at ~10 m/s, and ArduPlane's
airspeed is along the flight path, while groundspeed minus wind is only its horizontal part. With
`VFR_HUD.climb` in the true airspeed (`hypot`), the same samples give 1.00-1.01, and the ratio was
1.008 on engaging, 1.02-1.03 later.

Altitudes, 2027-01-02, `sim.rs` (`predicted_altitudes_match_the_flights`): predicted on engaging
against the altitude flown where the route moved on past each waypoint. Within 0.8 m for the
square (calm and 8 m/s of wind), the reversals and a descent too steep for the sink limit (150 to
60 m in 300 m, needing 6.6 m/s: 82.5 m predicted and flown). The prediction flies the simulator's
own altitude model, so this checks flying VNAV ahead, not the model.

Against SITL: `fms-0035.tlog` (flown before the altitude predictions) replayed at 10x, the
prediction on leg 2 against the altitudes SITL flew where the route moved on:

| Waypoint | Predicted | SITL |
|---|---|---|
| WP3, climb 50 → 100 m | 99.9 m | 100.5 m |
| WP6, descent 100 → 50 m | 59.0 m | 59.3 m |

On the map: T/C at 96 m after WP2 (VNAV levels within 5 m of its target), T/D at 100 m before
WP6. The page's table code, run in Node on the snapshot with a miss set by hand, showed `100→72`
in amber. Not yet seen in a browser.

The warning for missed altitudes (`Fms::altitude_misses`, on engaging in the air) replaces the
one for steep descents (`vnav::steep_descents`, on downloading). Its cases carried over: 140 m
down in 400 m is a miss (predicted 100+ m where 60 m is due), 140 m down in 1000 m and 90 m up in
1000 m are not, 100 m down in 400 m is 11 m high calm and 34 m with 8 m/s behind (a miss), and a
waypoint below the minimum altitude counts as it. New: 150 m up in 500 m is a miss (low).

### Waypoints reached against the predictions

The event log's "WPn reached" notes, SITL, the 6-waypoint route, engaged right after takeoff.
Time from the start (predicted on engaging) and leg (predicted at the waypoint before):

| | fms-0038, calm | | fms-0040, 8 m/s from 300° | |
|---|---|---|---|---|
| | from start | leg | from start | leg |
| WP1 | +0.4 s | | -0.6 s | |
| WP2 | +0.1 s | 0% | +8.8 s | +169% (+17.9 s) |
| WP3 | +0.1 s | 0% | +17.7 s | +20% |
| WP4 | -2.5 s (-2%) | -2% | +47.5 s (+39%) | +3% |
| WP5 | +0.9 s | +1% | +50.3 s | +1% |
| WP6 | +1.2 s (+1%) | +1% | +49.3 s (+25%) | +2% |

Altitudes within 2 m of the prediction in both. Calm, within 2.5 s all the way. In wind, once the
estimate settled (7.5 of 8 m/s by WP3) each leg was within 3%, but the start's prediction was
made with 3.5 m/s of wind, while the plane came out of the takeoff at 31 m/s groundspeed. The
turn at WP1 was planned for the smaller wind and the plane swung 247 m outside it. Predictions
measure from abeam, so the way back to the track (leg 2: 10.6 s predicted, 28.5 s flown) is not
in them. An earlier flight in the same wind (fms-0039) missed the turn less: +25% at WP3,
+22% at the end.

Through the fake connection (`fake.rs`, the square): each waypoint once, within 3% from the
start, legs +4-5% (the simulated plane trails its turns).

A replay cannot check these against logs flown before a new parameter request: the replay has
no answer to it, and while it waits the logged answers to later requests (`AIRSPEED_CRUISE`)
go by. fms-0035 replayed predicted 17% early, at the current airspeed of the takeoff climb.

### Battery

SITL's battery (`BATT_MONITOR` 4, 3300 mAh) draws 11.3 A in level flight at 22 m/s, 45 A at
takeoff, 18 A in a 5 m/s climb, 7.6 A in a 3 m/s descent (fms-0041). The charge left at the end
of the 6-waypoint route, predicted along the way, against the 2513 mAh that were left
(fms-0043):

| Predicted at | Cruise current | Left at the end | Off |
|---|---|---|---|
| engaging | 10 A (the setting) | 2623 mAh | +110 mAh |
| 15 s | measuring | 2461 mAh | -52 mAh |
| 60 s | 11.4 A | 2490 mAh | -23 mAh |
| 120 s on | 11.4 A | 2498-2515 mAh | within 15 mAh |

Measured 11.4 A against SITL's 11.3 A. The first version took any level sample above 10 m/s:
the takeoff run (level, 45 A, over 5 s) made it predict 468 mAh left on engaging (fms-0042),
and samples just after levelling off gave 12.0 A (fms-0041). Sampling in GUIDED only, after 5 s
level, fixed both. Through the fake connection (12 A level, 4 A more per m/s of climb): 12.0 A
noted, 12.07 A after a minute (the climbs' slow tail).

The reserve, in SITL with `reserve_percent = 70` (a settings file of its own), so that the hold
runs into it (fms-0044): on engaging "2582 mAh left at home after the route and the way back,
reserve 2310 mAh (70%): hold up to 98 s" (at the 10 A setting). In the hold, at 11.4 A measured,
the time left counted down from 56 s, and the one warning came 270 s after engaging, with
969 mAh used. The reserve and the way home from the hold (~200 m) leave 961 mAh: 8 mAh off.
Through the fake connection, 1500 mAh at 12 A: hold up to 4 min on engaging, the warning at
331.5 s (337 s by hand, without the way home).

## Speed

Speed changes, 2027-01-02, SITL (`fms-0027.tlog`, calm): cruise (22 m/s) to WP1, 1500 m at
16 m/s to WP2, a 90° right turn, 1500 m at 28 m/s to WP3, as `DO_CHANGE_SPEED` items before WP2 and
WP3. The FMS noted "airspeeds: 16 m/s to WP2, then 28 m/s to WP3". All 390 speed commands were
accepted. ArduPlane's airspeed (`VFR_HUD`):

| Change | Halfway | Within 1 m/s | Then |
|---|---|---|---|
| 22 → 16 m/s | 7.0 s | 13.0 s | 15.9-16.1 m/s |
| 16 → 28 m/s | 6.6 s | 10.6 s | 27.9-28.2 m/s |

Slowing down is slower: drag alone, at about 0.4 m/s². The simulator's speed model is fitted to
this (time constant 2 s, at most +1.0 and -0.4 m/s²: 12.6 s and 11.4 s to within 1 m/s).

Off the path: 1.2 m on the slow leg; the speed-up turn and the leg after it within 18.3 m. In an
earlier flight (`fms-0026.tlog`) the turn was planned for the 16 m/s the plane had when it started:
38.5 m. The simulator showed the same (50 m, now 14.9 m): turns onto a faster leg are now planned
for its speed.

## systemd service

2027-01-02, on a stand-in for the Pi: Debian trixie arm64 in Docker with systemd as PID 1 and
sshd, on SITL's network (`FMS_ADDRESS=tcpout:sitl:5760`), reached by `deploy.sh` through an SSH
config of its own. The real Pi was not reachable.

| Case | Result |
|---|---|
| `./deploy.sh fakepi --service` | Unit installed with the Pi's user and home filled in, enabled, started; found SITL |
| `kill -9` on the ground | Restarted 2 s later, reconnected to SITL (which takes a new client) |
| `kill -9` in GUIDED on leg 4 of 6 | Restarted 2 s later: "GUIDED: FMS is steering", "Route started: left turn 135° onto direct to waypoint 1": the route's progress is lost |
| `fms.toml` unusable, restart | Exit 2, `NRestarts=0`, "failed"; started again once fixed |
| Reboot (container restarted) | Started at boot, found SITL |
| `./deploy.sh fakepi` with the service running | fms.toml and fms.env kept, service restarted with the new binary |

Without D-Bus (not in the first stand-in; Pi OS has it) `systemctl` as the user cannot reach
systemd: `deploy.sh`'s `systemctl is-active` needs it.

Then on the real Pi (Pi OS trixie, systemd 257), connected to SITL on the Mac through
`ssh -R 5760:127.0.0.1:5760 fms` (`FMS_ADDRESS=tcpout:127.0.0.1:5760`):

| Case | Result |
|---|---|
| `./deploy.sh --service` | Needs a terminal: sudo asks for the Pi's password (`!` in Claude Code has none; `deploy.sh` now says so before building). Installed, found SITL |
| Flying in GUIDED | 0.4% CPU, 3.8 MB memory |
| `pkill -9 fms` in GUIDED on leg 4 | Restarted 2 s later, first command 3.1 s after the kill; route from waypoint 1 again ("left turn 136°") |
| `sudo reboot` | Pi up at 17:02:06, FMS started 17:02:15; no tunnel yet, so "Connection refused" and a restart every 2 s (8 times) until it came back: aircraft found 17:02:34. So also when the flight controller powers up after the Pi |

Connection retry (the FMS no longer exits when a connection will not open, which made the
service restart it every 2 s with a startup in the journal each time):

| Case | Result |
|---|---|
| `tcput:127.0.0.1:5760` (typo) | "address tcput:...: Protocol unsupported", exit 2 |
| `serial:/dev/tty.nothing:57600` | One line in 7 s: "Cannot connect: No such file or directory. Trying again every 2 s" |
| SITL stopped, started 9 s later | "Cannot connect: Connection refused (os error 61) ...", then "Connected", aircraft found; one flight log, opened once connected |
| Real Pi, tunnel closed, 9 s | One "Cannot connect" line, instead of four restarts |

