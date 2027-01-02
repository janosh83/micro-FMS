//! Closed-loop simulator for tests: a simple plane that flies the FMS's commands the way
//! ArduPlane does in GUIDED, so whole routes can be flown in `cargo test` in milliseconds.
//!
//! It drives `Fms` directly (no MAVLink, no threads), at the FMS's 2 Hz, while the plane moves at
//! 20 Hz and keeps the last command in between, as ArduPlane does.
//!
//! The plane, from ArduPlane 4.7.3's GUIDED code (`mode_guided.cpp`) and what SITL showed:
//! - Bank command = `GUIDED_P` × course-over-ground error (P only: `GUIDED_I` and `_D` are 0),
//!   capped by the bank limit sent with the course. The bank follows it with a first-order lag,
//!   at a limited roll rate (the airframe's: ArduPlane's `RLL2SRV_RMAX` is 0, no limit).
//! - Turn rate `g tan(bank) / airspeed`, times `turn_efficiency`: SITL turned at about 80% of it.
//! - Altitude approaches the target at most at the climb and sink limits (TECS).
//! - Constant airspeed; the wind is known exactly (as if ArduPilot's estimate were perfect).
//!
//! It is a model, not ArduPlane: check anything that matters in SITL too.

use crate::fms::{Fms, Nav, Output, Phase};
use crate::lnav::{self, GRAVITY, Point, Velocity};

/// How the simulated plane responds.
#[derive(Debug, Clone, Copy)]
pub struct Model {
    /// Cruise airspeed: flown when none is commanded (ArduPlane's `AIRSPEED_CRUISE`).
    pub airspeed_mps: f64,
    /// Time constant of the airspeed following its target (TECS), and the fastest it speeds up
    /// and slows down: slowing down is by drag alone, so slower.
    pub speed_time_s: f64,
    pub speed_up_max_mps2: f64,
    pub slow_down_max_mps2: f64,
    /// ArduPlane's `GUIDED_P`, centidegrees of bank per radian of course error.
    pub heading_gain: f64,
    /// The bank limit the FMS sends (`max_bank_deg` in `fms.toml`).
    pub max_bank_deg: f64,
    /// Time constant of the bank following its command: the lag of the roll controller and the
    /// airframe together.
    pub roll_time_s: f64,
    /// Fastest the bank can change, degrees per second: it makes reversing the bank slow.
    pub roll_rate_max_dps: f64,
    /// Fraction of the coordinated turn rate actually flown.
    pub turn_efficiency: f64,
    /// Time constant of the altitude approaching its target, before the rate limits.
    pub alt_time_s: f64,
    pub climb_max_mps: f64,
    pub sink_max_mps: f64,
}

impl Default for Model {
    /// Close to the SITL plane, a little pessimistic. Roll time and rate limit were fitted to SITL
    /// (`docs/testing.md`, "Simulator"): the reversal mission's teardrops in 8 m/s of wind trail by
    /// 48/17/63 m (SITL 49/21/67 m); the square's worst turn in wind by 24 m (SITL 23 m, 7 m/s);
    /// calm it trails by 22 m (SITL 17-19 m) and the teardrops by 22-28 m (SITL 19 m). Without
    /// the rate limit the wind teardrops came out at 39/17/53 m.
    fn default() -> Self {
        Model {
            airspeed_mps: 22.0,
            // Fitted to SITL (docs/testing.md, "Speed"): 22 -> 16 m/s within 1 m/s after 13 s,
            // 16 -> 28 m/s after 10.6 s; the model gives 12.6 s and 11.4 s.
            speed_time_s: 2.0,
            speed_up_max_mps2: 1.0,
            slow_down_max_mps2: 0.4,
            heading_gain: 5000.0,
            max_bank_deg: 30.0,
            roll_time_s: 1.0,
            roll_rate_max_dps: 11.0,
            turn_efficiency: 0.8,
            alt_time_s: 3.0,
            climb_max_mps: 5.0,
            sink_max_mps: 5.0,
        }
    }
}

/// What ArduPlane has been told to fly: the last course and altitude commands.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Targets {
    pub course_deg: f64,
    pub alt_m: f64,
    /// The bank limit sent with the course.
    pub max_bank_deg: f64,
    /// The airspeed commanded, if any; cruise otherwise.
    pub airspeed_mps: Option<f64>,
}

/// The simulated plane's state.
#[derive(Debug, Clone, Copy)]
pub struct Plane {
    pub position: Point,
    /// Where the nose points, degrees: the air-relative direction.
    pub heading_deg: f64,
    /// Positive = right wing down.
    pub bank_deg: f64,
    pub alt_m: f64,
    pub airspeed_mps: f64,
    /// The air's velocity.
    pub wind: Velocity,
}

impl Plane {
    /// Velocity over the ground: through the air along the heading, plus the wind.
    pub fn ground(&self) -> Velocity {
        let air = Velocity::towards(self.heading_deg, self.airspeed_mps);
        Velocity {
            north_mps: air.north_mps + self.wind.north_mps,
            east_mps: air.east_mps + self.wind.east_mps,
        }
    }

    /// What the FMS would be told.
    pub fn nav(&self) -> Nav {
        Nav {
            position: self.position,
            ground: self.ground(),
            wind: self.wind,
            alt_m: self.alt_m,
        }
    }

    /// Moves the plane on by `dt_s`, flying `targets` (the last ones sent, if any).
    pub fn step(&mut self, targets: Option<Targets>, model: &Model, dt_s: f64) {
        let ground = self.ground();
        let (bank_cmd, alt_target) = match targets {
            Some(t) => {
                // Course error in radians, -pi..pi, against the track over the ground.
                let error_deg = lnav::course_change_deg(ground.track_deg(), t.course_deg);
                let bank = model.heading_gain / 100.0 * error_deg.to_radians();
                let limit = t.max_bank_deg.min(model.max_bank_deg);
                (bank.clamp(-limit, limit), t.alt_m)
            }
            // Nothing commanded yet: wings level, same altitude.
            None => (0.0, self.alt_m),
        };
        // First-order lag, like `x += (target - x) * dt / tau` in a Python loop, at most at the
        // roll rate limit, and never past the command.
        let error = bank_cmd - self.bank_deg;
        let rate =
            (error / model.roll_time_s).clamp(-model.roll_rate_max_dps, model.roll_rate_max_dps);
        let change = rate * dt_s;
        self.bank_deg += if change.abs() > error.abs() {
            error
        } else {
            change
        };
        let turn_rate_rad =
            GRAVITY * self.bank_deg.to_radians().tan() / self.airspeed_mps * model.turn_efficiency;
        self.heading_deg = lnav::wrap_360(self.heading_deg + turn_rate_rad.to_degrees() * dt_s);

        let climb = ((alt_target - self.alt_m) / model.alt_time_s)
            .clamp(-model.sink_max_mps, model.climb_max_mps);
        self.alt_m += climb * dt_s;

        // Outside GUIDED, or with no speed commanded, the cruise airspeed.
        let speed_target = targets
            .and_then(|t| t.airspeed_mps)
            .unwrap_or(model.airspeed_mps);
        let accel = ((speed_target - self.airspeed_mps) / model.speed_time_s)
            .clamp(-model.slow_down_max_mps2, model.speed_up_max_mps2);
        self.airspeed_mps += accel * dt_s;

        // The ground velocity from before the heading changed: fine for steps of 50 ms.
        let distance = ground.speed_mps() * dt_s;
        self.position = lnav::destination(self.position, ground.track_deg(), distance);
    }
}

/// One FMS cycle of a simulated flight.
#[derive(Debug, Clone, Copy)]
pub struct Sample {
    pub t_s: f64,
    pub nav: Nav,
    pub bank_deg: f64,
    pub phase: &'static str,
    /// The active leg while enroute, counted from 1 as the FMS shows it (the direct leg to
    /// waypoint 1 is leg 1), and whether the turn onto it is being flown.
    pub leg: Option<(usize, bool)>,
    pub output: Option<Output>,
}

/// The plane moves in steps of this; the FMS runs every `STEPS_PER_TICK` of them (2 Hz).
const DT_S: f64 = 0.05;
const STEPS_PER_TICK: usize = 10;

/// Engages the FMS (the pilot selecting GUIDED) and flies for `duration_s`, in control all the
/// time. Returns one sample per FMS cycle.
pub fn fly(fms: &mut Fms, plane: Plane, model: &Model, duration_s: f64) -> Vec<Sample> {
    fms.engage(Some(plane.nav()));
    fly_engaged(fms, plane, model, duration_s)
}

/// Like `fly`, for an FMS already engaged.
pub fn fly_engaged(fms: &mut Fms, mut plane: Plane, model: &Model, duration_s: f64) -> Vec<Sample> {
    let ticks = (duration_s / (DT_S * STEPS_PER_TICK as f64)).round() as usize;
    let mut samples = Vec::with_capacity(ticks);
    for tick in 0..ticks {
        let nav = plane.nav();
        let output = fms.update(nav, true);
        samples.push(Sample {
            t_s: tick as f64 * DT_S * STEPS_PER_TICK as f64,
            nav,
            bank_deg: plane.bank_deg,
            phase: fms.phase().name(),
            leg: match fms.phase() {
                Phase::Enroute { route, .. } => Some((route.leg_number(), route.is_turning())),
                _ => None,
            },
            output,
        });
        let targets = output.map(|o| Targets {
            course_deg: o.lateral.course_deg,
            alt_m: o.vertical.alt_m,
            max_bank_deg: model.max_bank_deg,
            airspeed_mps: o.airspeed_mps,
        });
        for _ in 0..STEPS_PER_TICK {
            plane.step(targets, model, DT_S);
        }
    }
    samples
}

/// Largest |cross-track| over the samples, in meters; 0 if nothing was commanded.
pub fn max_cross_track_m<'a>(samples: impl IntoIterator<Item = &'a Sample>) -> f64 {
    samples
        .into_iter()
        .filter_map(|s| s.output)
        .map(|o| o.lateral.cross_track_m.abs())
        .fold(0.0, f64::max)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lnav::Leg;
    use crate::route::{Tuning, Waypoint};

    const HOME: Point = Point {
        lat: 49.0805,
        lon: 16.3547,
    };

    fn wp(bearing_deg: f64, dist_m: f64, alt_m: f64) -> Waypoint {
        Waypoint {
            point: lnav::destination(HOME, bearing_deg, dist_m),
            alt_m: Some(alt_m),
            speed_mps: None,
        }
    }

    /// A square of 800 m sides north-east of home, flown clockwise, with a climb and a descent.
    fn square() -> Vec<Waypoint> {
        vec![
            wp(0.0, 800.0, 80.0),
            wp(45.0, 800.0 * 2f64.sqrt(), 100.0),
            wp(90.0, 800.0, 100.0),
            wp(0.0, 0.0, 60.0),
        ]
    }

    /// At home at 50 m, flying north, in `wind`.
    fn plane(wind: Velocity) -> Plane {
        Plane {
            position: HOME,
            heading_deg: 0.0,
            bank_deg: 0.0,
            alt_m: 50.0,
            airspeed_mps: Model::default().airspeed_mps,
            wind,
        }
    }

    fn fly_square(wind: Velocity) -> Vec<Sample> {
        let mut fms = Fms::new(Tuning::default());
        fms.set_plan(square());
        fly(&mut fms, plane(wind), &Model::default(), 400.0)
    }

    fn hold_start(samples: &[Sample]) -> Option<f64> {
        samples.iter().find(|s| s.phase == "HOLD").map(|s| s.t_s)
    }

    /// Prints what a flight did: `cargo test sim -- --nocapture` shows it.
    fn report(name: &str, samples: &[Sample]) {
        let enroute = samples.iter().filter(|s| s.phase == "ENROUTE");
        let hold = samples.iter().filter(|s| s.phase == "HOLD");
        let max_bank = samples.iter().map(|s| s.bank_deg.abs()).fold(0.0, f64::max);
        let min_alt = samples.iter().map(|s| s.nav.alt_m).fold(f64::MAX, f64::min);
        println!(
            "{name}: hold at {:?} s, max cross-track enroute {:.1} m, in hold {:.1} m, \
             max bank {max_bank:.1}°, min alt {min_alt:.1} m, final alt {:.1} m",
            hold_start(samples),
            max_cross_track_m(enroute),
            max_cross_track_m(hold),
            samples.last().map_or(0.0, |s| s.nav.alt_m),
        );
    }

    #[test]
    fn a_straight_leg_is_held_on_track() {
        let mut fms = Fms::new(Tuning::default());
        fms.set_plan(vec![wp(0.0, 2000.0, 50.0)]);
        let samples = fly(&mut fms, plane(Velocity::CALM), &Model::default(), 60.0);
        report("straight", &samples);
        assert!(max_cross_track_m(&samples) < 1.0);
    }

    /// Checks a flight of the square: hold reached in time, path and altitudes kept. The limits
    /// leave a margin over what the model flew when they were set (see `report`).
    fn check_square(samples: &[Sample], hold_by_s: f64, max_error_m: f64) {
        let hold = hold_start(samples).expect("never reached the hold");
        assert!(hold < hold_by_s, "hold only at {hold} s");
        let enroute = samples.iter().filter(|s| s.phase == "ENROUTE");
        let error = max_cross_track_m(enroute);
        assert!(error < max_error_m, "enroute {error:.1} m off the path");
        let in_hold = max_cross_track_m(samples.iter().filter(|s| s.phase == "HOLD"));
        assert!(in_hold < max_error_m, "hold {in_hold:.1} m off the orbit");

        let max_alt = samples.iter().map(|s| s.nav.alt_m).fold(0.0, f64::max);
        assert!(
            (max_alt - 100.0).abs() < 2.0,
            "highest {max_alt:.1} m, plan 100 m"
        );
        let last = samples.last().unwrap().nav.alt_m;
        assert!(
            (last - 60.0).abs() < 1.0,
            "holding at {last:.1} m, plan 60 m"
        );
    }

    #[test]
    fn the_square_is_flown_calm() {
        let samples = fly_square(Velocity::CALM);
        report("square, calm", &samples);
        // Flown: hold at 141.5 s, 22.1 m enroute, 19.9 m in the hold.
        check_square(&samples, 150.0, 25.0);
    }

    #[test]
    fn the_square_is_flown_in_wind() {
        let samples = fly_square(Velocity::wind_from(270.0, 8.0));
        report("square, 8 m/s from the west", &samples);
        // Flown: hold at 151.5 s, 23.8 m enroute, 16.4 m in the hold.
        check_square(&samples, 160.0, 28.0);
    }

    #[test]
    fn flying_away_turns_back_onto_the_route() {
        // GUIDED selected flying south, away from waypoint 1 to the north.
        let mut fms = Fms::new(Tuning::default());
        fms.set_plan(vec![wp(0.0, 1500.0, 50.0), wp(0.0, 3000.0, 50.0)]);
        let away = Plane {
            heading_deg: 180.0,
            ..plane(Velocity::CALM)
        };
        let samples = fly(&mut fms, away, &Model::default(), 120.0);
        report("flying away", &samples);
        assert!(max_cross_track_m(&samples) < 25.0);
        // Back on the route's line (east of home = 0) and heading north by the end.
        let last = samples.last().unwrap();
        assert!(lnav::course_change_deg(last.nav.ground.track_deg(), 0.0).abs() < 5.0);
    }

    /// How a corner of `change_deg` is flown: after the turn, the furthest the plane gets from the
    /// next leg, and how far along that leg (from the waypoint) it is before it stays within 5 m.
    /// Measured on the leg's own line, whatever the FMS planned.
    struct Corner {
        worst_m: f64,
        established_m: Option<f64>,
        /// During the turn: the furthest off the FMS's planned path, and from the waypoint.
        turn_error_m: f64,
        extent_m: f64,
    }

    /// Flies north 1500 m to the corner waypoint, then 1500 m on a leg turned by `change_deg`
    /// (positive = right), in `wind`.
    fn fly_corner(change_deg: f64, wind: Velocity) -> Corner {
        let corner = wp(0.0, 1500.0, 50.0);
        let end = Waypoint {
            point: lnav::destination(corner.point, change_deg, 1500.0),
            alt_m: Some(50.0),
            speed_mps: None,
        };
        let next = Leg {
            from: corner.point,
            to: end.point,
        };
        let mut fms = Fms::new(Tuning::default());
        fms.set_plan(vec![corner, end]);
        let samples = fly(&mut fms, plane(wind), &Model::default(), 200.0);

        measure_corner(&samples, 2, next)
    }

    /// How the turn onto leg number `leg` (as the FMS counts: the direct leg is 1), which is
    /// `next`, was flown.
    fn measure_corner(samples: &[Sample], leg: usize, next: Leg) -> Corner {
        // From the end of the turn onto the leg until the next turn starts or the route ends.
        let after_turn: Vec<(f64, f64)> = samples
            .iter()
            .filter(|s| s.leg == Some((leg, false)))
            .map(|s| {
                let g = next.guide(s.nav.position, 1.0);
                (g.cross_track_m.abs(), next.length_m() - g.remaining_m)
            })
            .collect();
        let worst_m = after_turn.iter().map(|&(xt, _)| xt).fold(0.0, f64::max);
        // The last sample more than 5 m off, and where along the leg that was.
        let established_m = match after_turn.iter().rposition(|&(xt, _)| xt > 5.0) {
            None => after_turn.first().map(|&(_, along)| along),
            Some(i) => after_turn.get(i + 1).map(|&(_, along)| along),
        };
        let turning: Vec<&Sample> = samples
            .iter()
            .filter(|s| s.leg == Some((leg, true)))
            .collect();
        let turn_error_m = max_cross_track_m(turning.iter().copied());
        let extent_m = turning
            .iter()
            .map(|s| next.guide(s.nav.position, 1.0))
            .map(|g| g.cross_track_m.hypot(next.length_m() - g.remaining_m))
            .fold(0.0, f64::max);
        Corner {
            worst_m,
            established_m,
            turn_error_m,
            extent_m,
        }
    }

    /// Corners up to full reversals: from 150° they are teardrops (`lnav::teardrop`), below that
    /// fly-by arcs. Prints a table (`cargo test corners -- --nocapture`). The limits: each case
    /// as flown when they were set, plus a margin (see `docs/testing.md`).
    #[test]
    fn corners_and_reversals() {
        let tail = Velocity::wind_from(180.0, 8.0); // into the corner; a headwind after it
        // (corner, wind, label, off the planned path in the turn, furthest from the waypoint,
        // worst off the next leg after the turn)
        let cases = [
            (90.0, Velocity::CALM, "calm", 28.0, 150.0, 22.0),
            (120.0, Velocity::CALM, "calm", 28.0, 260.0, 15.0),
            // A fly-by still, ending beside the next leg: the gap left below the teardrops.
            (135.0, Velocity::CALM, "calm", 55.0, 260.0, 55.0),
            (150.0, Velocity::CALM, "calm", 32.0, 450.0, 15.0),
            (165.0, Velocity::CALM, "calm", 32.0, 450.0, 15.0),
            (177.0, Velocity::CALM, "calm", 32.0, 450.0, 15.0),
            (180.0, Velocity::CALM, "calm", 32.0, 450.0, 15.0),
            // Up to `teardrop_bank_deg` (22.5°) at the fastest point, 12% smaller than at 20°.
            (150.0, tail, "8 m/s tail", 40.0, 720.0, 8.0),
            (177.0, tail, "8 m/s tail", 40.0, 720.0, 8.0),
        ];
        println!("corner | wind       | in turn: off path, extent | after: worst, within 5 m from");
        for (change, wind, label, max_turn_m, max_extent_m, max_after_m) in cases {
            let c = fly_corner(change, wind);
            println!(
                "{change:5.0}° | {label:<10} | {:6.0} m {:9.0} m     | {:6.0} m, {}",
                c.turn_error_m,
                c.extent_m,
                c.worst_m,
                c.established_m
                    .map_or("never".to_string(), |d| format!("{d:.0} m"))
            );
            let case = format!("{change}° {label}");
            assert!(c.established_m.is_some(), "{case}: never on the leg");
            assert!(
                c.turn_error_m < max_turn_m,
                "{case}: {:.0} m off in the turn",
                c.turn_error_m
            );
            assert!(
                c.extent_m < max_extent_m,
                "{case}: {:.0} m from the waypoint",
                c.extent_m
            );
            assert!(
                c.worst_m < max_after_m,
                "{case}: {:.0} m off the leg after",
                c.worst_m
            );
        }
    }

    /// The reversal mission flown in SITL (`docs/testing.md`, "Teardrops in SITL"), flown here
    /// the same way, to compare with it: `cargo test sitl_route -- --nocapture`.
    fn fly_sitl_route(wind: Velocity, model: &Model) -> Vec<Corner> {
        let (plan, start) = sitl_route(wind, model);
        let (wp1, wp2, wp3, wp4) = (plan[0].point, plan[1].point, plan[2].point, plan[3].point);
        let mut fms = Fms::new(Tuning::default());
        fms.set_plan(plan);
        let samples = fly(&mut fms, start, model, 480.0);
        [(2, wp1, wp2), (3, wp2, wp3), (4, wp3, wp4)]
            .into_iter()
            .map(|(leg, from, to)| measure_corner(&samples, leg, Leg { from, to }))
            .collect()
    }

    /// The reversal mission's plan, and the plane where SITL's was when GUIDED was selected.
    fn sitl_route(wind: Velocity, model: &Model) -> (Vec<Waypoint>, Plane) {
        let home = Point {
            lat: 49.0804986,
            lon: 16.3547408,
        };
        let at = |p: Point| Waypoint {
            point: p,
            alt_m: Some(80.0),
            speed_mps: None,
        };
        let wp1 = lnav::destination(home, 120.0, 1400.0);
        let wp2 = lnav::destination(home, 120.0, 300.0);
        let wp3 = lnav::destination(wp2, 90.0, 1000.0);
        let wp4 = lnav::destination(wp3, 285.0, 1000.0);
        // Climbing out along the runway.
        let start = Plane {
            position: lnav::destination(home, 120.0, 250.0),
            heading_deg: 120.0,
            bank_deg: 0.0,
            alt_m: 41.0,
            airspeed_mps: model.airspeed_mps,
            wind,
        };
        (vec![at(wp1), at(wp2), at(wp3), at(wp4)], start)
    }

    fn print_corners(label: &str, corners: &[Corner]) {
        for (name, c) in ["180° at WP1", "150° at WP2", "165° at WP3"]
            .iter()
            .zip(corners)
        {
            println!(
                "{name} {label:<6} | in turn {:4.0} m, extent {:4.0} m | after {:3.0} m, within 5 m from {}",
                c.turn_error_m,
                c.extent_m,
                c.worst_m,
                c.established_m
                    .map_or("never".to_string(), |d| format!("{d:.0} m"))
            );
        }
    }

    /// The limits: as flown here when set, plus a margin. In wind the teardrops trailed SITL's
    /// 25° turns by 49/21/67 m; at 22.5° they trail here by 35/16/29 m.
    #[test]
    fn sitl_route_as_flown_in_sitl() {
        let model = Model::default();
        let calm = fly_sitl_route(Velocity::CALM, &model);
        print_corners("calm", &calm);
        let wind = fly_sitl_route(Velocity::wind_from(300.0, 8.0), &model);
        print_corners("wind", &wind);
        // (corners, off the planned path in the turn per corner, furthest from the waypoint)
        let cases = [
            ("calm", &calm, [32.0, 35.0, 32.0], 450.0),
            ("wind", &wind, [42.0, 22.0, 36.0], 720.0),
        ];
        for (label, corners, max_turn_m, max_extent_m) in cases {
            for (i, c) in corners.iter().enumerate() {
                let case = format!("{label}, corner {}", i + 1);
                assert!(c.established_m.is_some(), "{case}: never on the leg");
                assert!(
                    c.turn_error_m < max_turn_m[i],
                    "{case}: {:.0} m off",
                    c.turn_error_m
                );
                assert!(c.extent_m < max_extent_m, "{case}: {:.0} m out", c.extent_m);
            }
        }
    }

    /// How a descent to a waypoint was flown.
    #[derive(Debug)]
    struct Descent {
        /// Distance to the waypoint when the first descent command came (the top of descent).
        top_m: Option<f64>,
        /// The plane's altitude where the waypoint's altitude is due: where the turn after it
        /// starts (at the waypoint itself when the route goes straight on).
        alt_due_m: f64,
        /// How far past that point the plane got within 2 m of the waypoint's altitude; negative
        /// if before it.
        reached_after_m: Option<f64>,
        /// Largest height above the commanded descent path, while descending.
        trail_m: f64,
        lowest_m: f64,
    }

    /// Flies north from home at `from_m` to a waypoint `leg_m` ahead at `to_m`, then on to one
    /// 1500 m on, turned by `then_deg` (0 = straight on), at `to_m` too.
    fn fly_descent(from_m: f64, to_m: f64, leg_m: f64, then_deg: f64, wind: Velocity) -> Descent {
        let wp1 = wp(0.0, leg_m, to_m);
        let wp2 = Waypoint {
            point: lnav::destination(wp1.point, then_deg, 1500.0),
            alt_m: Some(to_m),
            speed_mps: None,
        };
        let leg = Leg {
            from: HOME,
            to: wp1.point,
        };
        let mut fms = Fms::new(Tuning::default());
        fms.set_plan(vec![wp1, wp2]);
        let start = Plane {
            alt_m: from_m,
            ..plane(wind)
        };
        let samples = fly(&mut fms, start, &Model::default(), leg_m / 10.0 + 120.0);
        // Distance flown along the first leg, and to go: (to go, sample).
        let to_go = |s: &Sample| leg.guide(s.nav.position, 1.0).remaining_m;
        let commands = samples
            .iter()
            .filter_map(|s| s.output.map(|o| (s, o.vertical)));
        let top_m = commands
            .clone()
            .find(|(_, v)| v.mode == crate::vnav::Mode::Descent)
            .map(|(s, _)| to_go(s));
        let trail_m = commands
            .filter(|(_, v)| v.mode == crate::vnav::Mode::Descent)
            .map(|(s, v)| s.nav.alt_m - v.alt_m)
            .fold(0.0, f64::max);
        // The turn onto leg 2 (waypoint 1 to 2) starts where the altitude is due.
        let due = samples
            .iter()
            .position(|s| s.leg.is_some_and(|(leg, _)| leg >= 2))
            .expect("never got past waypoint 1");
        let flown = |s: &Sample| leg.length_m() - to_go(s);
        let due_at_m = flown(&samples[due]);
        let target = to_m.max(Tuning::default().min_alt_m);
        let reached_after_m = samples
            .iter()
            .find(|s| s.nav.alt_m < target + 2.0)
            .map(|s| flown(s) - due_at_m);
        Descent {
            top_m,
            alt_due_m: samples[due].nav.alt_m,
            reached_after_m,
            trail_m,
            lowest_m: samples.iter().map(|s| s.nav.alt_m).fold(f64::MAX, f64::min),
        }
    }

    /// The limits: as flown when set, plus a margin. The top of descent is where the formula
    /// puts it, `groundspeed × height to lose / 3 m/s` (plus the turn's anticipation before a
    /// turn). The plane trails the path by ~10 m (the model's 3 s altitude lag at 3 m/s; SITL
    /// showed the same), so it is ~9 m high where the altitude is due and gets there 60-150 m
    /// later. A descent steeper than the sink limit (5 m/s) arrives late, without a warning.
    #[test]
    fn descents() {
        let calm = Velocity::CALM;
        // Flying north: wind from the south is a tailwind.
        let tail = Velocity::wind_from(180.0, 8.0);
        let head = Velocity::wind_from(0.0, 8.0);
        // (name, from, to, leg, turn after, wind, top of descent range, highest at the due
        // point, reached within this far after it, lowest)
        let cases = [
            (
                "120 -> 60 m, calm",
                120.0,
                60.0,
                3000.0,
                0.0,
                calm,
                (420.0, 460.0),
                72.0,
                150.0,
                59.0,
            ),
            (
                "120 -> 60 m, 8 m/s tail",
                120.0,
                60.0,
                3000.0,
                0.0,
                tail,
                (580.0, 620.0),
                72.0,
                190.0,
                59.0,
            ),
            (
                "120 -> 60 m, 8 m/s head",
                120.0,
                60.0,
                3000.0,
                0.0,
                head,
                (260.0, 300.0),
                72.0,
                100.0,
                59.0,
            ),
            (
                "120 -> 60 m, then 90° right",
                120.0,
                60.0,
                3000.0,
                90.0,
                calm,
                (540.0, 600.0),
                72.0,
                130.0,
                59.0,
            ),
            // 140 m in 18 s needs 7.7 m/s: the path starts at once, the plane falls behind.
            (
                "200 -> 60 m in 400 m, too steep",
                200.0,
                60.0,
                400.0,
                0.0,
                calm,
                (395.0, 401.0),
                115.0,
                320.0,
                59.0,
            ),
            // Clamped to min_alt_m (30 m).
            (
                "80 -> 20 m, below min alt 30 m",
                80.0,
                20.0,
                3000.0,
                0.0,
                calm,
                (420.0, 460.0),
                36.0,
                60.0,
                29.5,
            ),
        ];
        for (name, from_m, to_m, leg_m, then_deg, wind, top, max_due_m, max_after_m, min_m) in cases
        {
            let d = fly_descent(from_m, to_m, leg_m, then_deg, wind);
            println!(
                "{name:<32} | top of descent {:>5} m before | at due point {:5.1} m | within 2 m {:>6} m after | trail {:4.1} m | lowest {:5.1} m",
                d.top_m.map_or("-".into(), |m| format!("{m:.0}")),
                d.alt_due_m,
                d.reached_after_m
                    .map_or("never".into(), |m| format!("{m:.0}")),
                d.trail_m,
                d.lowest_m
            );
            let top_m = d.top_m.expect("never descended");
            assert!(
                (top.0..=top.1).contains(&top_m),
                "{name}: top of descent {top_m:.0} m before"
            );
            assert!(
                d.alt_due_m < max_due_m,
                "{name}: {:.1} m where due",
                d.alt_due_m
            );
            let after_m = d.reached_after_m.expect("never reached the altitude");
            assert!(
                after_m < max_after_m,
                "{name}: reached {after_m:.0} m after"
            );
            assert!(d.lowest_m > min_m, "{name}: down to {:.1} m", d.lowest_m);
        }
    }

    /// North 1500 m at cruise, on north 1500 m at 16 m/s, then right 90° for 1500 m at 28 m/s.
    #[test]
    fn speed_changes() {
        let at = |mut w: Waypoint, speed: Option<f64>| {
            w.speed_mps = speed;
            w
        };
        let wp2 = wp(0.0, 3000.0, 50.0);
        let wp3 = Waypoint {
            point: lnav::destination(wp2.point, 90.0, 1500.0),
            ..wp2
        };
        let mut fms = Fms::new(Tuning::default());
        fms.set_plan(vec![
            at(wp(0.0, 1500.0, 50.0), None),
            at(wp2, Some(16.0)),
            at(wp3, Some(28.0)),
        ]);
        let samples = fly(&mut fms, plane(Velocity::CALM), &Model::default(), 260.0);
        let commanded = |leg: usize| -> Vec<Option<f64>> {
            samples
                .iter()
                .filter(|s| s.leg.is_some_and(|(l, _)| l == leg))
                .filter_map(|s| s.output.map(|o| o.airspeed_mps))
                .collect()
        };
        // Leg 1 at cruise: nothing commanded; then each leg's speed, the hold at the last.
        assert!(commanded(1).iter().all(|c| c.is_none()));
        assert!(commanded(2).iter().all(|&c| c == Some(16.0)));
        assert!(commanded(3).iter().all(|&c| c == Some(28.0)));
        let hold: Vec<&Sample> = samples.iter().filter(|s| s.phase == "HOLD").collect();
        assert!(
            hold.iter()
                .all(|s| s.output.unwrap().airspeed_mps == Some(28.0))
        );

        // The plane slows down on leg 2, speeds up through the corner.
        let speed_at_end_of = |leg: usize| {
            samples
                .iter()
                .rfind(|s| s.leg == Some((leg, false)))
                .map(|s| s.nav.ground.speed_mps())
                .unwrap()
        };
        let slow = speed_at_end_of(2);
        let fast = speed_at_end_of(3);
        let turn = max_cross_track_m(samples.iter().filter(|s| s.leg == Some((3, true))));
        let leg2 = max_cross_track_m(samples.iter().filter(|s| s.leg == Some((2, false))));
        println!(
            "speeds: end of leg 2 {slow:.1} m/s, end of leg 3 {fast:.1} m/s, leg 2 within {leg2:.1} m, \
             90° turn speeding up 16 -> 28 m/s within {turn:.1} m"
        );
        assert!((slow - 16.0).abs() < 0.5, "{slow:.1} m/s");
        assert!((fast - 28.0).abs() < 0.5, "{fast:.1} m/s");
        // Flown: 14.9 m (SITL 18.3 m). Planned for the 16 m/s it had when the turn started, 50 m.
        assert!(turn < 20.0, "{turn:.1} m off in the turn");
    }

    /// A plan of speed changes: cruise (22 m/s) north, 16 m/s on, then 28 m/s east.
    fn speed_plan() -> Vec<Waypoint> {
        let at = |mut w: Waypoint, speed: Option<f64>| {
            w.speed_mps = speed;
            w
        };
        let wp2 = wp(0.0, 3000.0, 50.0);
        let wp3 = Waypoint {
            point: lnav::destination(wp2.point, 90.0, 1500.0),
            ..wp2
        };
        vec![
            at(wp(0.0, 1500.0, 50.0), None),
            at(wp2, Some(16.0)),
            at(wp3, Some(28.0)),
        ]
    }

    /// A waypoint as predicted on engaging and as flown, where the route moved on past it.
    struct Compared {
        wp: usize,
        predicted_s: f64,
        /// To the 0.5 s of a tick.
        flown_s: f64,
        predicted_alt_m: f64,
        flown_alt_m: f64,
    }

    fn predicted_and_flown(plan: Vec<Waypoint>, start: Plane) -> Vec<Compared> {
        let mut fms = Fms::new(Tuning::default());
        fms.set_plan(plan);
        fms.engage(Some(start.nav()));
        let prediction = fms.predict(start.nav()).expect("enroute after engaging");
        let samples = fly_engaged(&mut fms, start, &Model::default(), 600.0);
        prediction
            .waypoints
            .iter()
            .map(|w| {
                // Moved on past waypoint k: on leg k + 1, or in the hold after the last one.
                let flown = samples
                    .iter()
                    .find(|s| s.leg.is_none_or(|(leg, _)| leg > w.index))
                    .expect("never got past the waypoint");
                Compared {
                    wp: w.index,
                    predicted_s: w.sequence_s,
                    flown_s: flown.t_s,
                    predicted_alt_m: w.alt_m.expect("altitudes predicted"),
                    flown_alt_m: flown.nav.alt_m,
                }
            })
            .collect()
    }

    /// The predictions at engaging against the flights: `cargo test predictions -- --nocapture`.
    /// Flown: within 3% everywhere. The square's 90° corners each take ~1 s more than planned
    /// (the plane trails the arc and rolls in late), so it arrives 4 s late of 141 s (-2.8%);
    /// the reversals in wind arrive 11 s early of 475 s (+2.4%), and slowing down from 22 to
    /// 16 m/s takes time, so WP2 of the speed changes comes 2.7 s early (+1.9%).
    #[test]
    fn predictions_match_the_flights() {
        let west_8 = Velocity::wind_from(270.0, 8.0);
        let reversal_wind = Velocity::wind_from(300.0, 8.0);
        let model = Model::default();
        let cases = [
            ("square, calm", square(), plane(Velocity::CALM)),
            ("square, 8 m/s from the west", square(), plane(west_8)),
            (
                "reversals, calm",
                sitl_route(Velocity::CALM, &model).0,
                sitl_route(Velocity::CALM, &model).1,
            ),
            (
                "reversals, 8 m/s from 300°",
                sitl_route(reversal_wind, &model).0,
                sitl_route(reversal_wind, &model).1,
            ),
            ("speed changes", speed_plan(), plane(Velocity::CALM)),
        ];
        for (name, plan, start) in cases {
            let times = predicted_and_flown(plan, start);
            let text: Vec<String> = times
                .iter()
                .map(|c| (c.wp, c.predicted_s, c.flown_s))
                .map(|(wp, predicted, flown)| {
                    format!(
                        "WP{wp} {predicted:.1}/{flown:.1} s ({:+.1}%)",
                        (predicted - flown) / flown * 100.0
                    )
                })
                .collect();
            println!("{name}: predicted/flown {}", text.join(", "));
            for (wp, predicted, flown) in times.iter().map(|c| (c.wp, c.predicted_s, c.flown_s)) {
                let error = (predicted - flown) / flown;
                assert!(error.abs() < 0.04, "{name}, WP{wp}: {:+.1}%", error * 100.0);
            }
        }
    }

    /// Climbs 50 -> 150 m, then down to 60 m in 300 m: it needs 6.6 m/s at 22 m/s, more than
    /// the 5 m/s sink limit, so it arrives high.
    fn steep_plan() -> Vec<Waypoint> {
        vec![
            wp(0.0, 1500.0, 150.0),
            wp(0.0, 1800.0, 60.0),
            wp(0.0, 3500.0, 60.0),
        ]
    }

    /// The altitudes predicted on engaging against the flights, where each waypoint's altitude is
    /// due: `cargo test predicted_altitudes -- --nocapture`. Flown: within 0.8 m everywhere (the
    /// square's descent to 60 m: 68.9 predicted, 68.8 flown; the steep one 82.5 and 82.5). The
    /// prediction uses the simulator's altitude model, so this checks the flying ahead of VNAV,
    /// not the model: that needs SITL.
    #[test]
    fn predicted_altitudes_match_the_flights() {
        let model = Model::default();
        let (reversals, reversals_start) = sitl_route(Velocity::CALM, &model);
        let cases = [
            ("square, calm", square(), plane(Velocity::CALM)),
            (
                "square, 8 m/s from the west",
                square(),
                plane(Velocity::wind_from(270.0, 8.0)),
            ),
            ("reversals, calm", reversals, reversals_start),
            ("steep descent", steep_plan(), plane(Velocity::CALM)),
        ];
        for (name, plan, start) in cases {
            let compared = predicted_and_flown(plan, start);
            let text: Vec<String> = compared
                .iter()
                .map(|c| format!("WP{} {:.1}/{:.1} m", c.wp, c.predicted_alt_m, c.flown_alt_m))
                .collect();
            println!("{name}: altitude predicted/flown {}", text.join(", "));
            for c in &compared {
                let error = c.predicted_alt_m - c.flown_alt_m;
                assert!(error.abs() < 3.0, "{name}, WP{}: {error:+.1} m", c.wp);
            }
        }
    }
}
