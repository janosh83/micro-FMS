//! Vertical navigation (VNAV): which altitude to command, from the waypoint altitudes ahead.
//! Pure logic: no MAVLink. Altitudes are meters above home.
//!
//! - Climb: at once, to the next waypoint's altitude, so it is reached by that waypoint.
//! - Descent: level until the top of descent, then down a straight path that arrives at the
//!   waypoint's altitude. Top of descent: `groundspeed × height to lose / descent rate` before it.
//! - Between waypoints, and after the last, hold the altitude of the last one passed.

use crate::lnav::{self, Leg, Velocity};
use crate::route::{Tuning, Waypoint};

/// Groundspeed floor for the descent path, so a slow or stationary aircraft does not get an
/// absurdly steep path.
const MIN_GROUNDSPEED_MPS: f64 = 10.0;

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Mode {
    Climb,
    Level,
    Descent,
}

/// An altitude command. The descent path is shaped here, by moving `alt_m` down every cycle;
/// the autopilot flies to it at its own climb and sink limits.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Target {
    pub alt_m: f64,
    pub mode: Mode,
}

/// `Clone` so the predictions can fly a copy ahead without moving the real one on.
#[derive(Debug, Clone)]
pub struct Vnav {
    /// Altitude of each route waypoint, by the route's waypoint index (`None` = no constraint).
    altitudes: Vec<Option<f64>>,
    /// Altitude to hold when no climb or descent is due: the last one passed.
    level_alt_m: f64,
    /// Waypoints before this index have been passed.
    passed: usize,
}

impl Vnav {
    /// `start_alt_m` is held until the first waypoint altitude says otherwise.
    pub fn new(altitudes: Vec<Option<f64>>, start_alt_m: f64) -> Self {
        Vnav {
            altitudes,
            level_alt_m: start_alt_m,
            passed: 0,
        }
    }

    /// The altitude command for this cycle. `ahead` is what `Route::distances_ahead` gives:
    /// (waypoint index, distance to where its altitude is due) for every waypoint not yet
    /// reached, in order.
    pub fn update(
        &mut self,
        ahead: &[(usize, f64)],
        alt_m: f64,
        groundspeed_mps: f64,
        tuning: &Tuning,
    ) -> Target {
        // Waypoints passed since last time set the level altitude.
        let first_ahead = ahead.first().map_or(self.altitudes.len(), |&(i, _)| i);
        for i in self.passed..first_ahead {
            if let Some(Some(h)) = self.altitudes.get(i) {
                self.level_alt_m = *h;
            }
        }
        self.passed = self.passed.max(first_ahead);

        let next = ahead
            .iter()
            .find_map(|&(i, d)| self.altitudes.get(i).copied().flatten().map(|h| (h, d)));
        let level = self.level_alt_m;
        let target = match next {
            // Nothing ahead: keep the altitude.
            None => climb_or_level(level, alt_m),
            Some((h, _)) if h >= level => climb_or_level(h, alt_m),
            Some((h, d)) => {
                let gs = groundspeed_mps.max(MIN_GROUNDSPEED_MPS);
                let path_m = h + d * tuning.descent_rate_mps / gs;
                if path_m >= level {
                    // Before the top of descent.
                    climb_or_level(level, alt_m)
                } else {
                    Target {
                        alt_m: path_m.max(h),
                        mode: Mode::Descent,
                    }
                }
            }
        };
        Target {
            alt_m: target.alt_m.max(tuning.min_alt_m),
            ..target
        }
    }
}

/// Climbs if below `target_m` by more than a few meters, else levels there.
/// Holding an altitude above or below the aircraft is a climb or descent, so the mode says so.
fn climb_or_level(target_m: f64, alt_m: f64) -> Target {
    let mode = if target_m > alt_m + LEVEL_BAND_M {
        Mode::Climb
    } else if target_m < alt_m - LEVEL_BAND_M {
        Mode::Descent
    } else {
        Mode::Level
    };
    Target {
        alt_m: target_m,
        mode,
    }
}

/// Within this many meters of the target, the aircraft counts as level.
const LEVEL_BAND_M: f64 = 5.0;

/// A descent in the plan steeper than the aircraft can sink: it will arrive late. Waypoints are
/// indexes into the plan.
#[derive(Debug, Clone, PartialEq)]
pub struct SteepDescent {
    pub from_wp: usize,
    pub to_wp: usize,
    pub from_alt_m: f64,
    pub to_alt_m: f64,
    pub distance_m: f64,
    /// The sink rate it needs, m/s, at the groundspeed of each leg.
    pub needed_mps: f64,
}

/// The descents between the plan's waypoints that need more than `tuning.sink_limit_mps`, flying
/// at `airspeed_mps` in `wind`. Measured from waypoint to waypoint, the legs between them
/// included. Fly-by turns move both ends of a descent earlier by about the same, so they are left
/// out. Altitudes below `min_alt_m` count as `min_alt_m`, as VNAV commands them.
pub fn steep_descents(
    plan: &[Waypoint],
    airspeed_mps: f64,
    wind: Velocity,
    tuning: &Tuning,
) -> Vec<SteepDescent> {
    let mut steep = Vec::new();
    // The last waypoint with an altitude, and the distance and time flown since.
    let mut last: Option<(usize, f64)> = None;
    let (mut distance_m, mut time_s) = (0.0, 0.0);
    for (i, wp) in plan.iter().enumerate() {
        if i > 0 {
            let leg = Leg {
                from: plan[i - 1].point,
                to: wp.point,
            };
            let groundspeed = lnav::groundspeed_on_track(leg.track_deg(), airspeed_mps, wind);
            distance_m += leg.length_m();
            // A headwind stronger than the airspeed: the leg cannot be flown at all.
            time_s += leg.length_m() / groundspeed.max(0.1);
        }
        let Some(alt_m) = wp.alt_m.map(|a| a.max(tuning.min_alt_m)) else {
            continue;
        };
        if let Some((from_wp, from_alt_m)) = last
            && from_alt_m > alt_m
        {
            let needed_mps = (from_alt_m - alt_m) / time_s;
            if needed_mps > tuning.sink_limit_mps {
                steep.push(SteepDescent {
                    from_wp,
                    to_wp: i,
                    from_alt_m,
                    to_alt_m: alt_m,
                    distance_m,
                    needed_mps,
                });
            }
        }
        last = Some((i, alt_m));
        (distance_m, time_s) = (0.0, 0.0);
    }
    steep
}

#[cfg(test)]
mod tests {
    use super::*;

    const TUNING: Tuning = Tuning {
        lookahead_s: 5.0,
        turn_bank_deg: 20.0,
        sharp_turn_bank_deg: 25.0,
        teardrop_bank_deg: 25.0,
        heading_gain: 5000.0,
        descent_rate_mps: 3.0,
        sink_limit_mps: 5.0,
        climb_limit_mps: 5.0,
        min_alt_m: 30.0,
    };

    #[test]
    fn climbs_at_once_to_next_altitude() {
        // Route waypoint 0 is the start; waypoint 2 is at 100 m.
        let mut v = Vnav::new(vec![None, None, Some(100.0)], 50.0);
        let t = v.update(&[(1, 500.0), (2, 1000.0)], 50.0, 20.0, &TUNING);
        assert_eq!(t.mode, Mode::Climb);
        assert_eq!(t.alt_m, 100.0);
    }

    #[test]
    fn descent_waits_for_top_of_descent() {
        // From CLAUDE.md: 100 m to 40 m at 3 m/s and 15 m/s starts 300 m before.
        let mut v = Vnav::new(vec![None, Some(40.0)], 100.0);
        let before = v.update(&[(1, 320.0)], 100.0, 15.0, &TUNING);
        assert_eq!(before.mode, Mode::Level);
        assert_eq!(before.alt_m, 100.0);

        let after = v.update(&[(1, 250.0)], 100.0, 15.0, &TUNING);
        assert_eq!(after.mode, Mode::Descent);
        assert!((after.alt_m - 90.0).abs() < 1e-9); // 40 + 250 × 3 / 15
    }

    #[test]
    fn passed_waypoint_sets_level_altitude() {
        let mut v = Vnav::new(vec![None, Some(80.0), None], 50.0);
        // Waypoint 1 is behind us now; only waypoint 2, without altitude, is ahead.
        let t = v.update(&[(2, 400.0)], 79.0, 20.0, &TUNING);
        assert_eq!(t.mode, Mode::Level);
        assert_eq!(t.alt_m, 80.0);
        // After the route, too.
        assert_eq!(v.update(&[], 80.0, 20.0, &TUNING).alt_m, 80.0);
    }

    #[test]
    fn never_below_minimum_altitude() {
        let mut v = Vnav::new(vec![None, Some(10.0)], 60.0);
        let t = v.update(&[(1, 50.0)], 60.0, 20.0, &TUNING);
        assert_eq!(t.alt_m, TUNING.min_alt_m);
    }

    #[test]
    fn no_altitudes_holds_start_altitude() {
        let mut v = Vnav::new(vec![None, None], 60.0);
        let t = v.update(&[(1, 500.0)], 58.0, 20.0, &TUNING);
        assert_eq!((t.alt_m, t.mode), (60.0, Mode::Level));
    }

    fn north(dist_m: f64, alt_m: Option<f64>) -> Waypoint {
        let home = lnav::Point {
            lat: 49.0,
            lon: 16.0,
        };
        Waypoint {
            point: lnav::destination(home, 0.0, dist_m),
            alt_m,
            speed_mps: None,
        }
    }

    #[test]
    fn a_descent_steeper_than_the_sink_limit_is_found() {
        // 140 m in 400 m at 22 m/s: 18 s, 7.7 m/s.
        let plan = [north(0.0, Some(200.0)), north(400.0, Some(60.0))];
        let steep = steep_descents(&plan, 22.0, Velocity::CALM, &TUNING);
        assert_eq!(steep.len(), 1);
        let s = &steep[0];
        assert_eq!((s.from_wp, s.to_wp), (0, 1));
        assert!((s.distance_m - 400.0).abs() < 1.0);
        assert!((s.needed_mps - 7.7).abs() < 0.05, "{}", s.needed_mps);
    }

    #[test]
    fn a_descent_within_the_limit_is_not() {
        // 140 m in 700 m: 4.4 m/s. Climbs are never steep.
        let plan = [
            north(0.0, Some(200.0)),
            north(700.0, Some(60.0)),
            north(800.0, Some(150.0)),
        ];
        assert!(steep_descents(&plan, 22.0, Velocity::CALM, &TUNING).is_empty());
    }

    #[test]
    fn a_tailwind_makes_a_descent_steeper() {
        // 100 m in 500 m: 4.4 m/s calm, 6.0 m/s with 8 m/s behind.
        let plan = [north(0.0, Some(150.0)), north(500.0, Some(50.0))];
        assert!(steep_descents(&plan, 22.0, Velocity::CALM, &TUNING).is_empty());
        let tail = Velocity::wind_from(180.0, 8.0);
        assert_eq!(steep_descents(&plan, 22.0, tail, &TUNING).len(), 1);
    }

    #[test]
    fn waypoints_without_altitude_add_their_legs() {
        // 200 -> 60 m over two legs of 400 m: 800 m, 3.9 m/s.
        let plan = [
            north(0.0, Some(200.0)),
            north(400.0, None),
            north(800.0, Some(60.0)),
        ];
        assert!(steep_descents(&plan, 22.0, Velocity::CALM, &TUNING).is_empty());
    }

    #[test]
    fn altitudes_below_the_minimum_count_as_the_minimum() {
        // To 10 m is to 30 m: 120 m -> 30 m in 400 m is 5.0 m/s, not over the limit; to 10 m
        // would have been 5.5 m/s.
        let plan = [north(0.0, Some(120.0)), north(400.0, Some(10.0))];
        assert!(steep_descents(&plan, 22.0, Velocity::CALM, &TUNING).is_empty());
    }
}
