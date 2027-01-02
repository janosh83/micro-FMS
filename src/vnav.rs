//! Vertical navigation (VNAV): which altitude to command, from the waypoint altitudes ahead.
//! Pure logic: no MAVLink. Altitudes are meters above home.
//!
//! - Climb: at once, to the next waypoint's altitude, so it is reached by that waypoint.
//! - Descent: level until the top of descent, then down a straight path that arrives at the
//!   waypoint's altitude. Top of descent: `groundspeed × height to lose / descent rate` before it.
//! - Between waypoints, and after the last, hold the altitude of the last one passed.

use crate::route::Tuning;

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
}
