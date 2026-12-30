//! A route of several legs, flown one after another, with the turn started early enough
//! to roll out on the next leg. Pure logic: no MAVLink.

use crate::lnav::{self, Guidance, Leg, Point};

/// Floor for the lookahead distance, so a slow aircraft does not steer back to track too hard.
const MIN_LOOKAHEAD_M: f64 = 30.0;

pub struct Route {
    waypoints: Vec<Point>,
    /// Index of the waypoint the active leg starts from; the leg ends at `active + 1`.
    active: usize,
    /// Lookahead as time: the distance grows with speed, which keeps the response similar.
    lookahead_s: f64,
    bank_deg: f64,
}

impl Route {
    /// Needs at least two waypoints, otherwise there is no leg to fly.
    pub fn new(waypoints: Vec<Point>, lookahead_s: f64, bank_deg: f64) -> Option<Self> {
        if waypoints.len() < 2 {
            return None;
        }
        Some(Route {
            waypoints,
            active: 0,
            lookahead_s,
            bank_deg,
        })
    }

    fn lookahead_m(&self, groundspeed_mps: f64) -> f64 {
        (groundspeed_mps * self.lookahead_s).max(MIN_LOOKAHEAD_M)
    }

    /// Leg number, counted from 1 for display. Past the end it equals the number of legs + 1.
    pub fn leg_number(&self) -> usize {
        self.active + 1
    }

    pub fn leg_count(&self) -> usize {
        self.waypoints.len() - 1
    }

    /// The leg starting at waypoint `i`, or `None` past the end of the route.
    fn leg(&self, i: usize) -> Option<Leg> {
        // `get` returns None instead of panicking when the range runs past the end.
        match self.waypoints.get(i..i + 2)? {
            &[from, to] => Some(Leg { from, to }),
            _ => None,
        }
    }

    /// Guidance on the active leg without moving to the next one: for watching outside GUIDED.
    pub fn preview(&self, aircraft: Point, groundspeed_mps: f64) -> Option<Guidance> {
        let lookahead_m = self.lookahead_m(groundspeed_mps);
        Some(self.leg(self.active)?.guide(aircraft, lookahead_m))
    }

    /// Guidance for this cycle. Moves to the next leg once the aircraft is within turn
    /// anticipation distance of the active leg's end. Returns `None` when the route is finished.
    pub fn update(&mut self, aircraft: Point, groundspeed_mps: f64) -> Option<Guidance> {
        let lookahead_m = self.lookahead_m(groundspeed_mps);
        let leg = self.leg(self.active)?;
        let g = leg.guide(aircraft, lookahead_m);

        // On the last leg there is no next track, so it ends when the waypoint is passed.
        let switch_at_m = match self.leg(self.active + 1) {
            Some(next) => lnav::turn_anticipation_m(
                groundspeed_mps,
                self.bank_deg,
                lnav::course_change_deg(leg.track_deg(), next.track_deg()),
            ),
            None => 0.0,
        };
        if g.remaining_m > switch_at_m {
            return Some(g);
        }

        // At most one leg change per cycle, so a short leg is never skipped unseen.
        self.active += 1;
        Some(self.leg(self.active)?.guide(aircraft, lookahead_m))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // North 0.01° (1113 m), then east.
    fn north_then_east() -> Route {
        let wps = vec![
            Point {
                lat: 49.0,
                lon: 16.0,
            },
            Point {
                lat: 49.01,
                lon: 16.0,
            },
            Point {
                lat: 49.01,
                lon: 16.01,
            },
        ];
        Route::new(wps, 5.0, 35.0).unwrap()
    }

    /// A point on the first leg, `m` meters before its end.
    fn before_corner(m: f64) -> Point {
        Point {
            lat: 49.01 - m / 111_320.0,
            lon: 16.0,
        }
    }

    #[test]
    fn needs_two_waypoints() {
        assert!(Route::new(vec![Point { lat: 0.0, lon: 0.0 }], 5.0, 35.0).is_none());
    }

    #[test]
    fn starts_on_first_leg() {
        let mut r = north_then_east();
        let g = r.update(before_corner(500.0), 15.0).unwrap();
        assert_eq!(r.leg_number(), 1);
        assert!(g.course_deg.abs() < 0.01);
    }

    #[test]
    fn turns_early_by_anticipation_distance() {
        // 15 m/s at 35° bank: R ≈ 33 m, and a 90° turn starts one radius before the corner.
        let mut r = north_then_east();
        r.update(before_corner(40.0), 15.0);
        assert_eq!(r.leg_number(), 1);

        let g = r.update(before_corner(30.0), 15.0).unwrap();
        assert_eq!(r.leg_number(), 2);
        // South of the new eastbound leg is right of its track, so steer left of 90°: northeast.
        assert!(g.course_deg > 0.0 && g.course_deg < 90.0);
    }

    #[test]
    fn lookahead_grows_with_speed() {
        let r = north_then_east();
        assert_eq!(r.lookahead_m(0.0), MIN_LOOKAHEAD_M);
        assert_eq!(r.lookahead_m(20.0), 100.0);
    }

    #[test]
    fn finishes_after_last_waypoint() {
        let mut r = north_then_east();
        r.update(before_corner(10.0), 15.0); // onto leg 2
        let past_end = Point {
            lat: 49.01,
            lon: 16.011,
        };
        assert!(r.update(past_end, 15.0).is_none());
        assert_eq!(r.leg_number(), r.leg_count() + 1);
    }
}
