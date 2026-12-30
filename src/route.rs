//! A route of several legs, flown one after another. Each corner is flown as an arc that starts
//! early enough to roll out on the next leg. Pure logic: no MAVLink.

use crate::lnav::{self, Arc, Guidance, Leg, Point};

/// Floor for the lookahead distance, so a slow aircraft does not steer back to track too hard.
const MIN_LOOKAHEAD_M: f64 = 30.0;

pub struct Route {
    waypoints: Vec<Point>,
    /// Index of the waypoint the active leg starts from; the leg ends at `active + 1`.
    active: usize,
    /// The turn onto the active leg, while it is being flown.
    turn: Option<Arc>,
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
            turn: None,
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

    /// True once the last waypoint has been passed.
    pub fn is_finished(&self) -> bool {
        self.active >= self.leg_count()
    }

    /// Continues after the pilot had control. A turn that was under way is dropped: the aircraft
    /// has moved off its arc, so it joins the active leg directly instead.
    pub fn resume(&mut self) {
        self.turn = None;
    }

    /// True while flying the arc onto the active leg.
    pub fn is_turning(&self) -> bool {
        self.turn.is_some()
    }

    /// The leg starting at waypoint `i`, or `None` past the end of the route.
    fn leg(&self, i: usize) -> Option<Leg> {
        // `get` returns None instead of panicking when the range runs past the end.
        match self.waypoints.get(i..i + 2)? {
            &[from, to] => Some(Leg { from, to }),
            _ => None,
        }
    }

    /// Guidance without moving on through the route: for watching outside GUIDED.
    pub fn preview(&self, aircraft: Point, groundspeed_mps: f64) -> Option<Guidance> {
        let lookahead_m = self.lookahead_m(groundspeed_mps);
        match self.turn {
            Some(arc) => Some(arc.guide(aircraft, lookahead_m)),
            None => Some(self.leg(self.active)?.guide(aircraft, lookahead_m)),
        }
    }

    /// Guidance for this cycle. Starts the turn onto the next leg once the aircraft is within
    /// turn anticipation distance of the active leg's end, flies the arc, then the next leg.
    /// Returns `None` when the route is finished.
    pub fn update(&mut self, aircraft: Point, groundspeed_mps: f64) -> Option<Guidance> {
        let lookahead_m = self.lookahead_m(groundspeed_mps);

        // `if let` copies the Arc out (it is `Copy`), so we may still change `self.turn` below.
        if let Some(arc) = self.turn {
            let g = arc.guide(aircraft, lookahead_m);
            if g.remaining_m > 0.0 {
                return Some(g);
            }
            self.turn = None;
        }

        let leg = self.leg(self.active)?;
        let g = leg.guide(aircraft, lookahead_m);
        match self.leg(self.active + 1) {
            Some(next) => {
                let (arc, start_at_m) = lnav::turn_arc(leg, next, groundspeed_mps, self.bank_deg);
                if g.remaining_m > start_at_m {
                    return Some(g);
                }
                self.active += 1;
                self.turn = Some(arc);
                Some(arc.guide(aircraft, lookahead_m))
            }
            // The last leg has no turn after it: it ends when its waypoint is passed.
            None => {
                if g.remaining_m > 0.0 {
                    return Some(g);
                }
                self.active += 1;
                None
            }
        }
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
        assert!(r.is_turning());
        // Just inside the start of a right turn: steer right of north, but not straight east.
        assert!(g.course_deg > 0.0 && g.course_deg < 90.0);
    }

    #[test]
    fn turn_ends_on_next_leg() {
        let mut r = north_then_east();
        r.update(before_corner(30.0), 15.0);
        assert!(r.is_turning());
        // 40 m east of the corner, on the eastbound leg: past the arc's end, about 33 m.
        let after = Point {
            lat: 49.01,
            lon: 16.0 + 40.0 / (111_320.0 * 49.01_f64.to_radians().cos()),
        };
        let g = r.update(after, 15.0).unwrap();
        assert!(!r.is_turning());
        assert_eq!(r.leg_number(), 2);
        assert!(g.cross_track_m.abs() < 0.01);
    }

    #[test]
    fn lookahead_grows_with_speed() {
        let r = north_then_east();
        assert_eq!(r.lookahead_m(0.0), MIN_LOOKAHEAD_M);
        assert_eq!(r.lookahead_m(20.0), 100.0);
    }

    #[test]
    fn resume_drops_the_turn_but_keeps_the_leg() {
        let mut r = north_then_east();
        r.update(before_corner(30.0), 15.0);
        assert!(r.is_turning());
        r.resume();
        assert!(!r.is_turning());
        assert_eq!(r.leg_number(), 2);
    }

    #[test]
    fn finishes_after_last_waypoint() {
        let mut r = north_then_east();
        r.update(before_corner(10.0), 15.0); // into the turn onto leg 2
        let past_end = Point {
            lat: 49.01,
            lon: 16.011,
        };
        assert!(r.update(past_end, 15.0).is_none());
        assert_eq!(r.leg_number(), r.leg_count() + 1);
    }
}
