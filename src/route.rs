//! A route of several legs, flown one after another. Each corner is flown as an arc that starts
//! early enough to roll out on the next leg. Pure logic: no MAVLink.

use crate::lnav::{self, Arc, Guidance, Leg, Point, Teardrop, Velocity};
use serde::Deserialize;

/// A waypoint of the plan: where, and optionally at what altitude (meters above home).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Waypoint {
    pub point: Point,
    pub alt_m: Option<f64>,
    /// Airspeed for the leg to this waypoint, from the mission's speed changes; `None` if the
    /// mission sets none (ArduPlane flies its cruise airspeed).
    pub speed_mps: Option<f64>,
}

/// Settings for flying a route, read from the `[tuning]` table of `fms.toml`.
///
/// `#[derive(Deserialize)]` has serde write the code that fills this struct from a file, matching
/// keys to field names, like `Tuning(**data)` in Python but with types checked. `default` takes
/// any key the file leaves out from `Tuning::default()`; `deny_unknown_fields` turns a misspelled
/// key into an error instead of silently using the default.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Tuning {
    /// Lookahead as time: the distance grows with speed, which keeps the response similar.
    /// Shorter overshoots, longer is sluggish.
    pub lookahead_s: f64,
    /// Bank used to plan turn arcs. Keep it well below the autopilot's limit, so it has bank left
    /// to correct with.
    pub turn_bank_deg: f64,
    /// Bank allowed to tighten corners sharper than 120°, whose turns may not start earlier (see
    /// `lnav::turn_arc`). At least `turn_bank_deg`, below the bank limit.
    pub sharp_turn_bank_deg: f64,
    /// Bank a teardrop's turn may need at its fastest point, so a tailwind does not make it
    /// ever larger (see `turn_after`). At least `turn_bank_deg`, below the bank limit. The SITL
    /// plane, at 80% of the ideal turn rate, trailed 25° teardrops by 60 m (`docs/testing.md`).
    pub teardrop_bank_deg: f64,
    /// The autopilot's heading controller gain, centidegrees of bank per radian of course error
    /// (ArduPlane's `GUIDED_P`). Used to lead the course on an arc.
    pub heading_gain: f64,
    /// VNAV descends along a path this steep, in m/s at the current groundspeed.
    pub descent_rate_mps: f64,
    /// The fastest the autopilot will sink (ArduPlane's `TECS_SINK_MAX`). A descent between
    /// waypoints that needs more arrives late: the FMS warns when it gets the plan.
    pub sink_limit_mps: f64,
    /// VNAV never commands lower than this, in meters above home, whatever the plan says.
    pub min_alt_m: f64,
}

/// Floor for the lookahead distance, so a slow aircraft does not steer back to track too hard.
const MIN_LOOKAHEAD_M: f64 = 30.0;

/// The values flown in SITL.
impl Default for Tuning {
    fn default() -> Self {
        Tuning {
            lookahead_s: 5.0,
            // Well below a 30° bank limit. The SITL plane, commanded 30°, turned only as fast as
            // a coordinated 25° bank would.
            turn_bank_deg: 20.0,
            // Closes the gap at corners up to about 131°, leaving 5° below a 30° limit.
            sharp_turn_bank_deg: 25.0,
            teardrop_bank_deg: 22.5,
            // ArduPlane's default GUIDED_P.
            heading_gain: 5000.0,
            descent_rate_mps: 3.0,
            // ArduPlane's default TECS_SINK_MAX.
            sink_limit_mps: 5.0,
            min_alt_m: 30.0,
        }
    }
}

impl Tuning {
    pub fn lookahead_m(&self, groundspeed_mps: f64) -> f64 {
        (groundspeed_mps * self.lookahead_s).max(MIN_LOOKAHEAD_M)
    }
}

/// Corners of at least this much course change are flown as a teardrop (`lnav::teardrop`): a
/// fly-by arc would end beside the next leg, 100 m at 150° (see `docs/testing.md`).
const TEARDROP_FROM_DEG: f64 = 150.0;

/// A piece of a turn onto a leg. A fly-by or entry turn is one arc; a teardrop is an arc, its
/// outbound line and its turn back.
#[derive(Debug, Clone, Copy)]
pub enum Segment {
    Arc(Arc),
    Line(Leg),
}

pub struct Route {
    waypoints: Vec<Point>,
    /// Index of the waypoint the active leg starts from; the leg ends at `active + 1`.
    active: usize,
    /// What is left of the turn onto the active leg, the segment being flown first. Empty when
    /// flying the leg itself.
    turn: Vec<Segment>,
    /// Commanded airspeed on the leg ending at each point (by point index; the start has none).
    speeds: Vec<Option<f64>>,
    tuning: Tuning,
}

impl Route {
    /// Needs at least two waypoints, otherwise there is no leg to fly.
    pub fn new(waypoints: Vec<Point>, tuning: Tuning) -> Option<Self> {
        if waypoints.len() < 2 {
            return None;
        }
        Some(Route {
            waypoints,
            active: 0,
            turn: Vec::new(),
            speeds: Vec::new(),
            tuning,
        })
    }

    /// Starts the route with `arc`, a turn onto the first leg (see `lnav::direct_to_arc`).
    /// Takes `self` by value and gives it back changed, so it chains after `new`, like a builder.
    pub fn with_entry_turn(mut self, arc: Arc) -> Self {
        self.turn = vec![Segment::Arc(arc)];
        self
    }

    /// The commanded airspeed on the leg to each point, by point index, so a turn onto a faster
    /// leg is planned for the speed it will reach in the turn.
    pub fn with_speeds(mut self, speeds: Vec<Option<f64>>) -> Self {
        self.speeds = speeds;
        self
    }

    /// The route's points: the start of the direct leg, then the plan's waypoints.
    pub fn points(&self) -> &[Point] {
        &self.waypoints
    }

    /// Index of the active leg's start point in `points`.
    pub fn active_leg(&self) -> usize {
        self.active
    }

    /// What is left of the turn onto the active leg, the segment being flown first; empty when
    /// flying the leg itself. A slice (`&[T]`) borrows part of the `Vec` without copying it,
    /// like a read-only view of a Python list.
    pub fn turn(&self) -> &[Segment] {
        &self.turn
    }

    /// The turn from the active leg onto the next, as it would be planned now, for display.
    /// Empty while a turn is under way or on the last leg. The wind changes it a little until
    /// it starts, when it is planned for good.
    pub fn turn_ahead(&self, ground: Velocity, wind: Velocity) -> Vec<Segment> {
        if self.is_turning() {
            return Vec::new();
        }
        self.turn_after(self.active, ground, wind)
            .map_or(Vec::new(), |(segments, _)| segments)
    }

    /// Leg number, counted from 1 for display. Past the end it equals the number of legs + 1.
    pub fn leg_number(&self) -> usize {
        self.active + 1
    }

    pub fn leg_count(&self) -> usize {
        self.waypoints.len() - 1
    }

    /// For each waypoint not yet reached, (waypoint index, meters along the route from the
    /// aircraft to where its altitude should be reached). That is where the turn after it
    /// starts, since a fly-by waypoint is never overflown; for the last waypoint, the waypoint
    /// itself. Measured along the legs, so a turn in progress is not exact. Empty once finished.
    pub fn distances_ahead(
        &self,
        aircraft: Point,
        ground: Velocity,
        wind: Velocity,
    ) -> Vec<(usize, f64)> {
        let mut ahead = Vec::new();
        let Some(leg) = self.leg(self.active) else {
            return ahead;
        };
        // Distance to each waypoint itself; the lookahead does not change it, so any will do.
        let mut to_waypoint = leg.guide(aircraft, 1.0).remaining_m.max(0.0);
        for i in self.active..self.leg_count() {
            if i > self.active {
                to_waypoint += self.leg(i).map_or(0.0, |l| l.length_m());
            }
            let turn_start = self.turn_after(i, ground, wind).map_or(0.0, |(_, d)| d);
            ahead.push((i + 1, (to_waypoint - turn_start).max(0.0)));
        }
        ahead
    }

    /// The turn from leg `i` onto leg `i + 1`, and how far before their shared waypoint it
    /// starts; `None` for the last leg. Planned for the highest groundspeed of the turn.
    fn turn_after(
        &self,
        i: usize,
        ground: Velocity,
        wind: Velocity,
    ) -> Option<(Vec<Segment>, f64)> {
        let (leg, next) = (self.leg(i)?, self.leg(i + 1)?);
        // The faster of now and the next leg's speed: a turn onto a faster leg speeds up in it,
        // and one onto a slower leg starts at the speed it has.
        let next_speed = self.speeds.get(i + 2).copied().flatten().unwrap_or(0.0);
        let airspeed_mps = (ground - wind).speed_mps().max(next_speed);
        let change = lnav::course_change_deg(leg.track_deg(), next.track_deg());
        if change.abs() >= TEARDROP_FROM_DEG {
            // The turn back covers the whole manoeuvre's tracks: it starts on the outbound line,
            // whose angle the small turn out has just covered, and sweeps through the inbound.
            let dir = change.signum();
            let outbound = leg.track_deg() - dir * (lnav::TEARDROP_SWEEP_DEG - change.abs());
            let sweep = dir * lnav::TEARDROP_SWEEP_DEG;
            let speed_mps = lnav::max_groundspeed_in_turn(outbound, sweep, airspeed_mps, wind);
            // A teardrop's size grows with R, and a tailwind grows R. So the wind may only grow
            // it until the fastest point of the turn needs `teardrop_bank_deg`; without wind,
            // or against a slight one, it is the usual `turn_bank_deg` radius for the airspeed.
            let teardrop_bank_deg = self.tuning.teardrop_bank_deg.max(self.tuning.turn_bank_deg);
            let radius_m = lnav::turn_radius_m(airspeed_mps, self.tuning.turn_bank_deg)
                .max(lnav::turn_radius_m(speed_mps, teardrop_bank_deg));
            let Teardrop {
                out,
                outbound,
                back,
                anticipation_m,
            } = lnav::teardrop(leg, next, radius_m);
            let segments = vec![
                Segment::Arc(out),
                Segment::Line(outbound),
                Segment::Arc(back),
            ];
            return Some((segments, anticipation_m));
        }
        let speed_mps = lnav::max_groundspeed_in_turn(leg.track_deg(), change, airspeed_mps, wind);
        let (arc, anticipation_m) = lnav::turn_arc(
            leg,
            next,
            speed_mps,
            self.tuning.turn_bank_deg,
            self.tuning.sharp_turn_bank_deg,
        );
        Some((vec![Segment::Arc(arc)], anticipation_m))
    }

    /// The final leg, ending at the last waypoint.
    pub fn last_leg(&self) -> Leg {
        // `new` guarantees at least two waypoints, so this cannot fail.
        self.leg(self.leg_count() - 1)
            .expect("a route has at least one leg")
    }

    /// Continues after the pilot had control. A turn that was under way is dropped: the aircraft
    /// has moved off its arc, so it joins the active leg directly instead.
    pub fn resume(&mut self) {
        self.turn.clear();
    }

    /// True while flying the turn onto the active leg (any part of a teardrop).
    pub fn is_turning(&self) -> bool {
        !self.turn.is_empty()
    }

    /// The leg starting at waypoint `i`, or `None` past the end of the route.
    fn leg(&self, i: usize) -> Option<Leg> {
        // `get` returns None instead of panicking when the range runs past the end.
        match self.waypoints.get(i..i + 2)? {
            &[from, to] => Some(Leg { from, to }),
            _ => None,
        }
    }

    /// Guidance on an arc: the course leads by the error the autopilot needs to hold the bank
    /// of this turn at the current groundspeed.
    fn guide_arc(&self, arc: Arc, aircraft: Point, groundspeed_mps: f64) -> Guidance {
        let lead = lnav::circle_lead_deg(groundspeed_mps, arc.radius_m, self.tuning.heading_gain);
        arc.guide(aircraft, self.tuning.lookahead_m(groundspeed_mps), lead)
    }

    /// Guidance along one segment of a turn.
    fn guide_segment(&self, segment: Segment, aircraft: Point, groundspeed_mps: f64) -> Guidance {
        match segment {
            Segment::Arc(arc) => self.guide_arc(arc, aircraft, groundspeed_mps),
            Segment::Line(leg) => leg.guide(aircraft, self.tuning.lookahead_m(groundspeed_mps)),
        }
    }

    /// Guidance without moving on through the route: for watching outside GUIDED.
    pub fn preview(&self, aircraft: Point, ground: Velocity) -> Option<Guidance> {
        let lookahead_m = self.tuning.lookahead_m(ground.speed_mps());
        match self.turn.first() {
            Some(&segment) => Some(self.guide_segment(segment, aircraft, ground.speed_mps())),
            None => Some(self.leg(self.active)?.guide(aircraft, lookahead_m)),
        }
    }

    /// Guidance for this cycle. Starts the turn onto the next leg once the aircraft is within
    /// turn anticipation distance of the active leg's end, flies the arc, then the next leg.
    /// Returns `None` when the route is finished.
    ///
    /// `ground` is the aircraft's velocity over the ground, `wind` the air's (`Velocity::CALM` if
    /// unknown). Each arc is planned for the highest groundspeed of its turn, so a turn onto a
    /// downwind leg starts earlier and wider, and the aircraft can still hold it at full tailwind.
    pub fn update(
        &mut self,
        aircraft: Point,
        ground: Velocity,
        wind: Velocity,
    ) -> Option<Guidance> {
        let lookahead_m = self.tuning.lookahead_m(ground.speed_mps());

        // The turn's segments in order: each is flown until its end is passed. `&segment` copies
        // the segment out (it is `Copy`), so `self.turn` may be changed below.
        while let Some(&segment) = self.turn.first() {
            let g = self.guide_segment(segment, aircraft, ground.speed_mps());
            if g.remaining_m > 0.0 {
                return Some(g);
            }
            self.turn.remove(0);
        }

        let leg = self.leg(self.active)?;
        let g = leg.guide(aircraft, lookahead_m);
        match self.turn_after(self.active, ground, wind) {
            Some((segments, start_at_m)) => {
                if g.remaining_m > start_at_m {
                    return Some(g);
                }
                self.active += 1;
                let first = segments[0];
                self.turn = segments;
                Some(self.guide_segment(first, aircraft, ground.speed_mps()))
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
        Route::new(wps, TUNING).unwrap()
    }

    const TUNING: Tuning = Tuning {
        lookahead_s: 5.0,
        turn_bank_deg: 35.0,
        sharp_turn_bank_deg: 35.0,
        teardrop_bank_deg: 35.0,
        heading_gain: 5000.0,
        descent_rate_mps: 3.0,
        sink_limit_mps: 5.0,
        min_alt_m: 30.0,
    };

    /// Flying north at 15 m/s over the ground.
    const NORTH_15: Velocity = Velocity {
        north_mps: 15.0,
        east_mps: 0.0,
    };

    /// A point on the first leg, `m` meters before its end.
    fn before_corner(m: f64) -> Point {
        Point {
            lat: 49.01 - m / 111_320.0,
            lon: 16.0,
        }
    }

    #[test]
    fn needs_two_waypoints() {
        assert!(Route::new(vec![Point { lat: 0.0, lon: 0.0 }], TUNING).is_none());
    }

    #[test]
    fn starts_on_first_leg() {
        let mut r = north_then_east();
        let g = r
            .update(before_corner(500.0), NORTH_15, Velocity::CALM)
            .unwrap();
        assert_eq!(r.leg_number(), 1);
        assert!(g.course_deg.abs() < 0.01);
    }

    #[test]
    fn turns_early_by_anticipation_distance() {
        // 15 m/s at 35° bank: R ≈ 33 m, and a 90° turn starts one radius before the corner.
        let mut r = north_then_east();
        r.update(before_corner(40.0), NORTH_15, Velocity::CALM);
        assert_eq!(r.leg_number(), 1);

        let g = r
            .update(before_corner(30.0), NORTH_15, Velocity::CALM)
            .unwrap();
        assert_eq!(r.leg_number(), 2);
        assert!(r.is_turning());
        // Just inside the start of a right turn: steer right of north, but not straight east.
        assert!(g.course_deg > 0.0 && g.course_deg < 90.0);
    }

    #[test]
    fn turn_onto_downwind_leg_starts_earlier() {
        // Calm: R ≈ 33 m, so 40 m before the corner is still on leg 1 (see above).
        // 10 m/s from the west makes leg 2 (east) downwind: planned for 25 m/s, R ≈ 91 m.
        let wind = Velocity::wind_from(270.0, 10.0);
        let ground = Velocity::towards(0.0, (15.0f64.powi(2) - 100.0).sqrt()); // crabbing north, 15 m/s airspeed
        let mut r = north_then_east();
        r.update(before_corner(80.0), ground, wind);
        assert!(r.is_turning());
    }

    #[test]
    fn turn_ends_on_next_leg() {
        let mut r = north_then_east();
        r.update(before_corner(30.0), NORTH_15, Velocity::CALM);
        assert!(r.is_turning());
        // 40 m east of the corner, on the eastbound leg: past the arc's end, about 33 m.
        let after = Point {
            lat: 49.01,
            lon: 16.0 + 40.0 / (111_320.0 * 49.01_f64.to_radians().cos()),
        };
        let g = r.update(after, NORTH_15, Velocity::CALM).unwrap();
        assert!(!r.is_turning());
        assert_eq!(r.leg_number(), 2);
        assert!(g.cross_track_m.abs() < 0.01);
    }

    #[test]
    fn lookahead_grows_with_speed() {
        let r = north_then_east();
        assert_eq!(r.tuning.lookahead_m(0.0), MIN_LOOKAHEAD_M);
        assert_eq!(r.tuning.lookahead_m(20.0), 100.0);
    }

    #[test]
    fn resume_drops_the_turn_but_keeps_the_leg() {
        let mut r = north_then_east();
        r.update(before_corner(30.0), NORTH_15, Velocity::CALM);
        assert!(r.is_turning());
        r.resume();
        assert!(!r.is_turning());
        assert_eq!(r.leg_number(), 2);
    }

    #[test]
    fn distances_ahead_end_where_turns_start() {
        let r = north_then_east();
        let ahead = r.distances_ahead(before_corner(100.0), NORTH_15, Velocity::CALM);
        assert_eq!(ahead.len(), 2);
        // Waypoint 1 is a 90° fly-by corner: its turn starts one radius (32.8 m) before it.
        assert_eq!(ahead[0].0, 1);
        assert!((ahead[0].1 - (100.0 - 32.8)).abs() < 0.1);
        // The last waypoint itself: 100 m plus the eastbound leg, 0.01° of longitude at 49° N.
        assert_eq!(ahead[1].0, 2);
        assert!((ahead[1].1 - 100.0 - 730.3).abs() < 0.5);
    }

    #[test]
    fn finishes_after_last_waypoint() {
        let mut r = north_then_east();
        r.update(before_corner(10.0), NORTH_15, Velocity::CALM); // into the turn onto leg 2
        let past_end = Point {
            lat: 49.01,
            lon: 16.011,
        };
        assert!(r.update(past_end, NORTH_15, Velocity::CALM).is_none());
        assert_eq!(r.leg_number(), r.leg_count() + 1);
    }
}
