//! Lateral navigation (LNAV). Pure math with no MAVLink, so it can be tested on its own.

const METERS_PER_DEGREE: f64 = 111_320.0;
pub const GRAVITY: f64 = 9.80665;

/// Largest course change used for turn anticipation. `tan(change / 2)` grows without bound as the
/// change nears 180°, so a U-turn would otherwise start the turn absurdly early.
const MAX_ANTICIPATED_CHANGE_DEG: f64 = 120.0;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Point {
    pub lat: f64,
    pub lon: f64,
}

/// A straight route leg between two points.
#[derive(Debug, Clone, Copy)]
pub struct Leg {
    pub from: Point,
    pub to: Point,
}

#[derive(Debug, Clone, Copy)]
pub struct Guidance {
    /// Cross-track error in meters, positive = aircraft is right of track.
    pub cross_track_m: f64,
    /// Meters left to the end of the leg, measured along the track.
    pub remaining_m: f64,
    /// Desired course over ground in degrees, 0-360.
    pub course_deg: f64,
}

/// Position of `b` relative to `a` in meters (east, north). Good enough for legs of a few km.
fn offset_m(a: Point, b: Point) -> (f64, f64) {
    let east = (b.lon - a.lon) * METERS_PER_DEGREE * a.lat.to_radians().cos();
    let north = (b.lat - a.lat) * METERS_PER_DEGREE;
    (east, north)
}

/// The point `dist_m` from `p` in direction `bearing_deg`. The inverse of `offset_m`.
pub fn destination(p: Point, bearing_deg: f64, dist_m: f64) -> Point {
    let b = bearing_deg.to_radians();
    Point {
        lat: p.lat + dist_m * b.cos() / METERS_PER_DEGREE,
        lon: p.lon + dist_m * b.sin() / (METERS_PER_DEGREE * p.lat.to_radians().cos()),
    }
}

/// Bearing from `a` to `b` in degrees, -180..180.
fn bearing_deg(a: Point, b: Point) -> f64 {
    let (e, n) = offset_m(a, b);
    e.atan2(n).to_degrees()
}

/// A turn flown as part of a circle, from `start_bearing_deg` (seen from the centre)
/// through `sweep_deg`: positive = clockwise (right turn), negative = left turn.
#[derive(Debug, Clone, Copy)]
pub struct Arc {
    pub center: Point,
    pub radius_m: f64,
    pub start_bearing_deg: f64,
    pub sweep_deg: f64,
}

impl Arc {
    /// Where the arc ends.
    pub fn end(&self) -> Point {
        destination(
            self.center,
            self.start_bearing_deg + self.sweep_deg,
            self.radius_m,
        )
    }

    /// Length along the circle.
    pub fn length_m(&self) -> f64 {
        self.radius_m * self.sweep_deg.abs().to_radians()
    }

    /// Like `Leg::guide`, but along the circle. `remaining_m` is the arc length left, 0 or less when done.
    ///
    /// `lead_deg` is added to the circle's tangent in the direction of the turn. The autopilot
    /// banks in proportion to course error, so holding the turn's bank needs a steady error: see
    /// `circle_lead_deg`. Without it the aircraft would trail the tangent and drift outside.
    pub fn guide(&self, aircraft: Point, lookahead_m: f64, lead_deg: f64) -> Guidance {
        let dir = self.sweep_deg.signum();
        let c = follow_circle(
            self.center,
            self.radius_m,
            dir,
            aircraft,
            lookahead_m,
            lead_deg,
        );
        // Angle covered so far. Wrapped to -90..270 so a 180° turn is not mistaken for 0°.
        let swept =
            ((c.bearing_deg - self.start_bearing_deg) * dir + 90.0).rem_euclid(360.0) - 90.0;
        Guidance {
            cross_track_m: c.cross_track_m,
            remaining_m: self.radius_m * (self.sweep_deg.abs() - swept).to_radians(),
            course_deg: c.course_deg,
        }
    }
}

/// A circle flown round and round: a hold.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Orbit {
    pub center: Point,
    pub radius_m: f64,
    pub clockwise: bool,
}

impl Orbit {
    /// Like `Arc::guide`, for a circle without end: `remaining_m` is always 0.
    pub fn guide(&self, aircraft: Point, lookahead_m: f64, lead_deg: f64) -> Guidance {
        let dir = if self.clockwise { 1.0 } else { -1.0 };
        let c = follow_circle(
            self.center,
            self.radius_m,
            dir,
            aircraft,
            lookahead_m,
            lead_deg,
        );
        Guidance {
            cross_track_m: c.cross_track_m,
            remaining_m: 0.0,
            course_deg: c.course_deg,
        }
    }
}

/// Where the aircraft is relative to a circle, and the course that follows it.
struct OnCircle {
    /// Bearing of the aircraft from the centre, -180..180.
    bearing_deg: f64,
    cross_track_m: f64,
    course_deg: f64,
}

/// Steering along a circle; `dir` is 1 for clockwise, -1 for anticlockwise.
fn follow_circle(
    center: Point,
    radius_m: f64,
    dir: f64,
    aircraft: Point,
    lookahead_m: f64,
    lead_deg: f64,
) -> OnCircle {
    let (e, n) = offset_m(center, aircraft);
    let bearing_deg = e.atan2(n).to_degrees();
    // Outside the circle is left of the path when going clockwise, right of it anticlockwise.
    let cross_track_m = (radius_m - e.hypot(n)) * dir;
    let tangent = bearing_deg + 90.0 * dir;
    let course = tangent + lead_deg * dir - (cross_track_m / lookahead_m).atan().to_degrees();
    OnCircle {
        bearing_deg,
        cross_track_m,
        course_deg: course.rem_euclid(360.0),
    }
}

/// Bank of a coordinated turn of `radius_m` at `speed_mps`: the inverse of `turn_radius_m`.
pub fn bank_for_turn_deg(speed_mps: f64, radius_m: f64) -> f64 {
    (speed_mps.powi(2) / (GRAVITY * radius_m))
        .atan()
        .to_degrees()
}

/// The lead to fly a circle of `radius_m` at `groundspeed_mps` with a heading controller of gain
/// `gain_cd_per_rad`: the course error that holds the bank this circle needs.
pub fn circle_lead_deg(groundspeed_mps: f64, radius_m: f64, gain_cd_per_rad: f64) -> f64 {
    lead_for_bank_deg(
        bank_for_turn_deg(groundspeed_mps, radius_m),
        gain_cd_per_rad,
    )
}

/// Upper limit for the arc lead, so a very tight turn does not ask for an absurd course.
const MAX_LEAD_DEG: f64 = 45.0;

/// Course error that makes a proportional heading controller hold `bank_deg`.
/// `gain_cd_per_rad` is its gain: centidegrees of bank per radian of error
/// (ArduPlane's `GUIDED_P`, 5000 by default).
pub fn lead_for_bank_deg(bank_deg: f64, gain_cd_per_rad: f64) -> f64 {
    (bank_deg * 100.0 / gain_cd_per_rad)
        .to_degrees()
        .min(MAX_LEAD_DEG)
}

/// The circle that joins leg `a` onto leg `b` at their shared waypoint, flown at `speed_mps`
/// and `bank_deg`. It starts `turn_anticipation_m` before the waypoint, tangent to `a`.
/// Also returns that distance.
///
/// Above 120° of course change the anticipation is capped, as starting earlier would be absurd
/// near a U-turn. To still end on `b`, the arc is then tightened to `anticipation / tan(Δ/2)`,
/// up to `sharp_bank_deg`. Beyond that it ends parallel to `b` but beside it, by
/// `(R·tan(Δ/2) - anticipation)·sin Δ`, and normal leg guidance closes the gap.
pub fn turn_arc(a: Leg, b: Leg, speed_mps: f64, bank_deg: f64, sharp_bank_deg: f64) -> (Arc, f64) {
    let (t1, t2) = (a.track_deg(), b.track_deg());
    let change = course_change_deg(t1, t2);
    let anticipation_m = turn_anticipation_m(speed_mps, bank_deg, change);
    // Below the cap this is the planned radius; above it, smaller, but not below the sharp limit.
    let tangent_radius_m = anticipation_m / (change.abs() / 2.0).to_radians().tan();
    let radius_m = tangent_radius_m
        .min(turn_radius_m(speed_mps, bank_deg))
        .max(turn_radius_m(speed_mps, sharp_bank_deg.max(bank_deg)));

    (
        fly_by_arc(a, change, radius_m, anticipation_m),
        anticipation_m,
    )
}

/// The arc of `radius_m` turning `change_deg` at the end of leg `a`, starting `anticipation_m`
/// before its waypoint, tangent to `a`.
fn fly_by_arc(a: Leg, change_deg: f64, radius_m: f64, anticipation_m: f64) -> Arc {
    let t1 = a.track_deg();
    let start = destination(a.to, t1 + 180.0, anticipation_m);
    let center = destination(start, t1 + 90.0 * change_deg.signum(), radius_m);
    Arc {
        center,
        radius_m,
        start_bearing_deg: bearing_deg(center, start),
        sweep_deg: change_deg,
    }
}

/// A teardrop's turn back onto the next leg. Its outbound angle is what is left of it after the
/// corner: 60° for a full reversal, 90° for 150°. Its outbound line is `R·|tan(120°)|` ≈ 1.7 R
/// long. In the simulator 210° took the plane 60% further from the waypoint (3.7 R outbound) for
/// no better tracking, and 255° trailed the larger turn away by twice as much.
pub const TEARDROP_SWEEP_DEG: f64 = 240.0;

/// A corner too sharp for a fly-by arc (see `turn_arc`), flown as a teardrop instead:
///
/// ```text
///          back (240°)           The aircraft comes up `inbound`, turns the other way onto
///        .-----------.           `outbound` as it passes the waypoint W, flies out, and
///       /             \          turns back through 240° onto the next leg's line before W.
///      |   outbound  ↓ |         It then flies over W again, along the next leg.
///       \   /        |
///        `-/         |  next leg
///   out → W          |
///          ↑ inbound ↓
/// ```
#[derive(Debug, Clone, Copy)]
pub struct Teardrop {
    /// The small turn onto the outbound line, a fly-by of the waypoint.
    pub out: Arc,
    /// From the waypoint to where `back` starts.
    pub outbound: Leg,
    /// Ends on the next leg's line, `R·|tan(120°)|` before the waypoint, on its track.
    pub back: Arc,
    /// How far before the waypoint `out` starts.
    pub anticipation_m: f64,
}

/// The teardrop for the corner from leg `a` onto leg `b` (above 180 - `TEARDROP_SWEEP_DEG` of
/// course change, so its outbound angle is positive), with arcs of `radius_m`.
pub fn teardrop(a: Leg, b: Leg, radius_m: f64) -> Teardrop {
    let (t1, t2) = (a.track_deg(), b.track_deg());
    let change = course_change_deg(t1, t2);
    let dir = change.signum();
    let waypoint = a.to;
    let outbound_track = t1 - dir * (TEARDROP_SWEEP_DEG - change.abs());
    let sweep = dir * TEARDROP_SWEEP_DEG;
    // The arc tangent to the outbound line and to the next leg. Both lines pass through the
    // waypoint; for a turn beyond 180° the tangent points lie ahead on the outbound line and
    // behind the waypoint on the next leg, both this far from it.
    let tangent_m = radius_m * (sweep.abs() / 2.0).to_radians().tan().abs();
    let back_start = destination(waypoint, outbound_track, tangent_m);
    let center = destination(back_start, outbound_track + 90.0 * dir, radius_m);
    let back = Arc {
        center,
        radius_m,
        start_bearing_deg: bearing_deg(center, back_start),
        sweep_deg: sweep,
    };
    let outbound = Leg {
        from: waypoint,
        to: back_start,
    };
    // A fly-by onto the outbound line, of at most 90° for corners from 150°.
    let out_change = course_change_deg(t1, outbound_track);
    let anticipation_m = radius_m * (out_change.abs() / 2.0).to_radians().tan();
    let out = fly_by_arc(a, out_change, radius_m, anticipation_m);
    Teardrop {
        out,
        outbound,
        back,
        anticipation_m,
    }
}

/// The longest entry turn: `Arc::guide` can tell progress apart only up to 270°.
const MAX_ENTRY_SWEEP_DEG: f64 = 270.0;
/// Shortest straight line left after the entry turn, so the first leg has a direction.
const MIN_ENTRY_LEG_M: f64 = 10.0;

/// The turn that starts a direct-to: from `aircraft` flying `track_deg`, an arc of `radius_m`
/// onto the straight line to `to`. The arc ends where that line is tangent to it, so the leg
/// from `Arc::end` to `to` starts exactly where the turn rolls out.
///
/// Of the two ways round, the one with less turning. `None` if neither works: `to` is so close
/// that it lies inside the turn circle, or it would take more than 270° of turning.
pub fn direct_to_arc(aircraft: Point, track_deg: f64, to: Point, radius_m: f64) -> Option<Arc> {
    // `[1.0, -1.0]`: right turn, left turn. `filter_map` keeps the ways that work, like a list
    // comprehension with an `if`; `min_by` picks the shortest. f64 has no total order (NaN),
    // so the comparison is spelled out with `total_cmp`.
    [1.0, -1.0]
        .into_iter()
        .filter_map(|dir| entry_arc(aircraft, track_deg, to, radius_m, dir))
        .min_by(|a, b| a.sweep_deg.abs().total_cmp(&b.sweep_deg.abs()))
        .filter(|arc| arc.sweep_deg.abs() <= MAX_ENTRY_SWEEP_DEG)
}

/// The entry arc turning one way: `dir` 1 = right, -1 = left.
fn entry_arc(aircraft: Point, track_deg: f64, to: Point, radius_m: f64, dir: f64) -> Option<Arc> {
    let center = destination(aircraft, track_deg + 90.0 * dir, radius_m);
    let (e, n) = offset_m(center, to);
    let d = e.hypot(n);
    // Length of the tangent line from the circle to `to`.
    if (d * d - radius_m * radius_m).sqrt() < MIN_ENTRY_LEG_M || d <= radius_m {
        return None;
    }
    // The tangent point is `acos(R / d)` round from the line centre → `to`, back against the
    // direction of the turn: flying clockwise, the aircraft heads north at the circle's west point.
    let tangent_bearing = bearing_deg(center, to) - (radius_m / d).acos().to_degrees() * dir;
    let start_bearing_deg = bearing_deg(center, aircraft);
    let sweep = ((tangent_bearing - start_bearing_deg) * dir).rem_euclid(360.0);
    Some(Arc {
        center,
        radius_m,
        start_bearing_deg,
        sweep_deg: sweep * dir,
    })
}

impl Leg {
    /// Direction from `from` to `to` in degrees, 0-360.
    pub fn track_deg(&self) -> f64 {
        let (e, n) = offset_m(self.from, self.to);
        e.atan2(n).to_degrees().rem_euclid(360.0)
    }

    pub fn length_m(&self) -> f64 {
        let (e, n) = offset_m(self.from, self.to);
        e.hypot(n)
    }

    /// `lookahead_m` sets how hard we turn back to the track: smaller = more aggressive.
    pub fn guide(&self, aircraft: Point, lookahead_m: f64) -> Guidance {
        let (leg_e, leg_n) = offset_m(self.from, self.to);
        let (pos_e, pos_n) = offset_m(self.from, aircraft);
        let track = leg_e.atan2(leg_n);

        let cross_track_m = pos_e * track.cos() - pos_n * track.sin();
        let along_track_m = pos_e * track.sin() + pos_n * track.cos();
        let course = track - (cross_track_m / lookahead_m).atan();

        Guidance {
            cross_track_m,
            remaining_m: leg_e.hypot(leg_n) - along_track_m,
            course_deg: course.to_degrees().rem_euclid(360.0),
        }
    }
}

/// Wraps any angle into [0, 360). `rem_euclid` alone is not enough: for a tiny negative input
/// such as -1e-15 it rounds to exactly 360.0, which ArduPlane rejects as a course.
pub fn wrap_360(deg: f64) -> f64 {
    let wrapped = deg.rem_euclid(360.0);
    if wrapped >= 360.0 { 0.0 } else { wrapped }
}

/// A horizontal velocity, north and east components in m/s. Used for the aircraft over the
/// ground, and for the wind: the velocity of the air itself.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Velocity {
    pub north_mps: f64,
    pub east_mps: f64,
}

impl Velocity {
    /// No wind.
    pub const CALM: Velocity = Velocity {
        north_mps: 0.0,
        east_mps: 0.0,
    };

    /// `speed_mps` towards `track_deg`.
    pub fn towards(track_deg: f64, speed_mps: f64) -> Self {
        let t = track_deg.to_radians();
        Velocity {
            north_mps: speed_mps * t.cos(),
            east_mps: speed_mps * t.sin(),
        }
    }

    /// A wind reported as meteorologists do: the direction it blows *from*.
    pub fn wind_from(from_deg: f64, speed_mps: f64) -> Self {
        Self::towards(from_deg + 180.0, speed_mps)
    }

    pub fn speed_mps(&self) -> f64 {
        self.north_mps.hypot(self.east_mps)
    }

    /// Direction of motion, 0-360.
    pub fn track_deg(&self) -> f64 {
        wrap_360(self.east_mps.atan2(self.north_mps).to_degrees())
    }
}

/// `a - b`, so that `ground - wind` gives the aircraft's velocity through the air. Implementing
/// this trait is what Python does with `__sub__`.
impl std::ops::Sub for Velocity {
    type Output = Velocity;
    fn sub(self, other: Velocity) -> Velocity {
        Velocity {
            north_mps: self.north_mps - other.north_mps,
            east_mps: self.east_mps - other.east_mps,
        }
    }
}

/// Groundspeed when flying `track_deg` over the ground at `airspeed_mps` in `wind`.
/// The aircraft crabs to cancel the crosswind; what is left of its airspeed, plus the
/// tailwind component, moves it along the track.
pub fn groundspeed_on_track(track_deg: f64, airspeed_mps: f64, wind: Velocity) -> f64 {
    let along = Velocity::towards(track_deg, 1.0);
    let tail = wind.north_mps * along.north_mps + wind.east_mps * along.east_mps;
    let cross = wind.north_mps * along.east_mps - wind.east_mps * along.north_mps;
    // With a crosswind stronger than the airspeed the track cannot be held at all.
    tail + (airspeed_mps.powi(2) - cross.powi(2)).max(0.0).sqrt()
}

/// The highest groundspeed during a turn from `from_deg` through `change_deg`.
/// Groundspeed is highest flying straight downwind and falls steadily on either side, so it is
/// airspeed + wind if the turn passes downwind, otherwise the faster of its two ends.
pub fn max_groundspeed_in_turn(
    from_deg: f64,
    change_deg: f64,
    airspeed_mps: f64,
    wind: Velocity,
) -> f64 {
    let ends = groundspeed_on_track(from_deg, airspeed_mps, wind).max(groundspeed_on_track(
        from_deg + change_deg,
        airspeed_mps,
        wind,
    ));
    if wind.speed_mps() == 0.0 {
        return ends;
    }
    // How far into the turn the downwind track lies, in the direction of the turn, 0-360: a
    // teardrop's turn is longer than 180°.
    let to_downwind = ((wind.track_deg() - from_deg) * change_deg.signum()).rem_euclid(360.0);
    if to_downwind <= change_deg.abs() {
        airspeed_mps + wind.speed_mps()
    } else {
        ends
    }
}

/// Radius of a coordinated turn: `v² / (g · tan(bank))`.
pub fn turn_radius_m(speed_mps: f64, bank_deg: f64) -> f64 {
    speed_mps.powi(2) / (GRAVITY * bank_deg.to_radians().tan())
}

/// Signed change from one course to another, -180..180, positive = turn right.
pub fn course_change_deg(from_deg: f64, to_deg: f64) -> f64 {
    (to_deg - from_deg + 180.0).rem_euclid(360.0) - 180.0
}

/// How far before a waypoint to start turning so the turn ends on the next leg: `R · tan(change / 2)`.
pub fn turn_anticipation_m(speed_mps: f64, bank_deg: f64, change_deg: f64) -> f64 {
    let change = change_deg.abs().min(MAX_ANTICIPATED_CHANGE_DEG);
    turn_radius_m(speed_mps, bank_deg) * (change / 2.0).to_radians().tan()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wrap_stays_below_360() {
        assert_eq!(wrap_360(-1e-15), 0.0);
        assert_eq!(wrap_360(360.0), 0.0);
        assert_eq!(wrap_360(-90.0), 270.0);
        assert_eq!(wrap_360(725.0), 5.0);
    }

    #[test]
    fn wind_from_west_blows_east() {
        let w = Velocity::wind_from(270.0, 10.0);
        assert!((w.east_mps - 10.0).abs() < 1e-9 && w.north_mps.abs() < 1e-9);
        assert!((w.track_deg() - 90.0).abs() < 1e-9);
    }

    #[test]
    fn air_velocity_is_ground_minus_wind() {
        // Flying east at 25 m/s over the ground with a 10 m/s tailwind: 15 m/s through the air.
        let air = Velocity::towards(90.0, 25.0) - Velocity::wind_from(270.0, 10.0);
        assert!((air.speed_mps() - 15.0).abs() < 1e-9);
    }

    #[test]
    fn groundspeed_with_head_tail_and_crosswind() {
        let wind = Velocity::wind_from(0.0, 6.0); // from the north
        assert!((groundspeed_on_track(0.0, 20.0, wind) - 14.0).abs() < 1e-9); // headwind
        assert!((groundspeed_on_track(180.0, 20.0, wind) - 26.0).abs() < 1e-9); // tailwind
        let cross = groundspeed_on_track(90.0, 20.0, wind);
        assert!((cross - (400.0f64 - 36.0).sqrt()).abs() < 1e-9); // crab, so a bit slower
        assert_eq!(groundspeed_on_track(0.0, 20.0, Velocity::CALM), 20.0);
    }

    #[test]
    fn turn_through_downwind_reaches_full_tailwind() {
        let wind = Velocity::wind_from(0.0, 6.0); // blows towards 180
        // Right turn from 90 to 270 passes 180: airspeed + wind.
        assert!((max_groundspeed_in_turn(90.0, 180.0, 20.0, wind) - 26.0).abs() < 1e-9);
        // Right turn from 90 to 135 stops short of 180: its faster end, 135.
        let end = groundspeed_on_track(135.0, 20.0, wind);
        assert!((max_groundspeed_in_turn(90.0, 45.0, 20.0, wind) - end).abs() < 1e-9);
        // Left turn from 270 to 135 passes 180.
        assert!((max_groundspeed_in_turn(270.0, -135.0, 20.0, wind) - 26.0).abs() < 1e-9);
        // Left turn from 90 to 0 turns away from 180.
        let start = groundspeed_on_track(90.0, 20.0, wind);
        assert!((max_groundspeed_in_turn(90.0, -90.0, 20.0, wind) - start).abs() < 1e-9);
    }

    #[test]
    fn orbit_follows_the_circle_both_ways() {
        let center = NORTHBOUND.from;
        let north_of_center = destination(center, 0.0, 100.0);
        let cw = Orbit {
            center,
            radius_m: 100.0,
            clockwise: true,
        };
        let g = cw.guide(north_of_center, 75.0, 20.0);
        assert!(g.cross_track_m.abs() < 1e-6);
        assert!((g.course_deg - 110.0).abs() < 1e-6); // tangent east (90°) + lead
        let ccw = Orbit {
            clockwise: false,
            ..cw
        };
        let g = ccw.guide(north_of_center, 75.0, 20.0);
        assert!((g.course_deg - 250.0).abs() < 1e-6); // tangent west (270°) - lead
        // Inside the clockwise circle is right of its path: steer left, out towards it.
        let inside = cw.guide(destination(center, 0.0, 60.0), 75.0, 20.0);
        assert!(inside.cross_track_m > 0.0 && inside.course_deg < 110.0);
    }

    #[test]
    fn lead_matches_arduplane_gain() {
        // 20 m/s on a 100 m arc needs 22.2° of bank; at 5000 cd/rad that is 0.444 rad = 25.4°.
        let bank = bank_for_turn_deg(20.0, 100.0);
        assert!((bank - 22.18).abs() < 0.01);
        assert!((lead_for_bank_deg(bank, 5000.0) - 25.4).abs() < 0.1);
        assert_eq!(lead_for_bank_deg(80.0, 5000.0), MAX_LEAD_DEG);
        assert!((bank_for_turn_deg(15.0, turn_radius_m(15.0, 35.0)) - 35.0).abs() < 1e-9);
    }

    #[test]
    fn turn_radius_at_15_mps_35_deg() {
        assert!((turn_radius_m(15.0, 35.0) - 32.8).abs() < 0.1);
    }

    #[test]
    fn course_change_takes_the_short_way() {
        assert!((course_change_deg(350.0, 10.0) - 20.0).abs() < 1e-9);
        assert!((course_change_deg(10.0, 350.0) + 20.0).abs() < 1e-9);
        assert!((course_change_deg(0.0, 90.0) - 90.0).abs() < 1e-9);
    }

    #[test]
    fn right_angle_turn_starts_one_radius_early() {
        let r = turn_radius_m(15.0, 35.0);
        assert!((turn_anticipation_m(15.0, 35.0, 90.0) - r).abs() < 1e-9);
        assert_eq!(turn_anticipation_m(15.0, 35.0, 0.0), 0.0);
    }

    // Northbound into the corner, then eastbound: a 90° right turn.
    const EASTBOUND: Leg = Leg {
        from: Point {
            lat: 49.01,
            lon: 16.0,
        },
        to: Point {
            lat: 49.01,
            lon: 16.01,
        },
    };

    #[test]
    fn destination_inverts_offset() {
        let p = destination(NORTHBOUND.from, 30.0, 500.0);
        let (e, n) = offset_m(NORTHBOUND.from, p);
        assert!((e - 250.0).abs() < 0.01 && (n - 433.0).abs() < 0.1);
    }

    #[test]
    fn right_turn_arc_is_tangent_to_both_legs() {
        // 15 m/s, 35°: R ≈ 32.8 m, the centre is R east and R south of the corner.
        let (arc, d) = turn_arc(NORTHBOUND, EASTBOUND, 15.0, 35.0, 35.0);
        let (e, n) = offset_m(NORTHBOUND.to, arc.center);
        assert!((d - arc.radius_m).abs() < 1e-6);
        assert!((e - arc.radius_m).abs() < 0.01 && (n + arc.radius_m).abs() < 0.01);
        assert!((arc.start_bearing_deg + 90.0).abs() < 0.01); // start is west of the centre
        assert_eq!(arc.sweep_deg.signum(), 1.0);
    }

    #[test]
    fn on_the_arc_steers_ahead_of_the_tangent() {
        let (arc, _) = turn_arc(NORTHBOUND, EASTBOUND, 15.0, 35.0, 35.0);
        // Halfway round: north-west of the centre, tangent 45°.
        let halfway = destination(arc.center, -45.0, arc.radius_m);
        let g = arc.guide(halfway, 75.0, 20.0);
        assert!(g.cross_track_m.abs() < 0.01);
        assert!((g.course_deg - 65.0).abs() < 1e-6); // tangent 45° + lead 20°
        let quarter_turn = arc.radius_m * std::f64::consts::FRAC_PI_4;
        assert!((g.remaining_m - quarter_turn).abs() < 0.01);
    }

    #[test]
    fn outside_the_arc_steers_in() {
        let (arc, _) = turn_arc(NORTHBOUND, EASTBOUND, 15.0, 35.0, 35.0);
        let on = arc.guide(destination(arc.center, -45.0, arc.radius_m), 75.0, 20.0);
        let outside = arc.guide(
            destination(arc.center, -45.0, arc.radius_m + 20.0),
            75.0,
            20.0,
        );
        assert!(outside.cross_track_m < 0.0); // left of a right turn
        assert!(outside.course_deg > on.course_deg);
    }

    /// Leg from the end of NORTHBOUND, turning `change_deg` from north.
    fn after_northbound(change_deg: f64) -> Leg {
        Leg {
            from: NORTHBOUND.to,
            to: destination(NORTHBOUND.to, change_deg, 1000.0),
        }
    }

    #[test]
    fn sharp_turn_is_tightened_to_end_on_the_next_leg() {
        // 140°: past the 120° cap. Planned at 20°, allowed up to 35°.
        let next = after_northbound(140.0);
        let (arc, d) = turn_arc(NORTHBOUND, next, 15.0, 20.0, 35.0);
        let planned = turn_radius_m(15.0, 20.0);
        // The anticipation stays at the cap...
        assert!((d - planned * 60f64.to_radians().tan()).abs() < 0.01);
        // ...and the radius shrinks to fit it: R = d / tan(70°), a 30° bank.
        assert!((arc.radius_m - d / 70f64.to_radians().tan()).abs() < 0.01);
        assert!((bank_for_turn_deg(15.0, arc.radius_m) - 30.0).abs() < 0.5);
        // So it ends on the next leg.
        let gap = next.guide(arc.end(), 1.0).cross_track_m;
        assert!(gap.abs() < 0.5, "ends {gap:.1} m beside the next leg");
    }

    #[test]
    fn sharpest_turns_are_limited_by_the_sharp_bank() {
        // 170° would need far more than 25°: the radius stops at 25° and a gap remains, smaller
        // than without tightening.
        let next = after_northbound(170.0);
        let (tight, d) = turn_arc(NORTHBOUND, next, 15.0, 20.0, 25.0);
        let (loose, _) = turn_arc(NORTHBOUND, next, 15.0, 20.0, 20.0);
        assert!((tight.radius_m - turn_radius_m(15.0, 25.0)).abs() < 0.01);
        let gap = |arc: Arc| next.guide(arc.end(), 1.0).cross_track_m.abs();
        let expected = (tight.radius_m * 85f64.to_radians().tan() - d) * 170f64.to_radians().sin();
        assert!(
            (gap(tight) - expected).abs() < 0.5,
            "{} vs {expected}",
            gap(tight)
        );
        assert!(
            gap(tight) < 0.8 * gap(loose),
            "{} vs {}",
            gap(tight),
            gap(loose)
        );
    }

    #[test]
    fn left_turn_arc_reaches_its_end() {
        // Eastbound leg reversed is westbound; turning from it onto southbound is a left turn.
        let west = Leg {
            from: EASTBOUND.to,
            to: EASTBOUND.from,
        };
        let south = Leg {
            from: NORTHBOUND.to,
            to: NORTHBOUND.from,
        };
        let (arc, d) = turn_arc(west, south, 15.0, 35.0, 35.0);
        assert_eq!(arc.sweep_deg.signum(), -1.0);
        let start = destination(west.to, 90.0, d);
        let end = destination(south.from, 180.0, d);
        assert!(
            (arc.guide(start, 75.0, 20.0).remaining_m - arc.radius_m * std::f64::consts::FRAC_PI_2)
                .abs()
                < 0.1
        );
        assert!(arc.guide(end, 75.0, 20.0).remaining_m.abs() < 0.1);
    }

    /// Checks that the line from the arc's end to `to` leaves along the arc's tangent.
    fn assert_rolls_out_towards(arc: Arc, to: Point) {
        let end = arc.end();
        let tangent = bearing_deg(arc.center, end) + 90.0 * arc.sweep_deg.signum();
        let error = course_change_deg(tangent, bearing_deg(end, to));
        assert!(
            error.abs() < 0.5,
            "rolls out {error:.2}° off the line to the waypoint"
        );
    }

    const ORIGIN: Point = Point {
        lat: 49.0,
        lon: 16.0,
    };

    #[test]
    fn direct_to_ahead_needs_almost_no_turn() {
        let to = destination(ORIGIN, 0.0, 2000.0);
        let arc = direct_to_arc(ORIGIN, 0.0, to, 100.0).unwrap();
        assert!(arc.sweep_deg.abs() < 0.1, "{}", arc.sweep_deg);
    }

    #[test]
    fn direct_to_behind_turns_round_onto_the_line() {
        // Flying north; the waypoint is 2 km behind and a little to the right.
        let to = destination(ORIGIN, 175.0, 2000.0);
        let arc = direct_to_arc(ORIGIN, 0.0, to, 100.0).unwrap();
        // Right turn, a bit more than the 175° the waypoint is round, as the turn moves us right.
        assert!(
            arc.sweep_deg > 175.0 && arc.sweep_deg < 185.0,
            "{}",
            arc.sweep_deg
        );
        assert_rolls_out_towards(arc, to);
    }

    #[test]
    fn direct_to_left_turns_left() {
        let to = destination(ORIGIN, 250.0, 1500.0);
        let arc = direct_to_arc(ORIGIN, 0.0, to, 100.0).unwrap();
        assert!(
            arc.sweep_deg < -90.0 && arc.sweep_deg > -120.0,
            "{}",
            arc.sweep_deg
        );
        assert_rolls_out_towards(arc, to);
    }

    #[test]
    fn direct_to_abeam_turns_towards_it() {
        // 250 m to the right: outside the right-hand circle (centre 100 m right, radius 100 m).
        let to = destination(ORIGIN, 90.0, 250.0);
        let arc = direct_to_arc(ORIGIN, 0.0, to, 100.0).unwrap();
        assert!((arc.sweep_deg - 131.8).abs() < 0.5, "{}", arc.sweep_deg);
        assert_rolls_out_towards(arc, to);
    }

    #[test]
    fn direct_to_inside_the_turn_circle_gives_none() {
        // 150 m to the right is inside the right-hand circle. Turning left instead would take
        // 294°: from inside one circle the other way round is always 270° or more.
        let to = destination(ORIGIN, 90.0, 150.0);
        assert!(direct_to_arc(ORIGIN, 0.0, to, 100.0).is_none());
    }

    #[test]
    fn northbound_track_is_zero() {
        assert!(NORTHBOUND.track_deg().abs() < 1e-9);
    }

    const NORTHBOUND: Leg = Leg {
        from: Point {
            lat: 49.0,
            lon: 16.0,
        },
        to: Point {
            lat: 49.01,
            lon: 16.0,
        },
    };

    #[test]
    fn on_track_flies_straight() {
        let g = NORTHBOUND.guide(
            Point {
                lat: 49.005,
                lon: 16.0,
            },
            50.0,
        );
        assert!(g.cross_track_m.abs() < 0.01);
        assert!(g.course_deg.abs() < 0.01);
        assert!((g.remaining_m - 556.6).abs() < 0.1);
    }

    #[test]
    fn right_of_track_turns_left() {
        let g = NORTHBOUND.guide(
            Point {
                lat: 49.005,
                lon: 16.001,
            },
            50.0,
        );
        assert!(g.cross_track_m > 70.0);
        assert!(g.course_deg > 270.0 && g.course_deg < 360.0);
    }

    #[test]
    fn left_of_track_turns_right() {
        let g = NORTHBOUND.guide(
            Point {
                lat: 49.005,
                lon: 15.999,
            },
            50.0,
        );
        assert!(g.course_deg > 0.0 && g.course_deg < 90.0);
    }

    /// Direction of travel at the end of `arc`: the tangent there.
    fn end_track_deg(arc: &Arc) -> f64 {
        wrap_360(bearing_deg(arc.center, arc.end()) + 90.0 * arc.sweep_deg.signum())
    }

    #[test]
    fn teardrop_ends_on_the_next_leg_before_the_waypoint() {
        let waypoint = destination(ORIGIN, 0.0, 1500.0);
        let a = Leg {
            from: ORIGIN,
            to: waypoint,
        };
        // Right and left corners, up to a full reversal.
        for change in [150.0, 165.0, 180.0, -150.0, -175.0] {
            let b = Leg {
                from: waypoint,
                to: destination(waypoint, change, 1500.0),
            };
            let t = teardrop(a, b, 100.0);
            // A full reversal may go either way (here left: `course_change_deg` gives -180).
            let change = course_change_deg(a.track_deg(), b.track_deg());
            let dir = change.signum();
            // Out: a small turn the other way, at the waypoint, onto the outbound line.
            assert_eq!(t.out.sweep_deg.signum(), -dir, "{change}°");
            let out_angle = TEARDROP_SWEEP_DEG - change.abs();
            assert!(
                (t.out.sweep_deg.abs() - out_angle).abs() < 1e-6,
                "{change}°"
            );
            let off_outbound = t.outbound.guide(t.out.end(), 1.0).cross_track_m;
            assert!(
                off_outbound.abs() < 0.5,
                "{change}°: out ends {off_outbound:.2} m off"
            );
            // Back: the whole sweep the right way, from the outbound line onto the next leg.
            assert!((t.back.sweep_deg - dir * TEARDROP_SWEEP_DEG).abs() < 1e-9);
            let start = destination(t.back.center, t.back.start_bearing_deg, t.back.radius_m);
            assert!(
                offset_m(start, t.outbound.to)
                    .0
                    .hypot(offset_m(start, t.outbound.to).1)
                    < 0.5
            );
            let on_b = b.guide(t.back.end(), 1.0);
            assert!(
                on_b.cross_track_m.abs() < 0.5,
                "{change}°: {:.2} m off",
                on_b.cross_track_m
            );
            let error = course_change_deg(end_track_deg(&t.back), b.track_deg());
            assert!(
                error.abs() < 0.5,
                "{change}°: rolls out {error:.2}° off the next leg"
            );
            // Before the waypoint, by R·|tan(sweep / 2)|, so the aircraft flies over it again.
            let before_m = on_b.remaining_m - b.length_m();
            let expected_m = 100.0 * (TEARDROP_SWEEP_DEG / 2.0).to_radians().tan().abs();
            assert!(
                (before_m - expected_m).abs() < 1.0,
                "{change}°: {before_m:.1} m before"
            );
        }
    }

    #[test]
    fn a_turn_past_180_passes_downwind() {
        // Right from north through 210° covers 0-210°: downwind at 200° is 200° into it, which a
        // -180..180 course change would have called 160° the other way.
        let towards_200 = Velocity::wind_from(20.0, 6.0);
        assert!((max_groundspeed_in_turn(0.0, 210.0, 20.0, towards_200) - 26.0).abs() < 1e-9);
        // Left through 210° covers 360-150°, which does not include 90°.
        let towards_90 = Velocity::wind_from(270.0, 6.0);
        assert!(max_groundspeed_in_turn(0.0, -210.0, 20.0, towards_90) < 26.0);
    }
}
