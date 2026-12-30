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
    /// Like `Leg::guide`, but along the circle. `remaining_m` is the arc length left, 0 or less when done.
    ///
    /// Commanding only the circle's tangent would leave the aircraft trailing it: ArduPlane banks
    /// in proportion to course error, so a steady bank needs a steady error. Aiming at a point one
    /// lookahead ahead on the circle adds that lead, `lookahead / (2 · radius)`.
    pub fn guide(&self, aircraft: Point, lookahead_m: f64) -> Guidance {
        let dir = self.sweep_deg.signum();
        let (e, n) = offset_m(self.center, aircraft);
        let bearing = e.atan2(n).to_degrees();
        // Angle covered so far. Wrapped to -90..270 so a 180° turn is not mistaken for 0°.
        let swept = ((bearing - self.start_bearing_deg) * dir + 90.0).rem_euclid(360.0) - 90.0;

        // Outside the circle is left of the path in a right turn, right of it in a left turn.
        let cross_track_m = (self.radius_m - e.hypot(n)) * dir;
        let tangent = bearing + 90.0 * dir;
        let lead = (lookahead_m / (2.0 * self.radius_m))
            .min(MAX_ARC_LEAD)
            .to_degrees()
            * dir;
        let course = tangent + lead - (cross_track_m / lookahead_m).atan().to_degrees();

        Guidance {
            cross_track_m,
            remaining_m: self.radius_m * (self.sweep_deg.abs() - swept).to_radians(),
            course_deg: course.rem_euclid(360.0),
        }
    }
}

/// Upper limit for the arc lead in radians (45°), for slow aircraft in tight turns.
const MAX_ARC_LEAD: f64 = std::f64::consts::FRAC_PI_4;

/// The circle that joins leg `a` onto leg `b` at their shared waypoint, flown at `speed_mps`
/// and `bank_deg`. It starts `turn_anticipation_m` before the waypoint, tangent to `a`.
/// Also returns that distance. For course changes above 120° the anticipation is capped, so the
/// arc ends parallel to `b` but beside it, and normal leg guidance closes the gap.
pub fn turn_arc(a: Leg, b: Leg, speed_mps: f64, bank_deg: f64) -> (Arc, f64) {
    let (t1, t2) = (a.track_deg(), b.track_deg());
    let change = course_change_deg(t1, t2);
    let dir = change.signum();
    let radius_m = turn_radius_m(speed_mps, bank_deg);
    let anticipation_m = turn_anticipation_m(speed_mps, bank_deg, change);

    let start = destination(a.to, t1 + 180.0, anticipation_m);
    let center = destination(start, t1 + 90.0 * dir, radius_m);
    let arc = Arc {
        center,
        radius_m,
        start_bearing_deg: bearing_deg(center, start),
        sweep_deg: change,
    };
    (arc, anticipation_m)
}

impl Leg {
    /// Direction from `from` to `to` in degrees, 0-360.
    pub fn track_deg(&self) -> f64 {
        let (e, n) = offset_m(self.from, self.to);
        e.atan2(n).to_degrees().rem_euclid(360.0)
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
        let (arc, d) = turn_arc(NORTHBOUND, EASTBOUND, 15.0, 35.0);
        let (e, n) = offset_m(NORTHBOUND.to, arc.center);
        assert!((d - arc.radius_m).abs() < 1e-6);
        assert!((e - arc.radius_m).abs() < 0.01 && (n + arc.radius_m).abs() < 0.01);
        assert!((arc.start_bearing_deg + 90.0).abs() < 0.01); // start is west of the centre
        assert_eq!(arc.sweep_deg.signum(), 1.0);
    }

    #[test]
    fn on_the_arc_steers_ahead_of_the_tangent() {
        let (arc, _) = turn_arc(NORTHBOUND, EASTBOUND, 15.0, 35.0);
        // Halfway round: north-west of the centre, tangent 45°.
        let halfway = destination(arc.center, -45.0, arc.radius_m);
        let g = arc.guide(halfway, 75.0);
        assert!(g.cross_track_m.abs() < 0.01);
        assert!(g.course_deg > 45.0 && g.course_deg < 95.0);
        let quarter_turn = arc.radius_m * std::f64::consts::FRAC_PI_4;
        assert!((g.remaining_m - quarter_turn).abs() < 0.01);
    }

    #[test]
    fn outside_the_arc_steers_in() {
        let (arc, _) = turn_arc(NORTHBOUND, EASTBOUND, 15.0, 35.0);
        let on = arc.guide(destination(arc.center, -45.0, arc.radius_m), 75.0);
        let outside = arc.guide(destination(arc.center, -45.0, arc.radius_m + 20.0), 75.0);
        assert!(outside.cross_track_m < 0.0); // left of a right turn
        assert!(outside.course_deg > on.course_deg);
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
        let (arc, d) = turn_arc(west, south, 15.0, 35.0);
        assert_eq!(arc.sweep_deg.signum(), -1.0);
        let start = destination(west.to, 90.0, d);
        let end = destination(south.from, 180.0, d);
        assert!(
            (arc.guide(start, 75.0).remaining_m - arc.radius_m * std::f64::consts::FRAC_PI_2).abs()
                < 0.1
        );
        assert!(arc.guide(end, 75.0).remaining_m.abs() < 0.1);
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
}
