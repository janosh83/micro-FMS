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
