//! Lateral navigation (LNAV). Pure math with no MAVLink, so it can be tested on its own.

const METERS_PER_DEGREE: f64 = 111_320.0;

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

#[cfg(test)]
mod tests {
    use super::*;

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
