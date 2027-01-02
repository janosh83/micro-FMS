//! Predictions: how long the rest of the route takes, waypoint by waypoint. Advisory only:
//! nothing here changes a command. Pure logic: no MAVLink.
//!
//! The path ahead (`Route::path_ahead`) is flown at each leg's airspeed in the current wind:
//! on a line at the groundspeed of its track, on an arc in steps, as its track turns. Speed
//! changes are taken as instant (SITL needs ~11 s to go from 16 to 28 m/s) and the aircraft as
//! flying the path exactly; it trails the arcs a little, so real turns take slightly longer.

use crate::lnav::{self, Velocity};
use crate::route::{PathAhead, Segment};

/// Arcs are flown in steps of at most this much turn, each at its middle's groundspeed.
const ARC_STEP_DEG: f64 = 5.0;

/// Below this groundspeed a track is taken to be flown at this speed: a crosswind stronger than
/// the airspeed would otherwise make it take forever.
const MIN_GROUNDSPEED_MPS: f64 = 1.0;

/// Samples of the ratio outside this range are dropped: in turns, or while ArduPilot's wind
/// estimate is still settling, true airspeed (groundspeed - wind) can be far off for a while.
/// Real air gives about 1.0 (sea level, cold) to 1.2 (2500 m, hot).
const RATIO_RANGE: std::ops::RangeInclusive<f64> = 0.85..=1.25;

/// The first this many samples are simply averaged; after that each new one counts this much,
/// so the ratio follows the last minute or so (one sample a second).
const RATIO_SAMPLES: u32 = 60;

/// The ratio of true to equivalent airspeed, measured in flight.
///
/// ArduPlane's airspeeds (`AIRSPEED_CRUISE`, speed commands, `VFR_HUD.airspeed`) are equivalent
/// airspeeds: what the wings feel. In thinner air (higher, warmer) the plane moves faster through
/// it: SITL at 340 m flew 22.0 m/s by `VFR_HUD` but 22.7 m/s through the air (`docs/testing.md`).
/// The air's density would give it too, but only as well as its temperature is known; this
/// needs none, and follows the weather and the altitude.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AirspeedRatio {
    ratio: f64,
    samples: u32,
}

impl Default for AirspeedRatio {
    /// 1 until measured: true airspeed taken as equivalent.
    fn default() -> Self {
        AirspeedRatio {
            ratio: 1.0,
            samples: 0,
        }
    }
}

impl AirspeedRatio {
    /// Adds a sample: the true airspeed (groundspeed - wind, with the climb rate) and the
    /// aircraft's equivalent airspeed at the same moment. Samples outside `RATIO_RANGE` are dropped.
    pub fn add(&mut self, true_mps: f64, equivalent_mps: f64) {
        if equivalent_mps <= 0.0 {
            return;
        }
        let sample = true_mps / equivalent_mps;
        if !RATIO_RANGE.contains(&sample) {
            return;
        }
        // A running mean at first (1/1, 1/2, 1/3, ...), then a moving average of fixed weight:
        // like `ratio += (sample - ratio) / n` in Python.
        self.samples = (self.samples + 1).min(RATIO_SAMPLES);
        self.ratio += (sample - self.ratio) / f64::from(self.samples);
    }

    /// True airspeed per equivalent airspeed.
    pub fn ratio(&self) -> f64 {
        self.ratio
    }
}

/// When the aircraft gets to a waypoint ahead.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WaypointEta {
    /// Index in `Route::points`, as in `route::WaypointAhead`.
    pub index: usize,
    /// Meters and seconds to where the aircraft is abeam it (halfway round its turn).
    pub distance_m: f64,
    pub time_s: f64,
    /// Seconds to where the route moves on past it (where its turn starts).
    pub sequence_s: f64,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Prediction {
    /// Each waypoint ahead, in order.
    pub waypoints: Vec<WaypointEta>,
    /// To the end of the route (the last waypoint).
    pub distance_m: f64,
    pub time_s: f64,
}

/// Distance and time along the path, at the end of each piece and of each step on an arc:
/// what the time is anywhere in between is interpolated.
struct Profile {
    /// (meters, seconds) from the aircraft, both increasing. Starts at (0, 0).
    points: Vec<(f64, f64)>,
}

impl Profile {
    fn last(&self) -> (f64, f64) {
        // Never empty: `new` puts the start in.
        self.points[self.points.len() - 1]
    }

    /// Adds `length_m` flown at `groundspeed_mps`.
    fn fly(&mut self, length_m: f64, groundspeed_mps: f64) {
        let (m, s) = self.last();
        let speed = groundspeed_mps.max(MIN_GROUNDSPEED_MPS);
        self.points.push((m + length_m, s + length_m / speed));
    }

    /// Seconds to `distance_m` along the path.
    fn time_at(&self, distance_m: f64) -> f64 {
        // `windows(2)` gives each pair of neighbours, like `zip(points, points[1:])`.
        for pair in self.points.windows(2) {
            let ((m0, s0), (m1, s1)) = (pair[0], pair[1]);
            if distance_m <= m1 {
                // A piece of zero length (a leg used up by its turns) has nothing to divide.
                if m1 - m0 <= 0.0 {
                    return s0;
                }
                return s0 + (s1 - s0) * (distance_m - m0) / (m1 - m0);
            }
        }
        self.last().1
    }
}

/// Predicts the time to each waypoint of `path`. `airspeed_on_leg` gives the airspeed flown
/// while the route's active leg is `i` (see `route::Piece::leg`); `wind` is taken to stay as is.
///
/// `impl Fn(usize) -> f64` accepts any function or closure of that shape, like passing a
/// callable in Python, but checked at compile time (and without the cost of a call through a
/// pointer: the compiler makes a copy of `predict` for each closure it is used with).
pub fn predict(
    path: &PathAhead,
    airspeed_on_leg: impl Fn(usize) -> f64,
    wind: Velocity,
) -> Prediction {
    let mut profile = Profile {
        points: vec![(0.0, 0.0)],
    };
    for piece in &path.pieces {
        let airspeed = airspeed_on_leg(piece.leg);
        match piece.segment {
            Segment::Line(leg) => {
                let gs = lnav::groundspeed_on_track(leg.track_deg(), airspeed, wind);
                profile.fly(piece.length_m, gs);
            }
            Segment::Arc(arc) => {
                if arc.radius_m <= 0.0 || piece.length_m <= 0.0 {
                    continue;
                }
                let dir = arc.sweep_deg.signum();
                // The part ahead is the end of the arc: it starts this far round.
                let left_deg = (piece.length_m / arc.radius_m).to_degrees();
                let done_deg = (arc.sweep_deg.abs() - left_deg).max(0.0);
                // At least one step; `as usize` truncates a float, like `int()` in Python.
                let steps = (left_deg / ARC_STEP_DEG).ceil().max(1.0) as usize;
                let step_deg = left_deg / steps as f64;
                for k in 0..steps {
                    let mid_deg = done_deg + (k as f64 + 0.5) * step_deg;
                    // Seen from the centre at this bearing, the track is a quarter turn on.
                    let track = arc.start_bearing_deg + dir * (mid_deg + 90.0);
                    let gs = lnav::groundspeed_on_track(track, airspeed, wind);
                    profile.fly(arc.radius_m * step_deg.to_radians(), gs);
                }
            }
        }
    }

    let waypoints = path
        .waypoints
        .iter()
        .map(|w| WaypointEta {
            index: w.index,
            distance_m: w.abeam_m,
            time_s: profile.time_at(w.abeam_m),
            sequence_s: profile.time_at(w.sequence_m),
        })
        .collect();
    let (distance_m, time_s) = profile.last();
    Prediction {
        waypoints,
        distance_m,
        time_s,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lnav::{Arc, Leg, Point};
    use crate::route::{Piece, WaypointAhead};

    const START: Point = Point {
        lat: 49.0,
        lon: 16.0,
    };

    /// A straight path of `length_m` towards `track_deg`, on leg 0.
    fn line(track_deg: f64, length_m: f64) -> Piece {
        Piece {
            segment: Segment::Line(Leg {
                from: START,
                to: lnav::destination(START, track_deg, length_m),
            }),
            length_m,
            leg: 0,
        }
    }

    /// A whole circle, clockwise, starting with the aircraft heading north.
    fn circle(radius_m: f64) -> Piece {
        let arc = Arc {
            center: lnav::destination(START, 90.0, radius_m),
            radius_m,
            start_bearing_deg: 270.0,
            sweep_deg: 360.0,
        };
        Piece {
            segment: Segment::Arc(arc),
            length_m: arc.length_m(),
            leg: 0,
        }
    }

    fn path(pieces: Vec<Piece>) -> PathAhead {
        PathAhead {
            pieces,
            waypoints: Vec::new(),
        }
    }

    #[test]
    fn a_line_in_calm_air_takes_length_over_airspeed() {
        let p = predict(&path(vec![line(0.0, 1000.0)]), |_| 20.0, Velocity::CALM);
        assert!((p.time_s - 50.0).abs() < 1e-9);
        assert_eq!(p.distance_m, 1000.0);
    }

    #[test]
    fn head_and_tailwind_change_the_time() {
        let wind = Velocity::wind_from(0.0, 5.0); // from the north
        let into = predict(&path(vec![line(0.0, 1500.0)]), |_| 20.0, wind);
        let with = predict(&path(vec![line(180.0, 1500.0)]), |_| 20.0, wind);
        assert!((into.time_s - 100.0).abs() < 1e-6); // 15 m/s
        assert!((with.time_s - 60.0).abs() < 1e-6); // 25 m/s
    }

    #[test]
    fn a_circle_in_wind_takes_longer_than_in_calm_air() {
        // Slow into the wind, fast with it: time is length over speed, so the slow part weighs
        // more. Exactly: the mean of 1 / (groundspeed) round the circle.
        let radius = 100.0;
        let calm = predict(&path(vec![circle(radius)]), |_| 20.0, Velocity::CALM);
        let windy = predict(
            &path(vec![circle(radius)]),
            |_| 20.0,
            Velocity::wind_from(270.0, 8.0),
        );
        let length = 2.0 * std::f64::consts::PI * radius;
        assert!((calm.time_s - length / 20.0).abs() < 1e-6);
        // Numerically, to compare the 5° steps with: 1° steps of the same formula.
        let wind = Velocity::wind_from(270.0, 8.0);
        let fine: f64 = (0..360)
            .map(|k| {
                let gs = lnav::groundspeed_on_track(k as f64 + 0.5, 20.0, wind);
                radius * 1f64.to_radians() / gs
            })
            .sum();
        assert!(windy.time_s > calm.time_s);
        assert!(
            (windy.time_s - fine).abs() < 0.05,
            "{} s, expected {fine} s",
            windy.time_s
        );
    }

    #[test]
    fn each_leg_flies_at_its_own_airspeed() {
        let mut second = line(90.0, 600.0);
        second.leg = 1;
        let p = predict(
            &path(vec![line(0.0, 400.0), second]),
            |leg| if leg == 0 { 20.0 } else { 15.0 },
            Velocity::CALM,
        );
        assert!((p.time_s - (20.0 + 40.0)).abs() < 1e-9);
    }

    #[test]
    fn waypoint_times_are_interpolated_along_the_path() {
        let mut p = path(vec![line(0.0, 400.0), line(0.0, 600.0)]);
        p.pieces[1].leg = 1;
        p.waypoints = vec![WaypointAhead {
            index: 1,
            sequence_m: 400.0,
            abeam_m: 500.0,
        }];
        let pred = predict(&p, |leg| if leg == 0 { 20.0 } else { 10.0 }, Velocity::CALM);
        let wp = pred.waypoints[0];
        assert_eq!(wp.index, 1);
        assert!((wp.sequence_s - 20.0).abs() < 1e-9);
        assert!((wp.time_s - 30.0).abs() < 1e-9); // 100 m more at 10 m/s
        assert_eq!(wp.distance_m, 500.0);
    }

    #[test]
    fn airspeed_ratio_averages_and_drops_outliers() {
        let mut r = AirspeedRatio::default();
        assert_eq!(r.ratio(), 1.0);
        r.add(22.7, 22.0);
        assert!(
            (r.ratio() - 22.7 / 22.0).abs() < 1e-9,
            "the first sample is taken as is"
        );
        // A turn with a wrong wind estimate: dropped, as is a bad equivalent airspeed.
        r.add(15.0, 22.0);
        r.add(22.0, 0.0);
        assert!((r.ratio() - 22.7 / 22.0).abs() < 1e-9);
        r.add(22.0 * 1.01, 22.0);
        assert!(
            (r.ratio() - (1.0318 + 1.01) / 2.0).abs() < 1e-3,
            "{}",
            r.ratio()
        );
    }

    #[test]
    fn airspeed_ratio_follows_a_change_within_a_few_minutes() {
        let mut r = AirspeedRatio::default();
        for _ in 0..1000 {
            r.add(20.0, 20.0);
        }
        // After 60 samples it still moves, by 1/60 of the difference each.
        for _ in 0..180 {
            r.add(21.0, 20.0);
        }
        assert!((r.ratio() - 1.05).abs() < 0.003, "{}", r.ratio());
    }

    #[test]
    fn nothing_ahead_takes_no_time() {
        let p = predict(&PathAhead::default(), |_| 20.0, Velocity::CALM);
        assert_eq!(p, Prediction::default());
    }
}
