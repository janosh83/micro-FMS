//! Predictions: how long the rest of the route takes, waypoint by waypoint. Advisory only:
//! nothing here changes a command. Pure logic: no MAVLink.
//!
//! The path ahead (`Route::path_ahead`) is flown at each leg's airspeed in the current wind:
//! on a line at the groundspeed of its track, on an arc in steps, as its track turns. Speed
//! changes are taken as instant (SITL needs ~11 s to go from 16 to 28 m/s) and the aircraft as
//! flying the path exactly; it trails the arcs a little, so real turns take slightly longer.
//!
//! Altitudes: a copy of the FMS's own VNAV is flown along the same path and times, and the
//! aircraft follows its targets as ArduPlane does (approaching them with a time constant, at
//! most at the climb and sink limits: the simulator's model, fitted to SITL). Climbing and
//! descending are taken not to change the groundspeed.
//!
//! Battery: the charge used so far (`BATTERY_STATUS`) plus the current in level flight for the
//! time ahead. Climbs take more and descents less: over a route they partly even out, but a
//! route that is mostly climb is predicted short of what it takes.

use crate::lnav::{self, Point, Velocity};
use crate::route::{PathAhead, Segment, Tuning};
use crate::vnav::{Mode, Vnav};
use serde::Deserialize;

/// The altitude is flown ahead in steps of this, or longer ones for a very long prediction, so
/// there are never more than `MAX_VERTICAL_STEPS` (2 hours at 0.5 s; a slow groundspeed against
/// a strong wind could make a short route take that long).
const VERTICAL_STEP_S: f64 = 0.5;
const MAX_VERTICAL_STEPS: f64 = 15_000.0;

/// Time constant of the altitude approaching its target, before the rate limits: the
/// simulator's (`sim::Model::alt_time_s`), fitted to SITL, where descents trail the path by
/// ~10 m at 3 m/s.
const ALT_TIME_S: f64 = 3.0;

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

/// The current is averaged over about this many samples, one a second: two minutes, as it
/// changes with every gust and turn.
const CURRENT_SAMPLES: u32 = 120;

/// The `[battery]` table of `fms.toml`.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct BatterySettings {
    /// Current in level flight at cruise, A: used until it is measured in flight.
    pub cruise_current_a: f64,
    /// Share of the capacity to land with, percent: what must be left at home after the route
    /// and the way back.
    pub reserve_percent: f64,
}

impl Default for BatterySettings {
    fn default() -> Self {
        BatterySettings {
            // Typical of a 1.5-2 m electric trainer on 4S at cruise; not yet measured on ours.
            cruise_current_a: 10.0,
            // A LiPo lands with a quarter left: it lasts longer, and leaves room for a go-around.
            reserve_percent: 25.0,
        }
    }
}

/// The current in level flight, measured: starts at the setting, then follows the samples.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CruiseCurrent {
    current_a: f64,
    samples: u32,
}

impl CruiseCurrent {
    pub fn new(settings: BatterySettings) -> Self {
        CruiseCurrent {
            current_a: settings.cruise_current_a,
            samples: 0,
        }
    }

    /// A sample taken in level flight. The setting is dropped at the first one: a running mean,
    /// then a moving average, as `AirspeedRatio`. True once, when the samples first fill the
    /// average: the current is then worth noting.
    pub fn add(&mut self, current_a: f64) -> bool {
        let was_full = self.samples == CURRENT_SAMPLES;
        self.samples = (self.samples + 1).min(CURRENT_SAMPLES);
        self.current_a += (current_a - self.current_a) / f64::from(self.samples);
        !was_full && self.samples == CURRENT_SAMPLES
    }

    pub fn current_a(&self) -> f64 {
        self.current_a
    }

    /// Whether it is measured yet, or still the setting.
    pub fn measured(&self) -> bool {
        self.samples > 0
    }
}

/// The battery as the prediction starts from it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Energy {
    /// Charge used so far, mAh (`BATTERY_STATUS.current_consumed`).
    pub used_mah: f64,
    /// Current flying on, A (`CruiseCurrent`).
    pub current_a: f64,
    /// Whether that is measured yet, or still the setting.
    pub measured: bool,
    /// The battery's capacity (`BATT_CAPACITY`), if known.
    pub capacity_mah: Option<f64>,
    /// Share of the capacity to keep, 0-1 (`BatterySettings::reserve_percent`).
    pub reserve: f64,
}

impl Energy {
    /// Charge used by `time_s` from now. A for an hour is 1000 mAh: A·s / 3.6.
    pub fn used_after(&self, time_s: f64) -> f64 {
        self.used_mah + self.current_a * time_s / 3.6
    }
}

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
    /// Altitude there, where the waypoint's altitude is due (see `route::WaypointAhead`);
    /// `None` when altitudes were not predicted.
    pub alt_m: Option<f64>,
    /// Charge used by then (abeam), mAh; `None` without `Prediction::with_energy`.
    pub used_mah: Option<f64>,
}

/// Where a climb ends or a descent starts, along the path.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VerticalPoint {
    pub kind: VerticalKind,
    pub distance_m: f64,
    pub position: Point,
    /// The aircraft's altitude there.
    pub alt_m: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum VerticalKind {
    /// Top of climb: VNAV stops climbing, the aircraft is within 5 m of its target.
    TopOfClimb,
    /// Top of descent: VNAV starts down its descent path.
    TopOfDescent,
}

/// What the altitude predictions start from: a copy of the FMS's VNAV, the aircraft's altitude
/// and the settings (climb and sink limits, descent rate, minimum altitude).
pub struct VerticalStart {
    pub vnav: Vnav,
    pub alt_m: f64,
    pub tuning: Tuning,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Prediction {
    /// Each waypoint ahead, in order.
    pub waypoints: Vec<WaypointEta>,
    /// To the end of the route (the last waypoint).
    pub distance_m: f64,
    pub time_s: f64,
    /// Tops of climb and descent ahead, in order; empty when altitudes were not predicted.
    pub vertical: Vec<VerticalPoint>,
    /// The battery at the start, if known (`with_energy`).
    pub energy: Option<Energy>,
    /// From the end of the route straight home, if home is known (`with_way_home`).
    pub way_home: Option<WayHome>,
}

/// The way from the route's last waypoint straight home, at cruise airspeed in the current wind:
/// what an RTL after the route would fly.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WayHome {
    pub distance_m: f64,
    pub time_s: f64,
}

/// What the battery allows after the route.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Reserve {
    /// Charge left on getting home after the route, mAh.
    pub at_home_mah: f64,
    /// What should be left then, mAh.
    pub reserve_mah: f64,
    /// How long the hold at the end may last before the charge left is only enough for the way
    /// home and the reserve: negative when it is short already.
    pub hold_s: f64,
}

impl Reserve {
    pub fn is_short(&self) -> bool {
        self.at_home_mah < self.reserve_mah
    }
}

impl Prediction {
    /// The charge used at each waypoint, from the battery now.
    pub fn with_energy(mut self, energy: Energy) -> Self {
        for w in &mut self.waypoints {
            w.used_mah = Some(energy.used_after(w.time_s));
        }
        self.energy = Some(energy);
        self
    }

    /// Charge used at the end of the route, mAh.
    pub fn used_mah(&self) -> Option<f64> {
        Some(self.energy?.used_after(self.time_s))
    }

    /// Charge left at the end of the route, mAh, if the capacity is known.
    pub fn left_mah(&self) -> Option<f64> {
        Some(self.energy?.capacity_mah? - self.used_mah()?)
    }

    /// The way home after the route: `distance_m` at `groundspeed_mps`.
    pub fn with_way_home(mut self, distance_m: f64, groundspeed_mps: f64) -> Self {
        self.way_home = Some(WayHome {
            distance_m,
            time_s: distance_m / groundspeed_mps.max(MIN_GROUNDSPEED_MPS),
        });
        self
    }

    /// The reserve after the route and the way home: needs the capacity and home. The hold is
    /// taken at the level current (its bank costs a little more).
    pub fn reserve(&self) -> Option<Reserve> {
        let energy = self.energy?;
        let home_mah = energy.current_a * self.way_home?.time_s / 3.6;
        let at_home_mah = self.left_mah()? - home_mah;
        let reserve_mah = energy.capacity_mah? * energy.reserve;
        // mAh for an A is 1/3.6 per second, so seconds are mAh × 3.6 / A.
        let hold_s = (at_home_mah - reserve_mah) * 3.6 / energy.current_a.max(0.1);
        Some(Reserve {
            at_home_mah,
            reserve_mah,
            hold_s,
        })
    }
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

    /// Meters along the path at `time_s`, and the groundspeed there.
    fn at_time(&self, time_s: f64) -> (f64, f64) {
        for pair in self.points.windows(2) {
            let ((m0, s0), (m1, s1)) = (pair[0], pair[1]);
            if time_s <= s1 && s1 > s0 {
                let speed = (m1 - m0) / (s1 - s0);
                return (m0 + speed * (time_s - s0).max(0.0), speed);
            }
        }
        (self.last().0, 0.0)
    }
}

/// The altitudes along the path: at each waypoint's due point (`sequence_m`, in the order of
/// `due_m`), and the tops of climb and descent. Flies `start.vnav` ahead as the FMS would.
fn fly_vertical(
    profile: &Profile,
    path: &PathAhead,
    start: VerticalStart,
) -> (Vec<f64>, Vec<VerticalPoint>) {
    let VerticalStart {
        mut vnav,
        mut alt_m,
        tuning,
    } = start;
    let total_s = profile.last().1;
    let step_s = VERTICAL_STEP_S.max(total_s / MAX_VERTICAL_STEPS);
    let mut due_alt = Vec::with_capacity(path.waypoints.len());
    let mut points = Vec::new();
    let mut previous: Option<Mode> = None;
    let mut t = 0.0;
    loop {
        let (d, groundspeed) = profile.at_time(t);
        // Waypoints whose due point has been reached: the route has moved on past them.
        while let Some(w) = path.waypoints.get(due_alt.len())
            && w.sequence_m <= d
        {
            due_alt.push(alt_m);
        }
        if t >= total_s {
            break;
        }
        // What VNAV sees from here: the waypoints not yet passed, and how far to each.
        let ahead: Vec<(usize, f64)> = path
            .waypoints
            .iter()
            .filter(|w| w.sequence_m > d)
            .map(|w| (w.index, w.sequence_m - d))
            .collect();
        let target = vnav.update(&ahead, alt_m, groundspeed, &tuning);
        let kind = match (previous, target.mode) {
            (Some(Mode::Climb), m) if m != Mode::Climb => Some(VerticalKind::TopOfClimb),
            (p, Mode::Descent) if p != Some(Mode::Descent) => Some(VerticalKind::TopOfDescent),
            _ => None,
        };
        if let Some(kind) = kind
            && let Some(position) = path.point_at(d)
        {
            points.push(VerticalPoint {
                kind,
                distance_m: d,
                position,
                alt_m,
            });
        }
        previous = Some(target.mode);
        let rate = ((target.alt_m - alt_m) / ALT_TIME_S)
            .clamp(-tuning.sink_limit_mps, tuning.climb_limit_mps);
        let dt = step_s.min(total_s - t);
        alt_m += rate * dt;
        t += dt;
    }
    // The end of the route: the last waypoint's due point, which rounding may leave a hair
    // ahead of the distance reached.
    due_alt.resize(path.waypoints.len(), alt_m);
    (due_alt, points)
}

/// Predicts the time to each waypoint of `path`. `airspeed_on_leg` gives the airspeed flown
/// while the route's active leg is `i` (see `route::Piece::leg`); `wind` is taken to stay as is.
/// With `vertical`, the altitudes too.
///
/// `impl Fn(usize) -> f64` accepts any function or closure of that shape, like passing a
/// callable in Python, but checked at compile time (and without the cost of a call through a
/// pointer: the compiler makes a copy of `predict` for each closure it is used with).
pub fn predict(
    path: &PathAhead,
    airspeed_on_leg: impl Fn(usize) -> f64,
    wind: Velocity,
    vertical: Option<VerticalStart>,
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

    let (due_alt, vertical) = match vertical {
        Some(start) => fly_vertical(&profile, path, start),
        None => (Vec::new(), Vec::new()),
    };
    let waypoints = path
        .waypoints
        .iter()
        .enumerate()
        .map(|(i, w)| WaypointEta {
            index: w.index,
            distance_m: w.abeam_m,
            time_s: profile.time_at(w.abeam_m),
            sequence_s: profile.time_at(w.sequence_m),
            alt_m: due_alt.get(i).copied(),
            used_mah: None,
        })
        .collect();
    let (distance_m, time_s) = profile.last();
    Prediction {
        waypoints,
        distance_m,
        time_s,
        vertical,
        energy: None,
        way_home: None,
    }
}

/// A route's predictions kept from when it started, to compare with what happens: each waypoint
/// reported once, as the route moves on past it. For calibration: the event log then shows how
/// far off the predictions were, flight by flight.
#[derive(Debug, Clone, PartialEq)]
pub struct EtaCheck {
    /// The waypoints still to be reached, in order.
    waiting: Vec<WaypointEta>,
}

impl EtaCheck {
    pub fn new(prediction: &Prediction) -> Self {
        EtaCheck {
            waiting: prediction.waypoints.clone(),
        }
    }

    /// The waypoints the route has now moved on past, those up to `index` (the route's point
    /// index: the active leg starts there), each only once. `usize::MAX` when the route is
    /// finished: all of them.
    pub fn reached(&mut self, index: usize) -> Vec<WaypointEta> {
        // `partition_point` finds where the ones still ahead start, like `bisect` in Python:
        // the list is in order.
        let n = self.waiting.partition_point(|w| w.index <= index);
        // `drain` takes them out of the list and hands them over.
        self.waiting.drain(..n).collect()
    }
}

/// The event log's line for a waypoint reached `flown_s` after the route started, at `alt_m`,
/// against `predicted` then. `leg`: the same since the waypoint before was reached, where that
/// was not the start: predicted then, and flown since. It shows the model's error apart from
/// what the wind estimate had wrong at the start.
pub fn eta_note(
    predicted: &WaypointEta,
    flown_s: f64,
    leg: Option<(&WaypointEta, f64)>,
    alt_m: f64,
) -> String {
    let leg = leg.map_or(String::new(), |(p, flown_s)| {
        format!(
            "; leg {flown_s:.1} s, predicted {}",
            off(p.sequence_s, flown_s)
        )
    });
    let alt = predicted.alt_m.map_or(String::new(), |p| {
        format!("; at {alt_m:.0} m, predicted {p:.0} m")
    });
    format!(
        "WP{} reached at {flown_s:.1} s, predicted {}{leg}{alt}",
        predicted.index,
        off(predicted.sequence_s, flown_s)
    )
}

/// "44.0 s (+1.5 s, +3%)": a predicted time and how far off it was.
fn off(predicted_s: f64, flown_s: f64) -> String {
    let error_s = flown_s - predicted_s;
    let percent = if predicted_s > 0.0 {
        format!(", {:+.0}%", error_s / predicted_s * 100.0)
    } else {
        String::new()
    };
    format!("{predicted_s:.1} s ({error_s:+.1} s{percent})")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lnav::{Arc, Leg, Point};
    use crate::route::{Piece, WaypointAhead};
    use crate::vnav::Vnav;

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
            start_m: 0.0,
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
            start_m: 0.0,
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
        let p = predict(
            &path(vec![line(0.0, 1000.0)]),
            |_| 20.0,
            Velocity::CALM,
            None,
        );
        assert!((p.time_s - 50.0).abs() < 1e-9);
        assert_eq!(p.distance_m, 1000.0);
    }

    #[test]
    fn head_and_tailwind_change_the_time() {
        let wind = Velocity::wind_from(0.0, 5.0); // from the north
        let into = predict(&path(vec![line(0.0, 1500.0)]), |_| 20.0, wind, None);
        let with = predict(&path(vec![line(180.0, 1500.0)]), |_| 20.0, wind, None);
        assert!((into.time_s - 100.0).abs() < 1e-6); // 15 m/s
        assert!((with.time_s - 60.0).abs() < 1e-6); // 25 m/s
    }

    #[test]
    fn a_circle_in_wind_takes_longer_than_in_calm_air() {
        // Slow into the wind, fast with it: time is length over speed, so the slow part weighs
        // more. Exactly: the mean of 1 / (groundspeed) round the circle.
        let radius = 100.0;
        let calm = predict(&path(vec![circle(radius)]), |_| 20.0, Velocity::CALM, None);
        let windy = predict(
            &path(vec![circle(radius)]),
            |_| 20.0,
            Velocity::wind_from(270.0, 8.0),
            None,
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
            None,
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
        let pred = predict(
            &p,
            |leg| if leg == 0 { 20.0 } else { 10.0 },
            Velocity::CALM,
            None,
        );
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

    /// Straight north: `legs` of the given lengths (m) to waypoints 1, 2, ..., each with its
    /// altitude; VNAV from `start_alt_m`, at 20 m/s in calm air.
    fn fly_straight(legs: &[(f64, f64)], start_alt_m: f64) -> Prediction {
        let mut p = PathAhead::default();
        let mut altitudes = vec![None];
        let mut to_m = 0.0;
        for (i, &(length_m, alt_m)) in legs.iter().enumerate() {
            let mut piece = line(0.0, length_m);
            piece.leg = i;
            p.pieces.push(piece);
            to_m += length_m;
            p.waypoints.push(WaypointAhead {
                index: i + 1,
                sequence_m: to_m,
                abeam_m: to_m,
            });
            altitudes.push(Some(alt_m));
        }
        let start = VerticalStart {
            vnav: Vnav::new(altitudes, start_alt_m),
            alt_m: start_alt_m,
            tuning: Tuning::default(),
        };
        predict(&p, |_| 20.0, Velocity::CALM, Some(start))
    }

    #[test]
    fn a_climb_too_short_is_predicted_below_the_plan() {
        // 100 m up in 300 m (15 s at 20 m/s): at most 5 m/s, so about 70 m short.
        let p = fly_straight(&[(300.0, 150.0), (2000.0, 150.0)], 50.0);
        let at_wp1 = p.waypoints[0].alt_m.unwrap();
        assert!(at_wp1 < 130.0 && at_wp1 > 100.0, "{at_wp1} m at WP1");
        // It goes on climbing and levels off on the next leg: the top of climb.
        let toc = p.vertical[0];
        assert_eq!(toc.kind, VerticalKind::TopOfClimb);
        assert!(toc.distance_m > 300.0, "{} m", toc.distance_m);
        assert!((p.waypoints[1].alt_m.unwrap() - 150.0).abs() < 1.0);
    }

    #[test]
    fn a_descent_starts_at_the_top_of_descent_and_trails_its_path() {
        // 100 -> 40 m at 3 m/s and 20 m/s: 400 m before the waypoint, at 1600 m.
        let p = fly_straight(&[(500.0, 100.0), (1500.0, 40.0), (1000.0, 40.0)], 100.0);
        let tod = p.vertical[0];
        assert_eq!(tod.kind, VerticalKind::TopOfDescent);
        assert!(
            (tod.distance_m - 1600.0).abs() < 15.0,
            "T/D at {} m",
            tod.distance_m
        );
        // Following the path with a 3 s lag at 3 m/s: ~9 m high where 40 m is due, as SITL.
        let due = p.waypoints[1].alt_m.unwrap();
        assert!((due - 49.0).abs() < 2.0, "{due} m at WP2");
        assert!((p.waypoints[2].alt_m.unwrap() - 40.0).abs() < 1.0);
    }

    #[test]
    fn a_very_long_prediction_takes_longer_steps() {
        // 200 km at 20 m/s: 10 000 s, more than 15 000 steps of 0.5 s.
        let p = fly_straight(&[(100_000.0, 150.0), (100_000.0, 60.0)], 50.0);
        assert!((p.time_s - 10_000.0).abs() < 1.0);
        assert!((p.waypoints[0].alt_m.unwrap() - 150.0).abs() < 1.0);
        assert!((p.waypoints[1].alt_m.unwrap() - 60.0).abs() < 12.0);
    }

    #[test]
    fn altitudes_are_not_predicted_without_a_start() {
        let p = predict(
            &path(vec![line(0.0, 1000.0)]),
            |_| 20.0,
            Velocity::CALM,
            None,
        );
        assert!(p.vertical.is_empty());
    }

    fn eta(index: usize, sequence_s: f64) -> WaypointEta {
        WaypointEta {
            index,
            distance_m: 0.0,
            time_s: sequence_s,
            sequence_s,
            alt_m: Some(100.0),
            used_mah: None,
        }
    }

    #[test]
    fn the_cruise_current_starts_at_the_setting_then_follows_the_samples() {
        let mut c = CruiseCurrent::new(BatterySettings::default());
        assert_eq!((c.current_a(), c.measured()), (10.0, false));
        assert!(!c.add(14.0));
        assert!(c.measured());
        assert_eq!(c.current_a(), 14.0);
        c.add(12.0);
        assert_eq!(c.current_a(), 13.0);
        // After two minutes' samples, each counts 1/120; the 120th says so, once.
        let settled: Vec<usize> = (3..=1000).filter(|_| c.add(8.0)).collect();
        assert_eq!(settled, [120]);
        assert!((c.current_a() - 8.0).abs() < 1e-3);
        c.add(128.0);
        assert!((c.current_a() - 9.0).abs() < 1e-3);
    }

    #[test]
    fn the_charge_used_grows_with_the_time_ahead() {
        let prediction = Prediction {
            waypoints: vec![eta(1, 180.0), eta(2, 360.0)],
            time_s: 720.0,
            ..Prediction::default()
        }
        .with_energy(Energy {
            used_mah: 500.0,
            current_a: 10.0,
            measured: true,
            capacity_mah: Some(5000.0),
            reserve: 0.25,
        });
        // 10 A for 3 minutes is 500 mAh.
        let used: Vec<f64> = prediction
            .waypoints
            .iter()
            .map(|w| w.used_mah.unwrap())
            .collect();
        assert_eq!(used, [1000.0, 1500.0]);
        assert_eq!(prediction.used_mah(), Some(2500.0));
        assert_eq!(prediction.left_mah(), Some(2500.0));
        let unknown = Prediction::default();
        assert_eq!((unknown.used_mah(), unknown.left_mah()), (None, None));
        // No home: no reserve.
        assert_eq!(prediction.reserve(), None);
        // 3600 m home at 20 m/s: 180 s at 10 A, 500 mAh. 2000 mAh at home, 1250 mAh to keep:
        // 750 mAh for the hold, 270 s at 10 A.
        let r = prediction.with_way_home(3600.0, 20.0).reserve().unwrap();
        assert_eq!(
            r,
            Reserve {
                at_home_mah: 2000.0,
                reserve_mah: 1250.0,
                hold_s: 270.0
            }
        );
        assert!(!r.is_short());
    }

    #[test]
    fn a_route_too_long_for_the_battery_is_short_of_the_reserve() {
        // 10 A for 20 minutes is 3333 mAh: with 500 used, 1167 left of 5000, 1250 to keep.
        let p = Prediction {
            time_s: 1200.0,
            ..Prediction::default()
        }
        .with_energy(Energy {
            used_mah: 500.0,
            current_a: 10.0,
            measured: true,
            capacity_mah: Some(5000.0),
            reserve: 0.25,
        })
        .with_way_home(0.0, 20.0);
        let r = p.reserve().unwrap();
        assert!(r.is_short());
        assert!(r.hold_s < 0.0);
    }

    #[test]
    fn eta_check_reports_each_waypoint_once() {
        let prediction = Prediction {
            waypoints: vec![eta(1, 10.0), eta(2, 50.0), eta(3, 90.0)],
            ..Prediction::default()
        };
        let mut check = EtaCheck::new(&prediction);
        assert_eq!(check.reached(0), [], "on the first leg: none yet");
        let first: Vec<usize> = check.reached(1).iter().map(|w| w.index).collect();
        assert_eq!(first, [1]);
        assert_eq!(check.reached(1), [], "only once");
        // Two at once (a short leg between two ticks), then the end of the route.
        let next: Vec<usize> = check.reached(usize::MAX).iter().map(|w| w.index).collect();
        assert_eq!(next, [2, 3]);
    }

    #[test]
    fn eta_notes_say_how_far_off() {
        assert_eq!(
            eta_note(&eta(3, 44.0), 45.5, None, 98.4),
            "WP3 reached at 45.5 s, predicted 44.0 s (+1.5 s, +3%); at 98 m, predicted 100 m"
        );
        assert_eq!(
            eta_note(&eta(3, 44.0), 45.5, Some((&eta(3, 20.0), 20.5)), 98.4),
            "WP3 reached at 45.5 s, predicted 44.0 s (+1.5 s, +3%); \
             leg 20.5 s, predicted 20.0 s (+0.5 s, +2%); at 98 m, predicted 100 m"
        );
        let mut no_alt = eta(1, 0.0);
        no_alt.alt_m = None;
        assert_eq!(
            eta_note(&no_alt, 0.5, None, 50.0),
            "WP1 reached at 0.5 s, predicted 0.0 s (+0.5 s)"
        );
    }

    #[test]
    fn nothing_ahead_takes_no_time() {
        let p = predict(&PathAhead::default(), |_| 20.0, Velocity::CALM, None);
        assert_eq!(p, Prediction::default());
    }
}
