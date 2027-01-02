//! The FMS's flight phases: what it is doing, and when it moves on. Pure logic: no MAVLink.
//!
//! ```text
//!   Standby --engage, plan has waypoints--> Enroute --last waypoint passed--> Hold
//!      ^                                   |  ^                                |
//!      +--------- plan changed ------------+  +---- engage (same plan) --------+
//! ```
//! Engaging means the pilot selected GUIDED. Changing the plan returns to Standby, and the next
//! engage starts the new plan. While the pilot has control, nothing moves on.
//! Each phase carries its own VNAV, so altitude is commanded alongside the course.

use crate::lnav::{self, Guidance, Leg, Orbit, Point, Velocity};
use crate::predict::{self, Energy, Prediction, Reserve, VerticalStart};
use crate::route::{Route, Tuning, Waypoint};
use crate::vnav::{self, Vnav};

/// The aircraft's state, as measured.
#[derive(Debug, Clone, Copy)]
pub struct Nav {
    pub position: Point,
    /// Velocity over the ground.
    pub ground: Velocity,
    /// The air's velocity, `Velocity::CALM` if unknown.
    pub wind: Velocity,
    /// Altitude above home in meters.
    pub alt_m: f64,
}

/// What to command this cycle.
#[derive(Debug, Clone, Copy)]
pub struct Output {
    pub lateral: Guidance,
    pub vertical: vnav::Target,
    /// Airspeed from the mission, `None` if it sets none: then none is commanded.
    pub airspeed_mps: Option<f64>,
}

/// A waypoint whose altitude the aircraft is predicted to miss: see `Fms::altitude_misses`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AltitudeMiss {
    /// The waypoint's number in the plan, from 1.
    pub wp: usize,
    /// What VNAV will command there: the plan's altitude, at least the minimum altitude.
    pub due_m: f64,
    pub predicted_m: f64,
}

/// Misses smaller than this are not reported: descents trail their path by ~9 m anyway
/// (ArduPlane's lag), so every descent would be.
pub const ALTITUDE_MISS_M: f64 = 15.0;

/// An `enum` whose variants carry data, unlike Python's `Enum`: each phase holds exactly what it
/// needs, and there is no route to misuse while in `Standby`.
/// The variants with `{ ... }` have named fields, like a small struct each.
pub enum Phase {
    /// Nothing to fly yet.
    Standby,
    /// Flying the route.
    Enroute { route: Route, vnav: Vnav },
    /// Route complete: circling right-hand, tangent to the last leg at the last waypoint,
    /// at the altitude of the last waypoint passed.
    Hold { orbit: Orbit, vnav: Vnav },
}

impl Phase {
    pub fn name(&self) -> &'static str {
        match self {
            Phase::Standby => "STANDBY",
            Phase::Enroute { .. } => "ENROUTE",
            Phase::Hold { .. } => "HOLD",
        }
    }
}

/// What happened when the pilot handed control to the FMS.
#[derive(Debug, PartialEq)]
pub enum Engage {
    /// A new route: direct from the aircraft to waypoint 1, then the plan. `entry_turn_deg` is
    /// the turn onto the direct leg, positive = right; `None` if the leg starts at the aircraft.
    Started {
        legs: usize,
        entry_turn_deg: Option<f64>,
    },
    /// The interrupted route continues.
    Resumed {
        leg: usize,
        legs: usize,
    },
    NoWaypoints,
    NoPosition,
}

pub struct Fms {
    phase: Phase,
    plan: Vec<Waypoint>,
    tuning: Tuning,
    /// ArduPlane's `AIRSPEED_CRUISE`, flown where the mission sets no speed; `None` until read.
    cruise_mps: Option<f64>,
    /// True airspeed per equivalent airspeed (`predict::AirspeedRatio`): ArduPlane's airspeeds
    /// are equivalent, the predictions need true ones. 1 until measured.
    airspeed_ratio: f64,
    /// The battery now, for the predictions; `None` while `BATTERY_STATUS` has not said.
    energy: Option<Energy>,
    /// ArduPilot's home, for the way back after the route.
    home: Option<Point>,
}

impl Fms {
    pub fn new(tuning: Tuning) -> Self {
        Fms {
            phase: Phase::Standby,
            plan: Vec::new(),
            tuning,
            cruise_mps: None,
            airspeed_ratio: 1.0,
            energy: None,
            home: None,
        }
    }

    pub fn phase(&self) -> &Phase {
        &self.phase
    }

    pub fn tuning(&self) -> &Tuning {
        &self.tuning
    }

    /// The aircraft's cruise airspeed, for the predictions; `None` if it could not be read.
    pub fn set_cruise_airspeed(&mut self, cruise_mps: Option<f64>) {
        self.cruise_mps = cruise_mps;
    }

    /// The battery now, for the predictions.
    pub fn set_energy(&mut self, energy: Option<Energy>) {
        self.energy = energy;
    }

    pub fn energy(&self) -> Option<Energy> {
        self.energy
    }

    /// ArduPilot's home position, from the mission.
    pub fn set_home(&mut self, home: Option<Point>) {
        self.home = home;
    }

    /// True cruise airspeed: `AIRSPEED_CRUISE` by the measured ratio, else the current one.
    fn cruise_true_mps(&self, nav: Nav) -> f64 {
        // `unwrap_or_else` runs the closure only if needed, unlike `unwrap_or`, which takes a
        // value computed beforehand.
        self.cruise_mps
            .map(|c| c * self.airspeed_ratio)
            .unwrap_or_else(|| (nav.ground - nav.wind).speed_mps())
    }

    /// `prediction` with the battery and the way home from `from`, where known.
    fn with_battery(&self, prediction: Prediction, from: Point, nav: Nav) -> Prediction {
        let prediction = match self.energy {
            Some(energy) => prediction.with_energy(energy),
            None => prediction,
        };
        match self.home {
            Some(home) => {
                let leg = Leg { from, to: home };
                let gs = lnav::groundspeed_on_track(
                    leg.track_deg(),
                    self.cruise_true_mps(nav),
                    nav.wind,
                );
                prediction.with_way_home(leg.length_m(), gs)
            }
            None => prediction,
        }
    }

    /// What the battery allows after the route: enroute from the prediction; in the hold, from
    /// now (its `hold_s` is how much longer it may last). `None` unless the battery, its
    /// capacity and home are known.
    pub fn reserve(&self, nav: Nav) -> Option<Reserve> {
        match &self.phase {
            Phase::Enroute { .. } => self.predict(nav)?.reserve(),
            Phase::Hold { orbit, .. } => self
                .with_battery(Prediction::default(), orbit.center, nav)
                .reserve(),
            Phase::Standby => None,
        }
    }

    /// True airspeed per equivalent airspeed, as measured, for the predictions.
    pub fn set_airspeed_ratio(&mut self, ratio: f64) {
        self.airspeed_ratio = ratio;
    }

    /// The plan from the aircraft's mission.
    pub fn plan(&self) -> &[Waypoint] {
        &self.plan
    }

    /// A plan from the aircraft's mission. If it differs from the current one, the FMS goes back
    /// to `Standby` and starts it at the next engage. Returns whether it changed.
    pub fn set_plan(&mut self, plan: Vec<Waypoint>) -> bool {
        if plan == self.plan {
            return false;
        }
        self.plan = plan;
        self.phase = Phase::Standby;
        true
    }

    /// The pilot selected GUIDED. An interrupted route resumes; otherwise the plan starts again
    /// from where the aircraft is.
    pub fn engage(&mut self, nav: Option<Nav>) -> Engage {
        if let Phase::Enroute { route, .. } = &mut self.phase {
            route.resume();
            return Engage::Resumed {
                leg: route.leg_number(),
                legs: route.leg_count(),
            };
        }
        let Some(nav) = nav else {
            return Engage::NoPosition;
        };
        let Some(first) = self.plan.first() else {
            return Engage::NoWaypoints;
        };
        // Turn onto the line to waypoint 1 first, so the direct leg starts where the turn rolls
        // out. A leg from the aircraft itself would point backwards when flying away from it.
        let entry = entry_turn(nav, first.point, &self.tuning);
        let start = entry.map_or(nav.position, |arc| arc.end());
        // `once` + `chain` builds [start, plan...] without changing `plan`, like
        // `[start] + plan` in Python.
        let points = std::iter::once(start)
            .chain(self.plan.iter().map(|wp| wp.point))
            .collect();
        let Some(route) = Route::new(points, self.tuning) else {
            return Engage::NoWaypoints;
        };
        let route = match entry {
            Some(arc) => route.with_entry_turn(arc),
            None => route,
        };
        let speeds = std::iter::once(None)
            .chain(self.plan.iter().map(|wp| wp.speed_mps))
            .collect();
        let route = route.with_speeds(speeds);
        // Same indices as the route's waypoints: the start point has no altitude constraint.
        let altitudes = std::iter::once(None)
            .chain(self.plan.iter().map(|wp| wp.alt_m))
            .collect();
        let legs = route.leg_count();
        self.phase = Phase::Enroute {
            route,
            vnav: Vnav::new(altitudes, nav.alt_m),
        };
        Engage::Started {
            legs,
            entry_turn_deg: entry.map(|arc| arc.sweep_deg),
        }
    }

    /// How long the rest of the route takes from `nav`, waypoint by waypoint; `None` unless
    /// flying one. Each leg is flown at the mission's airspeed for it, like `update` commands.
    /// Where the mission sets none, ArduPlane flies its cruise airspeed (`AIRSPEED_CRUISE`);
    /// until that is read, the current airspeed stands in for it.
    pub fn predict(&self, nav: Nav) -> Option<Prediction> {
        let Phase::Enroute { route, vnav } = &self.phase else {
            return None;
        };
        // The mission's and ArduPlane's airspeeds are equivalent airspeeds: made true by the
        // measured ratio. The current airspeed (groundspeed - wind) is true already.
        let ratio = self.airspeed_ratio;
        let cruise_mps = self.cruise_true_mps(nav);
        let path = route.path_ahead(nav.position, nav.ground, nav.wind);
        // The closure borrows `self.plan`; `move` is not needed, as it is used right here.
        let airspeed_on_leg = |leg: usize| {
            self.plan
                .get(leg)
                .and_then(|wp| wp.speed_mps)
                .map_or(cruise_mps, |s| s * ratio)
        };
        let vertical = VerticalStart {
            vnav: vnav.clone(),
            alt_m: nav.alt_m,
            tuning: self.tuning,
        };
        let prediction = predict::predict(&path, airspeed_on_leg, nav.wind, Some(vertical));
        // Home from the route's last waypoint.
        let end = self.plan.last()?.point;
        Some(self.with_battery(prediction, end, nav))
    }

    /// The waypoints ahead whose altitude the aircraft is predicted to miss by more than
    /// `ALTITUDE_MISS_M` where it is due: a climb or descent steeper than the plane's limits, in
    /// this wind and at these airspeeds. Empty unless flying a route.
    pub fn altitude_misses(&self, nav: Nav) -> Vec<AltitudeMiss> {
        self.predict(nav).map_or(Vec::new(), |p| self.misses_in(&p))
    }

    /// `altitude_misses` for a prediction already made.
    pub fn misses_in(&self, prediction: &Prediction) -> Vec<AltitudeMiss> {
        let min_alt_m = self.tuning.min_alt_m;
        prediction
            .waypoints
            .iter()
            // `filter_map` keeps only the `Some`s: waypoints with an altitude and a prediction,
            // missed by more than the margin.
            .filter_map(|w| {
                // The route's point k is the plan's waypoint k, counted from 1.
                let due_m = self.plan.get(w.index - 1)?.alt_m?.max(min_alt_m);
                let predicted_m = w.alt_m?;
                ((predicted_m - due_m).abs() > ALTITUDE_MISS_M).then_some(AltitudeMiss {
                    wp: w.index,
                    due_m,
                    predicted_m,
                })
            })
            .collect()
    }

    /// What to command this cycle, `None` if there is nothing to fly. Moves through the route
    /// and into `Hold` only while `in_control`; otherwise it shows what it would command.
    pub fn update(&mut self, nav: Nav, in_control: bool) -> Option<Output> {
        let tuning = self.tuning;
        let groundspeed = nav.ground.speed_mps();
        // Borrowing one field while `self.phase` is borrowed below is fine: Rust tracks the
        // fields of `self` separately (it would not through a method like `self.plan()`).
        let plan = &self.plan;
        match &mut self.phase {
            Phase::Standby => None,
            // The hold is flown at the last leg's speed.
            Phase::Hold { orbit, vnav } => Some(Output {
                lateral: guide_orbit(*orbit, nav, &tuning),
                vertical: vnav.update(&[], nav.alt_m, groundspeed, &tuning),
                airspeed_mps: plan.last().and_then(|wp| wp.speed_mps),
            }),
            Phase::Enroute { route, vnav } => {
                let lateral = if in_control {
                    route.update(nav.position, nav.ground, nav.wind)
                } else {
                    route.preview(nav.position, nav.ground)
                };
                if let Some(lateral) = lateral {
                    let ahead = route.distances_ahead(nav.position, nav.ground, nav.wind);
                    let vertical = vnav.update(&ahead, nav.alt_m, groundspeed, &tuning);
                    // The route's points are the start, then the plan: the active leg ends at
                    // plan waypoint `active_leg`, whose speed it is flown at.
                    let airspeed_mps = plan.get(route.active_leg()).and_then(|wp| wp.speed_mps);
                    return Some(Output {
                        lateral,
                        vertical,
                        airspeed_mps,
                    });
                }
                if !in_control {
                    return None;
                }
                // Last waypoint passed: move on to Hold, taking the VNAV along. `mem::replace`
                // takes the old phase out by value (leaving Standby for a moment), so its parts
                // can be moved into the new phase rather than copied.
                let orbit = hold_after(route.last_leg(), nav, &tuning);
                let Phase::Enroute { vnav, .. } =
                    std::mem::replace(&mut self.phase, Phase::Standby)
                else {
                    unreachable!("we are in the Enroute arm");
                };
                self.phase = Phase::Hold { orbit, vnav };
                self.update(nav, in_control)
            }
        }
    }
}

/// A right-hand orbit that touches `last` at its end, so the aircraft rolls straight into it.
/// Its radius is planned for full tailwind, like the route's turns.
fn hold_after(last: lnav::Leg, nav: Nav, tuning: &Tuning) -> Orbit {
    let radius_m = full_tailwind_radius_m(nav, tuning);
    Orbit {
        center: lnav::destination(last.to, last.track_deg() + 90.0, radius_m),
        radius_m,
        clockwise: true,
    }
}

/// Below this the track over the ground means little: on the ground, or hardly moving.
const MIN_TRACK_SPEED_MPS: f64 = 5.0;
/// A smaller turn onto the direct leg is left to the leg's own guidance.
const MIN_ENTRY_TURN_DEG: f64 = 10.0;

/// The turn from the aircraft's track onto the line to `to`, if one is needed and possible.
fn entry_turn(nav: Nav, to: Point, tuning: &Tuning) -> Option<lnav::Arc> {
    if nav.ground.speed_mps() < MIN_TRACK_SPEED_MPS {
        return None;
    }
    let radius_m = full_tailwind_radius_m(nav, tuning);
    lnav::direct_to_arc(nav.position, nav.ground.track_deg(), to, radius_m)
        .filter(|arc| arc.sweep_deg.abs() >= MIN_ENTRY_TURN_DEG)
}

/// Radius for a turn that may pass downwind: planned for airspeed + wind, like the route's turns.
fn full_tailwind_radius_m(nav: Nav, tuning: &Tuning) -> f64 {
    let airspeed = (nav.ground - nav.wind).speed_mps();
    lnav::turn_radius_m(airspeed + nav.wind.speed_mps(), tuning.turn_bank_deg)
}

fn guide_orbit(orbit: Orbit, nav: Nav, tuning: &Tuning) -> Guidance {
    let speed = nav.ground.speed_mps();
    let lead = lnav::circle_lead_deg(speed, orbit.radius_m, tuning.heading_gain);
    orbit.guide(nav.position, tuning.lookahead_m(speed), lead)
}

#[cfg(test)]
mod tests {
    use super::*;

    const TUNING: Tuning = Tuning {
        lookahead_s: 5.0,
        turn_bank_deg: 30.0,
        sharp_turn_bank_deg: 30.0,
        teardrop_bank_deg: 30.0,
        heading_gain: 5000.0,
        descent_rate_mps: 3.0,
        sink_limit_mps: 5.0,
        climb_limit_mps: 5.0,
        min_alt_m: 30.0,
    };

    fn at(lat: f64, lon: f64) -> Nav {
        Nav {
            position: Point { lat, lon },
            ground: Velocity::towards(0.0, 15.0), // north
            wind: Velocity::CALM,
            alt_m: 50.0,
        }
    }

    /// One waypoint 1113 m north of the start point, at 80 m.
    fn north_plan() -> Vec<Waypoint> {
        vec![Waypoint {
            point: Point {
                lat: 49.01,
                lon: 16.0,
            },
            alt_m: Some(80.0),
            speed_mps: None,
        }]
    }

    #[test]
    fn predictions_fly_at_cruise_where_the_mission_sets_no_speed() {
        let mut fms = Fms::new(TUNING);
        fms.set_plan(north_plan());
        let start = at(49.0, 16.0); // 15 m/s
        assert_eq!(fms.predict(start), None, "nothing to predict in standby");
        fms.engage(Some(start));
        // Until the cruise airspeed is known, the current one.
        let time = fms.predict(start).unwrap().time_s;
        assert!((time - 1113.2 / 15.0).abs() < 0.1, "{time} s");
        fms.set_cruise_airspeed(Some(22.0));
        let time = fms.predict(start).unwrap().time_s;
        assert!((time - 1113.2 / 22.0).abs() < 0.1, "{time} s");
        // Measured: the plane is faster through the air than ArduPlane's airspeed says.
        fms.set_airspeed_ratio(1.05);
        let time = fms.predict(start).unwrap().time_s;
        assert!((time - 1113.2 / (22.0 * 1.05)).abs() < 0.1, "{time} s");
        fms.set_airspeed_ratio(1.0);
        // A mission speed wins.
        let mut plan = north_plan();
        plan[0].speed_mps = Some(18.0);
        fms.set_plan(plan);
        fms.engage(Some(start));
        let time = fms.predict(start).unwrap().time_s;
        assert!((time - 1113.2 / 18.0).abs() < 0.1, "{time} s");
    }

    /// A waypoint `dist_m` north of 49° N, 16° E.
    fn north(dist_m: f64, alt_m: Option<f64>) -> Waypoint {
        let home = Point {
            lat: 49.0,
            lon: 16.0,
        };
        Waypoint {
            point: lnav::destination(home, 0.0, dist_m),
            alt_m,
            speed_mps: None,
        }
    }

    /// The misses predicted on engaging `plan` at 49° N, 16° E at `alt_m`, flying north at
    /// 22 m/s through the air (the cruise airspeed) in `wind`.
    fn misses(plan: Vec<Waypoint>, alt_m: f64, wind: Velocity) -> Vec<AltitudeMiss> {
        let mut fms = Fms::new(Tuning::default());
        fms.set_cruise_airspeed(Some(22.0));
        fms.set_plan(plan);
        let air = Velocity::towards(0.0, 22.0);
        let nav = Nav {
            position: Point {
                lat: 49.0,
                lon: 16.0,
            },
            ground: Velocity {
                north_mps: air.north_mps + wind.north_mps,
                east_mps: air.east_mps + wind.east_mps,
            },
            wind,
            alt_m,
        };
        fms.engage(Some(nav));
        fms.altitude_misses(nav)
    }

    #[test]
    fn a_descent_steeper_than_the_sink_limit_is_a_miss() {
        // 140 m in 400 m at 22 m/s: 18 s, 7.7 m/s.
        let plan = vec![north(1000.0, Some(200.0)), north(1400.0, Some(60.0))];
        let m = misses(plan, 200.0, Velocity::CALM);
        assert_eq!(m.len(), 1, "{m:?}");
        assert_eq!((m[0].wp, m[0].due_m), (2, 60.0));
        assert!(m[0].predicted_m > 100.0, "{m:?}");
    }

    #[test]
    fn climbs_and_descents_within_the_limits_are_not() {
        // Down 140 m in 1000 m (3.1 m/s), then up 90 m in 1000 m.
        let plan = vec![
            north(1000.0, Some(200.0)),
            north(2000.0, Some(60.0)),
            north(3000.0, Some(150.0)),
        ];
        assert_eq!(misses(plan, 200.0, Velocity::CALM), []);
    }

    #[test]
    fn a_climb_steeper_than_the_climb_limit_is_a_miss() {
        // Up 150 m in 500 m: 23 s at 22 m/s, 6.6 m/s.
        let plan = vec![north(1000.0, Some(50.0)), north(1500.0, Some(200.0))];
        let m = misses(plan, 50.0, Velocity::CALM);
        assert_eq!(m.len(), 1, "{m:?}");
        assert!(m[0].predicted_m < 185.0, "{m:?}");
    }

    #[test]
    fn a_tailwind_makes_a_descent_steeper() {
        // 100 m in 400 m: 11 m high calm, 34 m with 8 m/s behind (30 m/s over the ground).
        let plan = vec![north(1000.0, Some(150.0)), north(1400.0, Some(50.0))];
        assert_eq!(misses(plan.clone(), 150.0, Velocity::CALM), []);
        let tail = Velocity::wind_from(180.0, 8.0);
        assert_eq!(misses(plan, 150.0, tail).len(), 1);
    }

    #[test]
    fn altitudes_below_the_minimum_count_as_the_minimum() {
        // Down to 10 m is down to 30 m, as VNAV commands: reached.
        let plan = vec![north(1000.0, Some(60.0)), north(2000.0, Some(10.0))];
        assert_eq!(misses(plan, 60.0, Velocity::CALM), []);
    }

    #[test]
    fn no_plan_stays_in_standby() {
        let mut fms = Fms::new(TUNING);
        assert_eq!(fms.engage(Some(at(49.0, 16.0))), Engage::NoWaypoints);
        assert!(matches!(fms.phase(), Phase::Standby));
        assert!(fms.update(at(49.0, 16.0), true).is_none());
    }

    #[test]
    fn engage_starts_then_resumes() {
        let mut fms = Fms::new(TUNING);
        assert!(fms.set_plan(north_plan()));
        assert_eq!(fms.engage(None), Engage::NoPosition);
        // Already flying towards waypoint 1: no entry turn.
        assert_eq!(
            fms.engage(Some(at(49.0, 16.0))),
            Engage::Started {
                legs: 1,
                entry_turn_deg: None
            }
        );
        assert_eq!(
            fms.engage(Some(at(49.005, 16.0))),
            Engage::Resumed { leg: 1, legs: 1 }
        );
    }

    #[test]
    fn same_plan_keeps_route_new_plan_resets() {
        let mut fms = Fms::new(TUNING);
        fms.set_plan(north_plan());
        fms.engage(Some(at(49.0, 16.0)));
        assert!(!fms.set_plan(north_plan()));
        assert!(matches!(fms.phase(), Phase::Enroute { .. }));
        assert!(fms.set_plan(vec![]));
        assert!(matches!(fms.phase(), Phase::Standby));
    }

    #[test]
    fn holds_after_last_waypoint_and_restarts_on_engage() {
        let mut fms = Fms::new(TUNING);
        fms.set_plan(north_plan());
        fms.engage(Some(at(49.0, 16.0)));
        assert!(fms.update(at(49.005, 16.0), true).is_some());
        assert!(matches!(fms.phase(), Phase::Enroute { .. }));

        // Just past the waypoint, heading north: the hold is a right turn, so steer east of north.
        let out = fms.update(at(49.0101, 16.0), true).unwrap();
        let g = out.lateral;
        assert_eq!(out.vertical.alt_m, 80.0); // holds at the last waypoint's altitude
        let Phase::Hold { orbit, .. } = fms.phase() else {
            panic!("expected Hold");
        };
        assert!(orbit.clockwise);
        assert!(g.course_deg > 0.0 && g.course_deg < 90.0);
        // It stays there.
        assert!(fms.update(at(49.0101, 16.0), true).is_some());
        assert!(matches!(fms.phase(), Phase::Hold { .. }));

        // The waypoint is 11 m behind: too close to turn onto, so the leg starts here.
        assert_eq!(
            fms.engage(Some(at(49.0101, 16.0))),
            Engage::Started {
                legs: 1,
                entry_turn_deg: None
            }
        );
    }

    #[test]
    fn flying_away_starts_with_a_turn_onto_the_direct_leg() {
        let mut fms = Fms::new(TUNING);
        fms.set_plan(north_plan());
        let southbound = Nav {
            ground: Velocity::towards(180.0, 15.0),
            ..at(49.0, 16.0)
        };
        let Engage::Started {
            entry_turn_deg: Some(turn),
            ..
        } = fms.engage(Some(southbound))
        else {
            panic!("expected an entry turn");
        };
        // Waypoint 1 is straight behind: a U-turn, a little more than 180° (either way round).
        assert!(turn.abs() > 180.0 && turn.abs() < 185.0, "{turn}");
        let Phase::Enroute { route, .. } = fms.phase() else {
            panic!("expected Enroute");
        };
        assert!(route.is_turning());
        // It turns: the course is well off the southbound track.
        let g = fms.update(southbound, true).unwrap().lateral;
        assert!(
            lnav::course_change_deg(180.0, g.course_deg).abs() > 20.0,
            "{}",
            g.course_deg
        );
    }

    #[test]
    fn enroute_climbs_to_waypoint_altitude() {
        let mut fms = Fms::new(TUNING);
        fms.set_plan(north_plan());
        fms.engage(Some(at(49.0, 16.0)));
        let out = fms.update(at(49.002, 16.0), true).unwrap();
        assert_eq!(out.vertical.mode, vnav::Mode::Climb);
        assert_eq!(out.vertical.alt_m, 80.0);
    }

    #[test]
    fn watching_does_not_move_on() {
        let mut fms = Fms::new(TUNING);
        fms.set_plan(north_plan());
        fms.engage(Some(at(49.0, 16.0)));
        fms.update(at(49.0101, 16.0), false);
        assert!(matches!(fms.phase(), Phase::Enroute { .. }));
    }
}
