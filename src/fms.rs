//! The FMS's flight phases: what it is doing, and when it moves on. Pure logic: no MAVLink.
//!
//! ```text
//!   Standby --engage, plan has waypoints--> Enroute --last waypoint passed--> Hold
//!      ^                                   |  ^                                |
//!      +--------- plan changed ------------+  +---- engage (same plan) --------+
//! ```
//! Engaging means the pilot selected GUIDED. Changing the plan returns to Standby, and the next
//! engage starts the new plan. While the pilot has control, nothing moves on.

use crate::lnav::{self, Guidance, Orbit, Point, Velocity};
use crate::route::{Route, Tuning};

/// The aircraft's state, as measured.
#[derive(Debug, Clone, Copy)]
pub struct Nav {
    pub position: Point,
    /// Velocity over the ground.
    pub ground: Velocity,
    /// The air's velocity, `Velocity::CALM` if unknown.
    pub wind: Velocity,
}

/// An `enum` whose variants carry data, unlike Python's `Enum`: each phase holds exactly what it
/// needs, and there is no route to misuse while in `Standby`.
pub enum Phase {
    /// Nothing to fly yet.
    Standby,
    /// Flying the route.
    Enroute(Route),
    /// Route complete: circling right-hand, tangent to the last leg at the last waypoint.
    Hold(Orbit),
}

impl Phase {
    pub fn name(&self) -> &'static str {
        match self {
            Phase::Standby => "STANDBY",
            Phase::Enroute(_) => "ENROUTE",
            Phase::Hold(_) => "HOLD",
        }
    }
}

/// What happened when the pilot handed control to the FMS.
#[derive(Debug, PartialEq)]
pub enum Engage {
    /// A new route: direct from the aircraft to waypoint 1, then the plan.
    Started {
        legs: usize,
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
    plan: Vec<Point>,
    tuning: Tuning,
}

impl Fms {
    pub fn new(tuning: Tuning) -> Self {
        Fms {
            phase: Phase::Standby,
            plan: Vec::new(),
            tuning,
        }
    }

    pub fn phase(&self) -> &Phase {
        &self.phase
    }

    /// A plan from the aircraft's mission. If it differs from the current one, the FMS goes back
    /// to `Standby` and starts it at the next engage. Returns whether it changed.
    pub fn set_plan(&mut self, plan: Vec<Point>) -> bool {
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
        if let Phase::Enroute(route) = &mut self.phase {
            route.resume();
            return Engage::Resumed {
                leg: route.leg_number(),
                legs: route.leg_count(),
            };
        }
        let Some(nav) = nav else {
            return Engage::NoPosition;
        };
        // `once` + `chain` builds [position, plan...] without changing `plan`, like
        // `[position] + plan` in Python.
        let waypoints = std::iter::once(nav.position)
            .chain(self.plan.iter().copied())
            .collect();
        match Route::new(waypoints, self.tuning) {
            Some(route) => {
                let legs = route.leg_count();
                self.phase = Phase::Enroute(route);
                Engage::Started { legs }
            }
            None => Engage::NoWaypoints,
        }
    }

    /// Guidance for this cycle, `None` if there is nothing to fly. Moves through the route and
    /// into `Hold` only while `in_control`; otherwise it shows what it would command.
    pub fn update(&mut self, nav: Nav, in_control: bool) -> Option<Guidance> {
        match &mut self.phase {
            Phase::Standby => None,
            Phase::Hold(orbit) => Some(guide_orbit(*orbit, nav, &self.tuning)),
            Phase::Enroute(route) if !in_control => route.preview(nav.position, nav.ground),
            Phase::Enroute(route) => {
                if let Some(g) = route.update(nav.position, nav.ground, nav.wind) {
                    return Some(g);
                }
                let orbit = hold_after(route.last_leg(), nav, &self.tuning);
                // `route` is not used after this, so the borrow of `self.phase` has ended and
                // the phase can be replaced.
                self.phase = Phase::Hold(orbit);
                Some(guide_orbit(orbit, nav, &self.tuning))
            }
        }
    }
}

/// A right-hand orbit that touches `last` at its end, so the aircraft rolls straight into it.
/// Its radius is planned for full tailwind, like the route's turns.
fn hold_after(last: lnav::Leg, nav: Nav, tuning: &Tuning) -> Orbit {
    let airspeed = (nav.ground - nav.wind).speed_mps();
    let radius_m = lnav::turn_radius_m(airspeed + nav.wind.speed_mps(), tuning.turn_bank_deg);
    Orbit {
        center: lnav::destination(last.to, last.track_deg() + 90.0, radius_m),
        radius_m,
        clockwise: true,
    }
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
        heading_gain: 5000.0,
    };

    fn at(lat: f64, lon: f64) -> Nav {
        Nav {
            position: Point { lat, lon },
            ground: Velocity::towards(0.0, 15.0), // north
            wind: Velocity::CALM,
        }
    }

    /// One waypoint 1113 m north of the start point.
    fn north_plan() -> Vec<Point> {
        vec![Point {
            lat: 49.01,
            lon: 16.0,
        }]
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
        assert_eq!(
            fms.engage(Some(at(49.0, 16.0))),
            Engage::Started { legs: 1 }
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
        assert!(matches!(fms.phase(), Phase::Enroute(_)));
        assert!(fms.set_plan(vec![]));
        assert!(matches!(fms.phase(), Phase::Standby));
    }

    #[test]
    fn holds_after_last_waypoint_and_restarts_on_engage() {
        let mut fms = Fms::new(TUNING);
        fms.set_plan(north_plan());
        fms.engage(Some(at(49.0, 16.0)));
        assert!(fms.update(at(49.005, 16.0), true).is_some());
        assert!(matches!(fms.phase(), Phase::Enroute(_)));

        // Just past the waypoint, heading north: the hold is a right turn, so steer east of north.
        let g = fms.update(at(49.0101, 16.0), true).unwrap();
        let Phase::Hold(orbit) = fms.phase() else {
            panic!("expected Hold");
        };
        assert!(orbit.clockwise);
        assert!(g.course_deg > 0.0 && g.course_deg < 90.0);
        // It stays there.
        assert!(fms.update(at(49.0101, 16.0), true).is_some());
        assert!(matches!(fms.phase(), Phase::Hold(_)));

        assert_eq!(
            fms.engage(Some(at(49.0101, 16.0))),
            Engage::Started { legs: 1 }
        );
    }

    #[test]
    fn watching_does_not_move_on() {
        let mut fms = Fms::new(TUNING);
        fms.set_plan(north_plan());
        fms.engage(Some(at(49.0, 16.0)));
        fms.update(at(49.0101, 16.0), false);
        assert!(matches!(fms.phase(), Phase::Enroute(_)));
    }
}
