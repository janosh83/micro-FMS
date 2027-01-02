//! Web CDU: a read-only page showing the route, the aircraft, the active modes and an event log.
//!
//! This is the only async code. It runs a `tokio` runtime in a thread of its own; the rest of
//! the FMS stays synchronous. The control loop publishes a `Snapshot` twice a second through a
//! `tokio::sync::watch` channel, which ordinary code can write to and which keeps only the
//! latest value; the handlers read that copy. The page gets each snapshot pushed to it as a
//! server-sent event (`/api/events`): one HTTP response that stays open, a `data:` line per
//! update. Nothing the browser sends can reach the aircraft.
//!
//! If the server cannot start (say, the port is taken) it says so, and the FMS flies on.

use crate::fms::{Fms, Nav, Phase};
use crate::lnav::{self, Arc, Guidance, Orbit, Point, Velocity};
use crate::predict::{Prediction, VerticalKind};
use crate::route::Segment;
use crate::vnav;
use axum::Router;
use axum::extract::State;
use axum::response::sse::{Event, KeepAlive, Sse};
use axum::response::{Html, Json};
use axum::routing::get;
use serde::Serialize;
use std::convert::Infallible;
use std::thread;
use tokio::sync::watch;
use tokio_stream::wrappers::WatchStream;
use tokio_stream::{Stream, StreamExt};

/// Everything the page shows, as the control loop last saw it. These are view types of their
/// own, so the JSON format does not change whenever the navigation types do. `Serialize` is the
/// mirror of `Deserialize` in `config.rs`: serde writes the code that turns it into JSON.
#[derive(Debug, Clone, Default, Serialize)]
pub struct Snapshot {
    /// False until the aircraft has been found.
    pub connected: bool,
    pub guided: bool,
    pub phase: String,
    pub aircraft: Option<Aircraft>,
    pub wind: Option<Wind>,
    pub lateral: Option<Lateral>,
    pub vertical: Option<Vertical>,
    /// The airspeed commanded, `None` when none is (ArduPlane flies its cruise airspeed).
    pub airspeed_cmd_mps: Option<f64>,
    /// The mission's waypoints.
    pub plan: Vec<Fix>,
    pub route: Option<RouteView>,
    pub hold: Option<Circle>,
    /// Distance and time to go, while enroute with a position.
    pub prediction: Option<PredictionView>,
    /// The battery, enroute and in the hold; `None` until `BATTERY_STATUS` says.
    pub battery: Option<BatteryView>,
    /// The latest notable events, oldest first.
    pub log: Vec<LogEntry>,
}

/// One line of the event log.
#[derive(Debug, Clone, Serialize)]
pub struct LogEntry {
    /// Counts up from 0 while the FMS runs.
    pub seq: u64,
    /// Wall-clock time in milliseconds since 1970, for the browser to show in local time.
    pub unix_ms: u64,
    pub text: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct LatLon {
    pub lat: f64,
    pub lon: f64,
}

#[derive(Debug, Clone, Copy, Serialize)]
pub struct Fix {
    pub lat: f64,
    pub lon: f64,
    pub alt_m: Option<f64>,
    /// Airspeed on the leg to it, from the mission.
    pub speed_mps: Option<f64>,
}

#[derive(Debug, Clone, Copy, Serialize)]
pub struct Aircraft {
    pub lat: f64,
    pub lon: f64,
    pub alt_m: f64,
    pub track_deg: f64,
    pub groundspeed_mps: f64,
    /// Seconds since the position arrived.
    pub age_s: f64,
}

#[derive(Debug, Clone, Copy, Serialize)]
pub struct Wind {
    /// The direction it blows from, as pilots and ArduPilot give it.
    pub from_deg: f64,
    pub speed_mps: f64,
}

#[derive(Debug, Clone, Copy, Serialize)]
pub struct Lateral {
    pub cross_track_m: f64,
    pub remaining_m: f64,
    pub course_deg: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct Vertical {
    pub mode: String,
    pub target_alt_m: f64,
}

/// Distance and time to each waypoint ahead and to the end of the route.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct PredictionView {
    /// The waypoints not yet passed, in order.
    pub waypoints: Vec<WaypointEta>,
    pub distance_m: f64,
    pub time_s: f64,
    /// Tops of climb and descent ahead, for the map.
    pub vertical: Vec<VerticalMarker>,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct WaypointEta {
    /// The waypoint's number in the plan, from 1, as the page shows it.
    pub wp: usize,
    /// To where the aircraft is abeam it, along the path.
    pub distance_m: f64,
    pub time_s: f64,
    /// Predicted altitude where the waypoint's is due.
    pub alt_m: Option<f64>,
    /// Missed by more than the margin the FMS warns at (`fms::ALTITUDE_MISS_M`).
    pub alt_miss: bool,
    /// Charge used by then, mAh.
    pub used_mah: Option<f64>,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct BatteryView {
    pub used_mah: f64,
    pub capacity_mah: Option<f64>,
    /// The current the predictions use, and whether it is measured or still the setting.
    pub current_a: f64,
    pub current_measured: bool,
    /// Charge left at the end of the route, if enroute and the capacity is known.
    pub left_at_end_mah: Option<f64>,
    /// After the route and the way home (`predict::Reserve`), if home and the capacity are
    /// known.
    pub at_home_mah: Option<f64>,
    pub reserve_mah: Option<f64>,
    /// How long the hold may last (in the hold: how much longer); negative when short.
    pub hold_s: Option<f64>,
    pub short: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct VerticalMarker {
    /// "T/C" (top of climb) or "T/D" (top of descent).
    pub label: &'static str,
    pub at: LatLon,
    pub alt_m: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct RouteView {
    /// Start of the direct leg, then the plan's waypoints.
    pub points: Vec<LatLon>,
    /// Index in `points` where the active leg starts.
    pub active_leg: usize,
    /// What is left of the turn being flown onto the active leg, in order.
    pub turn: Vec<TurnPart>,
    /// The turn from the active leg onto the next, as planned now; empty while turning.
    pub turn_ahead: Vec<TurnPart>,
}

/// A piece of a turn: one arc for a fly-by, arc, line and arc for a teardrop. `tag = "kind"`
/// puts the variant's name into the object, so the page gets `{"kind": "arc", "center": ...}`
/// or `{"kind": "line", "from": ..., "to": ...}`.
#[derive(Debug, Clone, Copy, Serialize)]
#[serde(tag = "kind", rename_all = "lowercase")]
pub enum TurnPart {
    Arc(ArcView),
    Line(LineView),
}

#[derive(Debug, Clone, Copy, Serialize)]
pub struct LineView {
    pub from: LatLon,
    pub to: LatLon,
}

/// An arc as the page draws it: bearings clockwise from north, as seen from the centre.
#[derive(Debug, Clone, Copy, Serialize)]
pub struct ArcView {
    pub center: LatLon,
    pub radius_m: f64,
    pub start_bearing_deg: f64,
    /// Positive = clockwise (right turn).
    pub sweep_deg: f64,
}

#[derive(Debug, Clone, Copy, Serialize)]
pub struct Circle {
    pub center: LatLon,
    pub radius_m: f64,
    pub clockwise: bool,
}

/// `From` conversions, like the ones for errors in `config.rs`: `point.into()` gives a `LatLon`.
impl From<Point> for LatLon {
    fn from(p: Point) -> Self {
        LatLon {
            lat: p.lat,
            lon: p.lon,
        }
    }
}

impl From<Arc> for ArcView {
    fn from(a: Arc) -> Self {
        ArcView {
            center: a.center.into(),
            radius_m: a.radius_m,
            start_bearing_deg: a.start_bearing_deg,
            sweep_deg: a.sweep_deg,
        }
    }
}

impl From<&Segment> for TurnPart {
    fn from(s: &Segment) -> Self {
        match *s {
            Segment::Arc(a) => TurnPart::Arc(a.into()),
            Segment::Line(leg) => TurnPart::Line(LineView {
                from: leg.from.into(),
                to: leg.to.into(),
            }),
        }
    }
}

impl From<Orbit> for Circle {
    fn from(o: Orbit) -> Self {
        Circle {
            center: o.center.into(),
            radius_m: o.radius_m,
            clockwise: o.clockwise,
        }
    }
}

impl PredictionView {
    /// `missed`: the numbers of the waypoints whose altitude is missed (`Fms::misses_in`).
    fn new(p: &Prediction, missed: &[usize]) -> Self {
        PredictionView {
            waypoints: p
                .waypoints
                .iter()
                .map(|w| WaypointEta {
                    // The route's point k is the plan's waypoint k, counted from 1: the route
                    // starts with the start of the direct leg.
                    wp: w.index,
                    distance_m: w.distance_m,
                    time_s: w.time_s,
                    alt_m: w.alt_m,
                    alt_miss: missed.contains(&w.index),
                    used_mah: w.used_mah,
                })
                .collect(),
            distance_m: p.distance_m,
            time_s: p.time_s,
            vertical: p
                .vertical
                .iter()
                .map(|v| VerticalMarker {
                    label: match v.kind {
                        VerticalKind::TopOfClimb => "T/C",
                        VerticalKind::TopOfDescent => "T/D",
                    },
                    at: v.position.into(),
                    alt_m: v.alt_m,
                })
                .collect(),
        }
    }
}

impl From<Guidance> for Lateral {
    fn from(g: Guidance) -> Self {
        Lateral {
            cross_track_m: g.cross_track_m,
            remaining_m: g.remaining_m,
            course_deg: g.course_deg,
        }
    }
}

impl From<vnav::Target> for Vertical {
    fn from(t: vnav::Target) -> Self {
        Vertical {
            mode: format!("{:?}", t.mode).to_uppercase(),
            target_alt_m: t.alt_m,
        }
    }
}

impl Wind {
    pub fn from_velocity(wind: Velocity) -> Self {
        Wind {
            from_deg: lnav::wrap_360(wind.track_deg() + 180.0),
            speed_mps: wind.speed_mps(),
        }
    }
}

impl Snapshot {
    /// The plan, route and hold as the FMS has them; the caller fills in the rest. `nav`, the
    /// latest position, plans the turn ahead; without it none is shown.
    pub fn of_fms(fms: &Fms, phase_label: String, nav: Option<Nav>) -> Self {
        let plan = fms
            .plan()
            .iter()
            .map(|wp| Fix {
                lat: wp.point.lat,
                lon: wp.point.lon,
                alt_m: wp.alt_m,
                speed_mps: wp.speed_mps,
            })
            .collect();
        let (route, hold) = match fms.phase() {
            Phase::Standby => (None, None),
            Phase::Enroute { route, .. } => (
                Some(RouteView {
                    points: route.points().iter().map(|&p| p.into()).collect(),
                    active_leg: route.active_leg(),
                    turn: route.turn().iter().map(TurnPart::from).collect(),
                    turn_ahead: nav.map_or(Vec::new(), |n| {
                        let ahead = route.turn_ahead(n.ground, n.wind);
                        ahead.iter().map(TurnPart::from).collect()
                    }),
                }),
                None,
            ),
            Phase::Hold { orbit, .. } => (None, Some((*orbit).into())),
        };
        // `and_then` chains two steps that may each give `None`: no position, or nothing to
        // predict (not enroute).
        let predicted = nav.and_then(|n| fms.predict(n));
        // From the prediction enroute; in the hold there is none, `Fms::reserve` works from now.
        let reserve = match &predicted {
            Some(p) => p.reserve(),
            None => nav.and_then(|n| fms.reserve(n)),
        };
        let battery = fms.energy().map(|e| BatteryView {
            used_mah: e.used_mah,
            capacity_mah: e.capacity_mah,
            current_a: e.current_a,
            current_measured: e.measured,
            left_at_end_mah: predicted.as_ref().and_then(|p| p.left_mah()),
            at_home_mah: reserve.map(|r| r.at_home_mah),
            reserve_mah: reserve.map(|r| r.reserve_mah),
            hold_s: reserve.map(|r| r.hold_s),
            short: reserve.is_some_and(|r| r.is_short()),
        });
        let prediction = predicted.map(|p| {
            let missed: Vec<usize> = fms.misses_in(&p).iter().map(|m| m.wp).collect();
            PredictionView::new(&p, &missed)
        });
        Snapshot {
            connected: true,
            phase: phase_label,
            plan,
            route,
            hold,
            prediction,
            battery,
            ..Snapshot::default()
        }
    }
}

/// Starts the web CDU in a thread of its own. Returns at once.
pub fn start(address: String, snapshots: watch::Receiver<Snapshot>) {
    let spawned = thread::Builder::new()
        .name("web".to_string())
        .spawn(move || {
            if let Err(e) = serve(&address, snapshots) {
                println!("Web CDU stopped ({address}): {e}. The FMS carries on without it.");
            }
        });
    if let Err(e) = spawned {
        println!("Web CDU not started: {e}");
    }
}

/// Runs the server until it fails. `block_on` is the bridge from ordinary code into async: it
/// runs the `async` block to completion on this thread, like `asyncio.run()` in Python.
fn serve(address: &str, snapshots: watch::Receiver<Snapshot>) -> std::io::Result<()> {
    let runtime = tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .build()?;
    runtime.block_on(async {
        // `.await` pauses here until the socket is bound, letting other tasks run meanwhile.
        let listener = tokio::net::TcpListener::bind(address).await?;
        println!("Web CDU on http://{address}");
        let app = Router::new()
            .route("/", get(page))
            .route("/api/state", get(state))
            .route("/api/events", get(events))
            .with_state(snapshots);
        axum::serve(listener, app).await
    })
}

/// The page itself is compiled into the program, so the Pi needs no files beside it.
async fn page() -> Html<&'static str> {
    Html(include_str!("cdu.html"))
}

/// An `async fn` is a function whose body can pause at `.await`; axum calls it for each request.
/// `State(snapshots)` is a pattern: axum hands over the receiver given to `with_state`.
async fn state(State(snapshots): State<watch::Receiver<Snapshot>>) -> Json<Snapshot> {
    Json(snapshots.borrow().clone())
}

/// Server-sent events: the current snapshot at once, then each new one. Each browser gets its own
/// copy of the receiver; one that falls behind skips to the latest snapshot rather than queue up.
/// `KeepAlive` sends a comment now and then, so idle proxies do not close the connection.
async fn events(
    State(snapshots): State<watch::Receiver<Snapshot>>,
) -> Sse<impl Stream<Item = Result<Event, Infallible>>> {
    Sse::new(snapshot_events(snapshots)).keep_alive(KeepAlive::default())
}

/// A `Stream` is the async cousin of an iterator, like an async generator in Python: each item
/// arrives when it is ready. `impl Stream` hides the exact type, which is long and unnamed.
fn snapshot_events(
    snapshots: watch::Receiver<Snapshot>,
) -> impl Stream<Item = Result<Event, Infallible>> {
    WatchStream::new(snapshots).map(|snapshot| {
        // Serializing our own types cannot really fail; if it ever does, the page is told so.
        Ok(Event::default()
            .json_data(&snapshot)
            .unwrap_or_else(|e| Event::default().event("error").data(e.to_string())))
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::predict::Energy;
    use crate::route::{Tuning, Waypoint};

    #[test]
    fn wind_is_shown_as_where_it_blows_from() {
        let w = Wind::from_velocity(Velocity::wind_from(300.0, 7.0));
        assert!((w.from_deg - 300.0).abs() < 1e-9);
        assert!((w.speed_mps - 7.0).abs() < 1e-9);
    }

    #[test]
    fn snapshot_shows_the_route_once_started() {
        let mut fms = Fms::new(Tuning::default());
        let wp = |lat| Waypoint {
            point: Point { lat, lon: 16.0 },
            alt_m: Some(80.0),
            speed_mps: None,
        };
        fms.set_plan(vec![wp(49.01), wp(49.02)]);
        let s = Snapshot::of_fms(&fms, "STANDBY".to_string(), None);
        assert_eq!(s.plan.len(), 2);
        assert!(s.route.is_none());

        let nav = crate::fms::Nav {
            position: Point {
                lat: 49.0,
                lon: 16.0,
            },
            ground: Velocity::towards(0.0, 20.0),
            wind: Velocity::CALM,
            alt_m: 50.0,
        };
        fms.engage(Some(nav));
        let snapshot = Snapshot::of_fms(&fms, "ENROUTE".to_string(), Some(nav));
        // Both waypoints ahead, numbered as in the plan; the last one ends the route.
        let p = snapshot.prediction.unwrap();
        let numbers: Vec<usize> = p.waypoints.iter().map(|w| w.wp).collect();
        assert_eq!(numbers, [1, 2]);
        assert_eq!(p.waypoints[1].time_s, p.time_s);
        // 2226 m north at 20 m/s (no cruise airspeed known: the current one).
        assert!((p.time_s - 2226.4 / 20.0).abs() < 0.5, "{} s", p.time_s);
        assert!(
            Snapshot::of_fms(&fms, "ENROUTE".to_string(), None)
                .prediction
                .is_none()
        );
        let route = snapshot.route.unwrap();
        // The start of the direct leg, then both waypoints.
        assert_eq!(route.points.len(), 3);
        assert_eq!(route.active_leg, 0);
        // Flying north straight at the first waypoint: no entry turn, and none after it, since
        // the last leg goes north too.
        assert!(route.turn.is_empty());
        assert_eq!(route.turn_ahead.len(), 1, "a fly-by of 0°, one arc");
    }

    #[test]
    fn snapshot_shows_missed_altitudes_and_tops_of_climb_and_descent() {
        let mut fms = Fms::new(Tuning::default());
        let wp = |lat, alt| Waypoint {
            point: Point { lat, lon: 16.0 },
            alt_m: Some(alt),
            speed_mps: None,
        };
        // 100 m up in 222 m (11 s at 20 m/s): missed. Then level, and down 90 m in 1113 m.
        fms.set_plan(vec![wp(49.002, 150.0), wp(49.03, 150.0), wp(49.04, 60.0)]);
        let nav = crate::fms::Nav {
            position: Point {
                lat: 49.0,
                lon: 16.0,
            },
            ground: Velocity::towards(0.0, 20.0),
            wind: Velocity::CALM,
            alt_m: 50.0,
        };
        fms.engage(Some(nav));
        let p = Snapshot::of_fms(&fms, "ENROUTE".to_string(), Some(nav))
            .prediction
            .unwrap();
        let missed: Vec<bool> = p.waypoints.iter().map(|w| w.alt_miss).collect();
        assert_eq!(missed, [true, false, false]);
        assert!(p.waypoints[0].alt_m.unwrap() < 135.0);
        let labels: Vec<&str> = p.vertical.iter().map(|v| v.label).collect();
        assert_eq!(labels, ["T/C", "T/D"]);
        // The climb ends after WP1, the descent starts before WP3: 90 m at 3 m/s and 20 m/s is
        // 600 m, 0.0054° of latitude.
        assert!(p.vertical[0].at.lat > 49.002 && p.vertical[0].at.lat < 49.03);
        assert!(
            (p.vertical[1].at.lat - (49.04 - 0.0054)).abs() < 0.0003,
            "{:?}",
            p.vertical[1]
        );
    }

    #[test]
    fn snapshot_shows_the_battery() {
        let mut fms = Fms::new(Tuning::default());
        let wp = |lat| Waypoint {
            point: Point { lat, lon: 16.0 },
            alt_m: Some(100.0),
            speed_mps: None,
        };
        // 2 × 2224 m north at 20 m/s (the current airspeed: no cruise known).
        fms.set_plan(vec![wp(49.02), wp(49.04)]);
        let start = Point {
            lat: 49.0,
            lon: 16.0,
        };
        let nav = crate::fms::Nav {
            position: start,
            ground: Velocity::towards(0.0, 20.0),
            wind: Velocity::CALM,
            alt_m: 100.0,
        };
        let snapshot = |fms: &Fms| Snapshot::of_fms(fms, "ENROUTE".to_string(), Some(nav));
        fms.engage(Some(nav));
        assert_eq!(snapshot(&fms).battery, None, "none before BATTERY_STATUS");
        fms.set_energy(Some(Energy {
            used_mah: 200.0,
            current_a: 10.0,
            measured: false,
            capacity_mah: Some(3000.0),
            reserve: 0.25,
        }));
        fms.set_home(Some(start));
        let s = snapshot(&fms);
        let b = s.battery.unwrap();
        // 4448 m at 20 m/s is 222 s: 618 mAh at 10 A; the way home as long again.
        assert!(
            (b.left_at_end_mah.unwrap() - (3000.0 - 200.0 - 618.0)).abs() < 3.0,
            "{b:?}"
        );
        assert!((b.at_home_mah.unwrap() - (3000.0 - 200.0 - 2.0 * 618.0)).abs() < 5.0);
        assert_eq!(b.reserve_mah, Some(750.0));
        assert!(!b.short && b.hold_s.unwrap() > 0.0 && !b.current_measured);
        let used: Vec<f64> = s
            .prediction
            .unwrap()
            .waypoints
            .iter()
            .map(|w| w.used_mah.unwrap())
            .collect();
        assert!(used[0] > 200.0 && used[1] > used[0], "{used:?}");
        // A smaller pack is short.
        fms.set_energy(Some(Energy {
            capacity_mah: Some(1500.0),
            ..fms.energy().unwrap()
        }));
        let b = snapshot(&fms).battery.unwrap();
        assert!(b.short && b.hold_s.unwrap() < 0.0, "{b:?}");
    }

    #[test]
    fn snapshot_shows_a_teardrop_ahead() {
        let mut fms = Fms::new(Tuning::default());
        let wp = |lat| Waypoint {
            point: Point { lat, lon: 16.0 },
            alt_m: Some(80.0),
            speed_mps: None,
        };
        // North to the first waypoint, then back south: a reversal.
        fms.set_plan(vec![wp(49.02), wp(49.01)]);
        let nav = crate::fms::Nav {
            position: Point {
                lat: 49.0,
                lon: 16.0,
            },
            ground: Velocity::towards(0.0, 20.0),
            wind: Velocity::CALM,
            alt_m: 50.0,
        };
        fms.engage(Some(nav));
        let route = Snapshot::of_fms(&fms, "ENROUTE".to_string(), Some(nav))
            .route
            .unwrap();
        let kinds: Vec<&str> = route
            .turn_ahead
            .iter()
            .map(|p| match p {
                TurnPart::Arc(_) => "arc",
                TurnPart::Line(_) => "line",
            })
            .collect();
        assert_eq!(kinds, ["arc", "line", "arc"]);
        // Without a position there is nothing to plan it for.
        let route = Snapshot::of_fms(&fms, "ENROUTE".to_string(), None)
            .route
            .unwrap();
        assert!(route.turn_ahead.is_empty());
    }

    #[test]
    fn events_send_the_current_snapshot_then_each_new_one() {
        let (tx, rx) = watch::channel(Snapshot::default());
        let runtime = tokio::runtime::Builder::new_current_thread()
            .enable_time()
            .build()
            .unwrap();
        runtime.block_on(async {
            // `Box::pin` gives the stream a fixed place in memory, which `next()` needs.
            let mut stream = Box::pin(snapshot_events(rx));
            assert!(stream.next().await.is_some(), "current snapshot first");
            tx.send_replace(Snapshot::default());
            let next = tokio::time::timeout(std::time::Duration::from_secs(1), stream.next());
            assert!(next.await.unwrap().is_some(), "then the new one");
        });
    }

    #[test]
    fn state_handler_returns_the_latest_snapshot() {
        let (tx, rx) = watch::channel(Snapshot::default());
        tx.send_replace(Snapshot {
            phase: "HOLD".to_string(),
            ..Snapshot::default()
        });
        // A handler is a future: it needs a runtime to run, even in a test.
        let runtime = tokio::runtime::Builder::new_current_thread()
            .build()
            .unwrap();
        let Json(s) = runtime.block_on(state(State(rx)));
        assert_eq!(s.phase, "HOLD");
    }
}
