//! The control loop (`Control`) against a fake aircraft, in `cargo test`: what `sim.rs` does for
//! `Fms`, one level up. Here the MAVLink side is real: modes from heartbeats, positions only after
//! a 3D fix, commands only in GUIDED, position timeouts, mission and parameter requests.
//!
//! `FakeLink` stands in for the connection and keeps what `Control` sends. `Rig` plays both the
//! aircraft and the FMS's other threads: it sends `Control` the messages the receiving thread
//! would (positions at 10 Hz, heartbeat, GPS and wind at 1 Hz), answers its requests as the
//! request thread would, and ticks it at 2 Hz as `run_control` does. The simulated plane
//! (`sim::Plane`) flies the last course and altitude commands it was sent, while in GUIDED.

use crate::config::Settings;
use crate::control::{Control, Event, Request};
use crate::guided::PLANE_MODE_GUIDED;
use crate::lnav::{self, GRAVITY, Point, Velocity};
use crate::mission::Plan;
use crate::params;
use crate::route::Waypoint;
use crate::sim::{Model, Plane, Targets};
use crate::web::Snapshot;
use mavlink::dialects::ardupilotmega::{
    BATTERY_STATUS_DATA, COMMAND_ACK_DATA, COMMAND_INT_DATA, GLOBAL_POSITION_INT_DATA,
    GPS_RAW_INT_DATA, GpsFixType, HEARTBEAT_DATA, MavCmd, MavMessage, MavResult, VFR_HUD_DATA,
    WIND_DATA,
};
use mavlink::error::{MessageReadError, MessageWriteError};
use mavlink::{MAVLinkMessageRaw, MavConnection, MavHeader, MavlinkVersion};
use std::io;
use std::sync::mpsc::{self, Receiver};
use std::sync::{Mutex, PoisonError};
use std::time::{Duration, Instant};
use tokio::sync::watch;

/// ArduPlane's `custom_mode` for RTL, a mode other than GUIDED.
const PLANE_MODE_RTL: u32 = 11;
/// The plane moves in steps of this; messages and ticks come on multiples of it.
const DT_S: f64 = 0.05;

/// A connection that sends nowhere and keeps what was sent. `Control` only sends; receiving is
/// the receiving thread's, played here by `Rig`.
#[derive(Default)]
pub struct FakeLink {
    /// `send` takes `&self`, so the list needs a lock to be changed through a shared reference
    /// (like `tlog::Logged`).
    sent: Mutex<Vec<(MavHeader, MavMessage)>>,
}

impl FakeLink {
    /// Takes what was sent since the last call.
    fn take(&self) -> Vec<(MavHeader, MavMessage)> {
        std::mem::take(&mut *self.sent.lock().unwrap_or_else(PoisonError::into_inner))
    }
}

impl MavConnection<MavMessage> for FakeLink {
    fn recv(&self) -> Result<(MavHeader, MavMessage), MessageReadError> {
        Err(MessageReadError::Io(io::ErrorKind::Unsupported.into()))
    }

    fn recv_raw(&self) -> Result<MAVLinkMessageRaw, MessageReadError> {
        Err(MessageReadError::Io(io::ErrorKind::Unsupported.into()))
    }

    fn try_recv(&self) -> Result<(MavHeader, MavMessage), MessageReadError> {
        self.recv()
    }

    fn send(&self, header: &MavHeader, data: &MavMessage) -> Result<usize, MessageWriteError> {
        let mut sent = self.sent.lock().unwrap_or_else(PoisonError::into_inner);
        sent.push((*header, data.clone()));
        Ok(0)
    }

    fn send_raw(&self, _data: &MAVLinkMessageRaw) -> Result<usize, MessageWriteError> {
        Ok(0)
    }

    fn set_protocol_version(&mut self, _version: MavlinkVersion) {}

    fn protocol_version(&self) -> MavlinkVersion {
        MavlinkVersion::V2
    }

    fn set_allow_recv_any_version(&mut self, _allow: bool) {}

    fn allow_recv_any_version(&self) -> bool {
        true
    }
}

/// One course or altitude command as ArduPlane would read it.
#[derive(Debug, Clone)]
struct Sent {
    t_s: f64,
    header: MavHeader,
    command: COMMAND_INT_DATA,
}

/// The aircraft and the FMS's other threads around one `Control`.
pub struct Rig {
    pub plane: Plane,
    pub model: Model,
    /// The mode ArduPlane is in, as its heartbeat says.
    pub guided: bool,
    pub gps_fix: GpsFixType,
    /// Whether positions are sent: false to cut them off.
    pub positions: bool,
    /// The mission stored in ArduPlane, as a download would bring it.
    pub mission: Vec<Waypoint>,
    /// Ask `Control` for these; answered with `mission` and these settings.
    pub params: params::Params,
    /// True per equivalent airspeed in the rig's air: `VFR_HUD` reports the plane's airspeed
    /// divided by it.
    pub airspeed_ratio: f64,
    /// The battery: A in level flight, plus this much per m/s of climb (less sinking, down to
    /// a tenth), and the charge used so far.
    pub cruise_current_a: f64,
    pub current_per_climb_a: f64,
    pub used_mah: f64,
    /// The altitude a second ago, for the climb rate.
    last_alt_m: f64,
    /// ArduPilot's home, as the mission's item 0 gives it: where the plane starts.
    pub home: Option<Point>,
    requests: Receiver<Request>,
    web: watch::Receiver<Snapshot>,
    start: Instant,
    t_s: f64,
    steps: u64,
    /// ArduPlane's current targets: set by commands in GUIDED, cleared by any mode change.
    targets: Option<Targets>,
    /// Every course and altitude command `Control` sent.
    sent: Vec<Sent>,
}

/// The aircraft's header, as ArduPlane (system 1, component 1) sends.
const AIRCRAFT: MavHeader = MavHeader {
    system_id: 1,
    component_id: 1,
    sequence: 0,
};

/// A `Control` on `link` and a rig for it: the plane at `plane`, not in GUIDED, GPS fixed.
/// `Control` borrows `link`, so the link is made by the caller and outlives both.
pub fn rig(link: &FakeLink, plane: Plane, mission: Vec<Waypoint>) -> (Control<'_, FakeLink>, Rig) {
    let (requests_tx, requests) = mpsc::channel();
    let (web_tx, web) = watch::channel(Snapshot::default());
    let me = MavHeader {
        system_id: 1,
        component_id: crate::link::FMS_COMPONENT,
        sequence: 0,
    };
    let control = Control::new(link, me, 1, Settings::default(), requests_tx, web_tx);
    // Read before `plane` moves into the rig.
    let last_alt_m = plane.alt_m;
    let home = Some(plane.position);
    let rig = Rig {
        plane,
        model: Model::default(),
        guided: false,
        gps_fix: GpsFixType::GPS_FIX_TYPE_3D_FIX,
        positions: true,
        mission,
        params: safe_params(),
        airspeed_ratio: 1.0,
        cruise_current_a: 12.0,
        current_per_climb_a: 4.0,
        used_mah: 0.0,
        last_alt_m,
        home,
        requests,
        web,
        start: Instant::now(),
        t_s: 0.0,
        steps: 0,
        targets: None,
        sent: Vec::new(),
    };
    (control, rig)
}

/// Settings with nothing to warn about.
fn safe_params() -> params::Params {
    params::Params {
        failsafe: params::Failsafe {
            long_action: Some(1),
            gcs_enable: Some(1),
            rc_failsafe: Some(1),
            gcs_sysid: Some(255),
            gcs_sysid_high: Some(0),
        },
        guided: params::Guided {
            guided_p: params::Lookup::Value(5000.0),
            sink_max_mps: Some(5.0),
            climb_max_mps: Some(5.0),
            roll_limit_deg: Some(45.0),
        },
        airspeed: params::Airspeed {
            cruise_mps: Some(22.0),
            min_mps: Some(10.0),
            max_mps: Some(30.0),
        },
        battery: params::Battery {
            monitor: Some(4),
            capacity_mah: Some(5000.0),
        },
    }
}

impl Rig {
    fn now(&self) -> Instant {
        self.start + Duration::from_secs_f64(self.t_s)
    }

    fn event(&self, control: &mut Control<FakeLink>, message: MavMessage) {
        control
            .handle(Event::Message(AIRCRAFT, message), self.now())
            .expect("handling a message failed");
    }

    /// Runs for `seconds`: messages in, requests answered, ticks, commands flown.
    pub fn run(&mut self, control: &mut Control<FakeLink>, link: &FakeLink, seconds: f64) {
        let steps = (seconds / DT_S).round() as u64;
        for _ in 0..steps {
            self.step(control, link);
        }
    }

    fn step(&mut self, control: &mut Control<FakeLink>, link: &FakeLink) {
        // Every 20 steps is a second, every 2 a tenth.
        if self.steps.is_multiple_of(20) {
            self.send_second(control);
        }
        if self.positions && self.steps.is_multiple_of(2) {
            let p = self.position();
            self.event(control, p);
        }
        // The request thread: each request answered before the next tick.
        while let Ok(request) = self.requests.try_recv() {
            let event = match request {
                Request::Mission => Event::Mission(Ok(Plan {
                    waypoints: self.mission.clone(),
                    skipped: Vec::new(),
                    no_altitude: Vec::new(),
                    home: self.home,
                })),
                Request::Params => Event::Params(Ok(self.params)),
            };
            control.handle(event, self.now()).expect("handling failed");
        }
        // The control loop ticks at 2 Hz, between messages.
        if self.steps % 10 == 5 {
            control.tick(self.now()).expect("tick failed");
        }
        self.receive(link);
        self.plane.step(self.targets, &self.model, DT_S);
        self.steps += 1;
        self.t_s = self.steps as f64 * DT_S;
    }

    /// Heartbeat, GPS and wind, once a second.
    fn send_second(&mut self, control: &mut Control<FakeLink>) {
        let heartbeat = MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            custom_mode: if self.guided {
                PLANE_MODE_GUIDED
            } else {
                PLANE_MODE_RTL
            },
            ..Default::default()
        });
        self.event(control, heartbeat);
        let gps = MavMessage::GPS_RAW_INT(GPS_RAW_INT_DATA {
            fix_type: self.gps_fix,
            ..Default::default()
        });
        self.event(control, gps);
        let wind = self.plane.wind;
        let wind = MavMessage::WIND(WIND_DATA {
            direction: lnav::wrap_360(wind.track_deg() + 180.0) as f32,
            speed: wind.speed_mps() as f32,
            ..Default::default()
        });
        self.event(control, wind);
        let climb_mps = self.plane.alt_m - self.last_alt_m;
        self.last_alt_m = self.plane.alt_m;
        let hud = MavMessage::VFR_HUD(VFR_HUD_DATA {
            airspeed: (self.plane.airspeed_mps / self.airspeed_ratio) as f32,
            climb: climb_mps as f32,
            ..Default::default()
        });
        self.event(control, hud);
        let current_a = (self.cruise_current_a + self.current_per_climb_a * climb_mps)
            .max(self.cruise_current_a / 10.0);
        self.used_mah += current_a / 3.6;
        let battery = MavMessage::BATTERY_STATUS(BATTERY_STATUS_DATA {
            current_battery: (current_a * 100.0).round() as i16,
            current_consumed: self.used_mah.round() as i32,
            ..Default::default()
        });
        self.event(control, battery);
    }

    fn position(&self) -> MavMessage {
        let ground = self.plane.ground();
        MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA {
            lat: (self.plane.position.lat * 1e7).round() as i32,
            lon: (self.plane.position.lon * 1e7).round() as i32,
            relative_alt: (self.plane.alt_m * 1000.0).round() as i32,
            vx: (ground.north_mps * 100.0).round() as i16,
            vy: (ground.east_mps * 100.0).round() as i16,
            ..Default::default()
        })
    }

    /// ArduPlane reading what `Control` sent: commands count only in GUIDED.
    fn receive(&mut self, link: &FakeLink) {
        for (header, message) in link.take() {
            let MavMessage::COMMAND_INT(command) = message else {
                continue;
            };
            self.sent.push(Sent {
                t_s: self.t_s,
                header,
                // `clone`: the generated message types are not `Copy`, and `command` is read
                // again below.
                command: command.clone(),
            });
            if !self.guided {
                continue;
            }
            let t = self.targets.get_or_insert(Targets {
                course_deg: self.plane.ground().track_deg(),
                alt_m: self.plane.alt_m,
                max_bank_deg: self.model.max_bank_deg,
                airspeed_mps: None,
            });
            match command.command {
                MavCmd::MAV_CMD_GUIDED_CHANGE_HEADING => {
                    t.course_deg = f64::from(command.param2);
                    t.max_bank_deg = (f64::from(command.param3) / GRAVITY).atan().to_degrees();
                }
                MavCmd::MAV_CMD_GUIDED_CHANGE_ALTITUDE => t.alt_m = f64::from(command.z),
                MavCmd::MAV_CMD_GUIDED_CHANGE_SPEED => {
                    t.airspeed_mps = Some(f64::from(command.param2));
                }
                _ => {}
            }
        }
    }

    /// The pilot's mode switch. Any mode change clears ArduPlane's guided targets; outside
    /// GUIDED the model plane flies wings level at its altitude.
    pub fn set_guided(&mut self, guided: bool) {
        self.guided = guided;
        self.targets = None;
    }

    /// The commands sent from `from_s` on.
    fn sent_since(&self, from_s: f64) -> impl Iterator<Item = &Sent> {
        self.sent.iter().filter(move |s| s.t_s >= from_s)
    }

    /// The event log's texts, as the web CDU shows them.
    pub fn notes(&self) -> Vec<String> {
        self.web
            .borrow()
            .log
            .iter()
            .map(|e| e.text.clone())
            .collect()
    }

    pub fn snapshot(&self) -> Snapshot {
        self.web.borrow().clone()
    }

    fn has_note(&self, start: &str) -> bool {
        self.notes().iter().any(|n| n.starts_with(start))
    }

    /// Answers the last course command with `result`, as ArduPlane would.
    pub fn ack(&self, control: &mut Control<FakeLink>, result: MavResult) {
        let ack = MavMessage::COMMAND_ACK(COMMAND_ACK_DATA {
            command: MavCmd::MAV_CMD_GUIDED_CHANGE_HEADING,
            // Without MAVLink 2 extensions these are all its fields.
            result,
        });
        self.event(control, ack);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const HOME: Point = Point {
        lat: 49.0805,
        lon: 16.3547,
    };

    fn wp(bearing_deg: f64, dist_m: f64, alt_m: f64) -> Waypoint {
        Waypoint {
            point: lnav::destination(HOME, bearing_deg, dist_m),
            alt_m: Some(alt_m),
            speed_mps: None,
        }
    }

    /// North 3 km at 50 m.
    fn straight() -> Vec<Waypoint> {
        vec![wp(0.0, 1500.0, 50.0), wp(0.0, 3000.0, 50.0)]
    }

    /// At home, 50 m, flying north in calm air.
    fn plane() -> Plane {
        Plane {
            position: HOME,
            heading_deg: 0.0,
            bank_deg: 0.0,
            alt_m: 50.0,
            airspeed_mps: Model::default().airspeed_mps,
            wind: Velocity::CALM,
        }
    }

    #[test]
    fn commands_only_in_guided() {
        let link = FakeLink::default();
        let (mut control, mut rig) = rig(&link, plane(), straight());
        // The startup requests, as `fly` makes them.
        control.request_download();
        control.request_params_check();
        rig.run(&mut control, &link, 10.0);
        assert_eq!(rig.sent.len(), 0, "commanded outside GUIDED");

        rig.set_guided(true);
        rig.run(&mut control, &link, 10.0);
        let first = rig.sent.first().expect("no command in GUIDED").t_s;
        // The heartbeat comes on the next whole second, the tick half a second later.
        assert!(first <= 11.5, "first command at {first} s");
        assert!(rig.has_note("GUIDED: FMS is steering"), "{:?}", rig.notes());
        // Each tick sends a course and an altitude, with the aircraft as the target and the
        // FMS's own component ID.
        for s in &rig.sent {
            assert_eq!(s.command.target_system, 1);
            assert_eq!(s.header.component_id, crate::link::FMS_COMPONENT);
            assert!(
                (0.0..360.0).contains(&s.command.param2)
                    || s.command.command != MavCmd::MAV_CMD_GUIDED_CHANGE_HEADING
            );
        }
        let ticks = rig
            .sent
            .iter()
            .filter(|s| s.command.command == MavCmd::MAV_CMD_GUIDED_CHANGE_HEADING)
            .count();
        assert!(
            (17..=20).contains(&ticks),
            "{ticks} course commands in 10 s"
        );

        rig.set_guided(false);
        rig.run(&mut control, &link, 1.0);
        let released_at = rig.t_s;
        rig.run(&mut control, &link, 10.0);
        assert_eq!(
            rig.sent_since(released_at).count(),
            0,
            "commanded after leaving GUIDED"
        );
        assert!(rig.has_note("Not GUIDED: FMS only watches"));
    }

    #[test]
    fn guided_fetches_the_mission_and_checks_the_settings() {
        let link = FakeLink::default();
        let (mut control, mut rig) = rig(&link, plane(), straight());
        rig.params.failsafe.long_action = Some(0);
        rig.run(&mut control, &link, 2.0);
        assert!(!rig.has_note("Mission:"), "downloaded before GUIDED");
        rig.set_guided(true);
        rig.run(&mut control, &link, 3.0);
        let notes = rig.notes();
        assert!(rig.has_note("Mission: 2 route waypoints"), "{notes:?}");
        assert!(rig.has_note("WARNING: FS_LONG_ACTN = 0"), "{notes:?}");
        assert!(rig.has_note("Guided commands: present"), "{notes:?}");
        assert!(rig.has_note("Route started"), "{notes:?}");
    }

    #[test]
    fn mission_speeds_outside_the_range_are_warned_about() {
        let link = FakeLink::default();
        let mut mission = straight();
        mission[1].speed_mps = Some(35.0);
        let (mut control, mut rig) = rig(&link, plane(), mission);
        // At startup the mission comes before the settings: checked when they come.
        control.request_download();
        control.request_params_check();
        rig.run(&mut control, &link, 2.0);
        let warnings = |rig: &Rig| {
            rig.notes()
                .iter()
                .filter(|n| n.starts_with("WARNING: Airspeed 35 m/s from WP2 is above"))
                .count()
        };
        assert!(
            rig.has_note("Airspeed: cruise 22 m/s, range 10-30 m/s"),
            "{:?}",
            rig.notes()
        );
        assert_eq!(warnings(&rig), 1, "{:?}", rig.notes());
        // Each download in GUIDED checks it again.
        rig.set_guided(true);
        rig.run(&mut control, &link, 3.0);
        assert_eq!(warnings(&rig), 2, "{:?}", rig.notes());
    }

    #[test]
    fn the_airspeed_ratio_is_measured_in_flight() {
        let link = FakeLink::default();
        let (mut control, mut rig) = rig(&link, plane(), straight());
        rig.airspeed_ratio = 1.03;
        rig.run(&mut control, &link, 5.0);
        // The wind is known exactly here, so every sample is the rig's ratio.
        assert!(
            (control.airspeed_ratio() - 1.03).abs() < 1e-3,
            "{}",
            control.airspeed_ratio()
        );
    }

    #[test]
    fn the_airspeed_ratio_waits_for_flight() {
        let link = FakeLink::default();
        let mut parked = plane();
        parked.airspeed_mps = 0.0;
        let (mut control, mut rig) = rig(&link, parked, straight());
        rig.airspeed_ratio = 1.03;
        rig.run(&mut control, &link, 5.0);
        assert_eq!(control.airspeed_ratio(), 1.0);
    }

    #[test]
    fn the_cdu_gets_the_predictions_while_enroute() {
        let link = FakeLink::default();
        let (mut control, mut rig) = rig(&link, plane(), straight());
        control.request_params_check();
        rig.run(&mut control, &link, 2.0);
        assert!(
            rig.snapshot().prediction.is_none(),
            "nothing to predict in standby"
        );
        rig.set_guided(true);
        rig.run(&mut control, &link, 10.0);
        let p = rig.snapshot().prediction.expect("no prediction enroute");
        let numbers: Vec<usize> = p.waypoints.iter().map(|w| w.wp).collect();
        assert_eq!(numbers, [1, 2]);
        // 3 km north at the cruise airspeed (22 m/s, ratio 1). The plane flies from the start,
        // in GUIDED or not: `rig.t_s` seconds of it are done.
        let to_go_s = 3000.0 / 22.0 - rig.t_s;
        assert!(
            (p.time_s - to_go_s).abs() < 1.0,
            "{} s, expected {to_go_s} s",
            p.time_s
        );
    }

    #[test]
    fn altitudes_the_plane_cannot_make_are_warned_about_on_engaging() {
        // Up from 50 m to 200 m in 1000 m, then down to 60 m in 300 m: too steep for the
        // 5 m/s sink limit at 22 m/s.
        let mission = vec![wp(0.0, 1000.0, 200.0), wp(0.0, 1300.0, 60.0)];
        // Each case in a block of its own: a variable named `rig` would hide the function
        // `rig` for the rest of the block, so the second call would find the variable.
        {
            let link = FakeLink::default();
            let (mut control, mut rig) = rig(&link, plane(), mission.clone());
            rig.set_guided(true);
            rig.run(&mut control, &link, 3.0);
            assert!(
                rig.has_note("WARNING: WP2 predicted at"),
                "{:?}",
                rig.notes()
            );
            assert!(
                !rig.has_note("WARNING: WP1"),
                "the climb is fine: {:?}",
                rig.notes()
            );
        }
        {
            // On the ground (or below 10 m/s) the airspeed is unknown: only said so. Rolling at
            // 5 m/s, as the simulated plane cannot stand still: its turn rate divides by the
            // airspeed.
            let link = FakeLink::default();
            let mut rolling = plane();
            rolling.airspeed_mps = 5.0;
            let (mut control, mut rig) = rig(&link, rolling, mission);
            rig.set_guided(true);
            rig.run(&mut control, &link, 3.0);
            assert!(rig.has_note("Altitudes not checked"), "{:?}", rig.notes());
            assert!(!rig.has_note("WARNING: WP"), "{:?}", rig.notes());
        }
    }

    #[test]
    fn the_battery_is_predicted_at_the_current_measured_in_level_flight() {
        // Up 20 m to WP1 and 20 m more to WP2, then level; 12 A level, 4 A more per m/s of
        // climb (SITL's climb draws more too).
        let square = vec![
            wp(0.0, 800.0, 80.0),
            wp(45.0, 800.0 * 2f64.sqrt(), 100.0),
            wp(90.0, 800.0, 100.0),
            wp(0.0, 0.0, 100.0),
        ];
        let link = FakeLink::default();
        let (mut control, mut rig) = rig(&link, plane(), square);
        control.request_params_check();
        rig.set_guided(true);
        // Before the first sample: the setting.
        assert_eq!(control.cruise_current_a(), 10.0);
        rig.run(&mut control, &link, 60.0);
        let p = control.prediction().unwrap();
        let energy = p.energy.unwrap();
        // Climbs left out, and their ends: sampled after 5 s of level flight only. What is
        // left is the climbs' slow tail, a few tenths of a m/s.
        assert!((energy.current_a - 12.0).abs() < 0.15, "{energy:?}");
        assert!((energy.used_mah - rig.used_mah).abs() < 1.0);
        assert_eq!(energy.capacity_mah, Some(5000.0));
        // What is left: 5000 mAh less what is used, less the current for the time to the end.
        let expected = 5000.0 - rig.used_mah - energy.current_a * p.time_s / 3.6;
        assert!((p.left_mah().unwrap() - expected).abs() < 5.0, "{p:?}");
        let cruise_notes = |rig: &Rig| {
            rig.notes()
                .into_iter()
                .filter(|n| n.starts_with("Cruise current: "))
                .count()
        };
        assert_eq!(cruise_notes(&rig), 0, "not two minutes' worth yet");
        rig.run(&mut control, &link, 150.0);
        assert_eq!(cruise_notes(&rig), 1);
        assert!(
            rig.notes()
                .iter()
                .any(|n| n.starts_with("Cruise current: 12.0 A")),
            "{:?}",
            rig.notes()
        );
    }

    #[test]
    fn the_reserve_is_noted_on_engaging_and_warned_about_in_the_hold() {
        // The square back to the start (home): 141 s at 12 A, about 470 mAh. Of 1500 mAh,
        // 375 mAh (25%) to keep: about 650 mAh, some 3 minutes, for the hold.
        let square = vec![
            wp(0.0, 800.0, 100.0),
            wp(45.0, 800.0 * 2f64.sqrt(), 100.0),
            wp(90.0, 800.0, 100.0),
            wp(0.0, 0.0, 100.0),
        ];
        let link = FakeLink::default();
        let mut level = plane();
        level.alt_m = 100.0;
        let (mut control, mut rig) = rig(&link, level, square);
        rig.params.battery.capacity_mah = Some(1500.0);
        control.request_params_check();
        // A second for the battery's first report, then GUIDED.
        rig.run(&mut control, &link, 1.0);
        rig.set_guided(true);
        let battery_notes = |rig: &Rig| -> Vec<String> {
            rig.notes()
                .into_iter()
                .filter(|n| n.contains("Battery: ") && n.contains("mAh left at home"))
                .collect()
        };
        rig.run(&mut control, &link, 1.0);
        let on_engaging = battery_notes(&rig);
        println!("{on_engaging:?}");
        assert_eq!(on_engaging.len(), 1);
        // Still the 10 A setting: 375 mAh to keep, hold (1500 - 375 - ~400) mAh at 10 A.
        assert!(
            on_engaging[0].starts_with("Battery: ")
                && on_engaging[0].contains("reserve 375 mAh (25%): hold up to 4 min"),
            "{on_engaging:?}"
        );
        // The hold runs it down: one warning, when the reserve is reached.
        let mut warned_at = None;
        for _ in 0..800 {
            rig.run(&mut control, &link, 0.5);
            if warned_at.is_none() && battery_notes(&rig).len() > 1 {
                warned_at = Some(rig.t_s);
            }
        }
        let notes = battery_notes(&rig);
        println!(
            "{notes:?}, warned at {warned_at:?} s, {:.0} mAh used",
            rig.used_mah
        );
        assert_eq!(notes.len(), 2, "{notes:?}");
        assert!(notes[1].starts_with("WARNING: Battery: "), "{notes:?}");
        let warned_at = warned_at.unwrap();
        // 1125 mAh (1500 less the reserve) at 12 A is 337 s; a little less with the way home.
        assert!((warned_at - 337.0).abs() < 20.0, "{warned_at}");
    }

    #[test]
    fn each_waypoint_reached_is_noted_against_the_prediction() {
        let square = vec![
            wp(0.0, 800.0, 80.0),
            wp(45.0, 800.0 * 2f64.sqrt(), 100.0),
            wp(90.0, 800.0, 100.0),
            wp(0.0, 0.0, 60.0),
        ];
        let link = FakeLink::default();
        let (mut control, mut rig) = rig(&link, plane(), square);
        control.request_params_check();
        rig.set_guided(true);
        rig.run(&mut control, &link, 200.0);
        let notes: Vec<String> = rig
            .notes()
            .into_iter()
            .filter(|n| n.contains(" reached at "))
            .collect();
        println!("{notes:#?}");
        assert_eq!(notes.len(), 4, "each waypoint once: {notes:?}");
        for (i, note) in notes.iter().enumerate() {
            assert!(note.starts_with(&format!("WP{} reached", i + 1)), "{note}");
            // "(+1.5 s, +3%)": within 4%, as sim.rs.
            let percent: f64 = note
                .split(", ")
                .find_map(|part| part.split('%').next()?.parse().ok())
                .unwrap_or_else(|| panic!("no percentage in {note}"));
            assert!(percent.abs() <= 4.0, "{note}");
            // After the first, each also has its leg.
            assert_eq!(note.contains("; leg "), i > 0, "{note}");
        }
    }

    #[test]
    fn a_stale_position_stops_the_commands() {
        let link = FakeLink::default();
        let (mut control, mut rig) = rig(&link, plane(), straight());
        rig.set_guided(true);
        rig.run(&mut control, &link, 5.0);
        assert!(!rig.sent.is_empty());

        rig.positions = false;
        let cut_at = rig.t_s;
        rig.run(&mut control, &link, 5.0);
        // The last position is used for up to 2 s.
        let last = rig.sent.last().unwrap().t_s;
        assert!(
            last < cut_at + 2.0,
            "commanded {:.1} s after the last position",
            last - cut_at
        );
        assert!(rig.has_note("No position for"), "{:?}", rig.notes());

        rig.positions = true;
        let back_at = rig.t_s;
        rig.run(&mut control, &link, 2.0);
        assert!(
            rig.sent_since(back_at).count() > 0,
            "no commands once positions came back"
        );
        assert!(rig.has_note("Position back"));
    }

    #[test]
    fn no_position_is_used_before_a_3d_fix() {
        let link = FakeLink::default();
        let (mut control, mut rig) = rig(&link, plane(), straight());
        rig.gps_fix = GpsFixType::GPS_FIX_TYPE_2D_FIX;
        rig.set_guided(true);
        rig.run(&mut control, &link, 5.0);
        assert_eq!(rig.sent.len(), 0, "commanded without a 3D fix");
        assert!(
            rig.has_note("No position: the route starts"),
            "{:?}",
            rig.notes()
        );

        // Still in GUIDED: the route starts with the first position after the fix.
        rig.gps_fix = GpsFixType::GPS_FIX_TYPE_3D_FIX;
        rig.run(&mut control, &link, 3.0);
        assert!(!rig.sent.is_empty(), "no commands after the fix");
        assert!(rig.has_note("Route started"), "{:?}", rig.notes());
    }

    #[test]
    fn a_refused_command_is_noted() {
        let link = FakeLink::default();
        let (mut control, mut rig) = rig(&link, plane(), straight());
        rig.set_guided(true);
        rig.run(&mut control, &link, 3.0);
        rig.ack(&mut control, MavResult::MAV_RESULT_ACCEPTED);
        rig.run(&mut control, &link, 1.0);
        assert!(!rig.has_note("MAV_CMD_GUIDED_CHANGE_HEADING refused"));
        rig.ack(&mut control, MavResult::MAV_RESULT_UNSUPPORTED);
        rig.run(&mut control, &link, 1.0);
        assert!(
            rig.has_note("MAV_CMD_GUIDED_CHANGE_HEADING refused: MAV_RESULT_UNSUPPORTED"),
            "{:?}",
            rig.notes()
        );
    }

    #[test]
    fn a_plan_uploaded_in_flight_is_flown_on_the_next_guided() {
        let link = FakeLink::default();
        let (mut control, mut rig) = rig(&link, plane(), straight());
        rig.set_guided(true);
        rig.run(&mut control, &link, 10.0);
        // The pilot takes over, uploads a plan to the east, and selects GUIDED again.
        rig.set_guided(false);
        rig.mission = vec![wp(90.0, 1500.0, 80.0), wp(90.0, 3000.0, 80.0)];
        rig.run(&mut control, &link, 3.0);
        rig.set_guided(true);
        rig.run(&mut control, &link, 40.0);
        assert!(rig.has_note("Plan changed"), "{:?}", rig.notes());
        // Heading for the new waypoint, east of where it is, and climbing to its altitude.
        let track = rig.plane.ground().track_deg();
        assert!((45.0..135.0).contains(&track), "flying {track:.0}°");
        assert!(rig.plane.alt_m > 70.0, "at {:.0} m", rig.plane.alt_m);
    }

    /// The square of `sim.rs`, flown through the control loop: the same path within a few
    /// meters, though positions come at 10 Hz and ticks run on their own.
    #[test]
    fn the_square_is_flown_through_the_control_loop() {
        let square = vec![
            wp(0.0, 800.0, 80.0),
            wp(45.0, 800.0 * 2f64.sqrt(), 100.0),
            wp(90.0, 800.0, 100.0),
            wp(0.0, 0.0, 60.0),
        ];
        let link = FakeLink::default();
        let (mut control, mut rig) = rig(&link, plane(), square);
        rig.set_guided(true);
        let mut worst_m: f64 = 0.0;
        let mut hold_at = None;
        for _ in 0..400 {
            rig.run(&mut control, &link, 0.5);
            let s = rig.snapshot();
            if s.phase.starts_with("ENROUTE")
                && let Some(l) = s.lateral
            {
                worst_m = worst_m.max(l.cross_track_m.abs());
            }
            if hold_at.is_none() && s.phase.starts_with("HOLD") {
                hold_at = Some(rig.t_s);
            }
        }
        println!(
            "through Control: hold at {hold_at:?} s, worst {worst_m:.1} m, final alt {:.1} m",
            rig.plane.alt_m
        );
        // sim.rs: hold at 141.5 s, 22.1 m.
        let hold_at = hold_at.expect("never reached the hold");
        assert!(hold_at < 150.0, "hold at {hold_at} s");
        assert!(worst_m < 25.0, "{worst_m:.1} m off");
        assert!(
            (rig.plane.alt_m - 60.0).abs() < 1.0,
            "holding at {:.1} m",
            rig.plane.alt_m
        );
        assert!(rig.has_note("Route complete: holding at the last waypoint"));
    }

    #[test]
    fn the_mission_speed_is_commanded_and_nothing_without_one() {
        let link = FakeLink::default();
        let (mut control, mut rig) = rig(&link, plane(), straight());
        rig.set_guided(true);
        rig.run(&mut control, &link, 5.0);
        let speed = |s: &&Sent| s.command.command == MavCmd::MAV_CMD_GUIDED_CHANGE_SPEED;
        assert!(!rig.sent.is_empty());
        assert_eq!(
            rig.sent.iter().filter(speed).count(),
            0,
            "a speed without one in the mission"
        );

        // A plan at 18 m/s, selected with GUIDED again.
        rig.set_guided(false);
        rig.mission = straight()
            .into_iter()
            .map(|w| Waypoint {
                speed_mps: Some(18.0),
                ..w
            })
            .collect();
        rig.run(&mut control, &link, 2.0);
        rig.set_guided(true);
        let engaged_at = rig.t_s;
        rig.run(&mut control, &link, 30.0);
        let speeds: Vec<&Sent> = rig.sent_since(engaged_at).filter(speed).collect();
        assert!(speeds.len() > 50, "{} speed commands", speeds.len());
        for s in &speeds {
            assert_eq!(s.command.param1, 0.0, "not an airspeed");
            assert_eq!(s.command.param2, 18.0);
        }
        assert!(
            (rig.plane.airspeed_mps - 18.0).abs() < 0.5,
            "{:.1} m/s",
            rig.plane.airspeed_mps
        );
        assert!(
            rig.has_note("  airspeeds: 18 m/s to WP1"),
            "{:?}",
            rig.notes()
        );
        assert_eq!(rig.snapshot().airspeed_cmd_mps, Some(18.0));

        // A mode change clears ArduPlane's speed; the next GUIDED gets it sent again.
        rig.set_guided(false);
        rig.run(&mut control, &link, 20.0);
        assert!(
            (rig.plane.airspeed_mps - 22.0).abs() < 0.5,
            "back to cruise outside GUIDED"
        );
        rig.set_guided(true);
        rig.run(&mut control, &link, 30.0);
        assert!(
            (rig.plane.airspeed_mps - 18.0).abs() < 0.5,
            "{:.1} m/s",
            rig.plane.airspeed_mps
        );
    }
}
