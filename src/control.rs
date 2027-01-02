//! The control loop's state: what the FMS knows about the aircraft and what it commands.
//!
//! Only the main thread touches it. The receiving and request threads talk to it with `Event`s
//! through a channel, so nothing here is shared between threads and nothing needs a lock.
//! Messages only update the state; `tick` decides and commands, on its own clock, and publishes
//! a snapshot for the web CDU.

use crate::config::Settings;
use crate::fms::{Engage, Fms, Nav, Output, Phase};
use crate::guided;
use crate::link::Result;
use crate::lnav::{self, Point, Velocity};
use crate::mission::Plan;
use crate::params;
use crate::predict::{self, AirspeedRatio, CruiseCurrent, Energy, EtaCheck, Reserve};
use crate::web::{self, Snapshot};
use mavlink::dialects::ardupilotmega::{GpsFixType, MavCmd, MavMessage, MavResult};
use mavlink::{MavConnection, MavHeader};
use std::collections::VecDeque;
use std::sync::mpsc::Sender;
use std::time::{Duration, Instant, SystemTime};
use tokio::sync::watch;

/// An older position is not used: the FMS stops commanding, and ArduPlane keeps flying the
/// last course and altitude it was sent.
const POSITION_TIMEOUT: Duration = Duration::from_secs(2);
/// Events kept for the web CDU's log.
const LOG_LENGTH: usize = 50;

/// What the other threads tell the control loop. `Send` is automatic: everything in it can be
/// moved to another thread.
// Every `Event` is as large as a MAVLink message (~280 bytes). Clippy suggests boxing it, but at
// ~15 messages a second the copy costs nothing, and a box would add an allocation per message.
#[allow(clippy::large_enum_variant)]
pub enum Event {
    /// A message from the aircraft, any component, except mission download replies.
    Message(MavHeader, MavMessage),
    /// A mission download finished.
    Mission(std::result::Result<Plan, String>),
    /// ArduPilot's settings were read (failsafe and guided commands).
    Params(std::result::Result<params::Params, String>),
    /// Receiving failed for good; the FMS stops.
    LinkLost(String),
}

/// What the control loop asks the request thread for. Its answers come back as `Event`s.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Request {
    Mission,
    Params,
}

/// Below this airspeed the aircraft is taken to be on the ground: too slow to check descents with.
const MIN_FLYING_AIRSPEED_MPS: f64 = 10.0;

/// The current is sampled for the cruise current only in GUIDED, in level flight: climbing or
/// sinking less than this (`VFR_HUD.climb`), for at least `LEVEL_FOR`. The current stays high
/// for a few seconds after levelling off. GUIDED: a takeoff run is level too, at full throttle
/// (SITL: 45 A, over 10 m/s for more than 5 s), and the pilot may fly at any throttle.
const LEVEL_CLIMB_MPS: f64 = 0.5;
const LEVEL_FOR: Duration = Duration::from_secs(5);

/// A reserve found short is met again only when the hold could last this long: so a prediction
/// wavering about the reserve is not noted at every tick.
const RESERVE_MET_AGAIN_S: f64 = 60.0;

/// `'a` is a lifetime: `Control` borrows the connection and must not outlive it. `C` is any
/// connection type (TCP, UDP, serial); the compiler makes a version of `Control` for the one used.
pub struct Control<'a, C: MavConnection<MavMessage>> {
    connection: &'a C,
    me: MavHeader,
    target_system: u8,
    max_bank_deg: f64,
    /// Asks the request thread for a mission download or ArduPilot's settings.
    requests: Sender<Request>,
    /// The web CDU's copy of the state; only the latest one is kept.
    web: watch::Sender<Snapshot>,
    fms: Fms,
    guided: bool,
    gps_fix: bool,
    wind: Velocity,
    /// The last position, and when it arrived.
    nav: Option<(Nav, Instant)>,
    /// True per equivalent airspeed, measured from `VFR_HUD`; handed to the FMS.
    airspeed_ratio: AirspeedRatio,
    /// The last `VFR_HUD`'s airspeed and when it arrived.
    hud: Option<(f64, Instant)>,
    /// Since when `VFR_HUD` has said level flight; `None` while climbing or sinking.
    level_since: Option<Instant>,
    /// The current in level flight in GUIDED, measured from `BATTERY_STATUS`.
    cruise_current: CruiseCurrent,
    /// `BATT_CAPACITY`, from the parameter check.
    capacity_mah: Option<f64>,
    /// `reserve_percent` from `fms.toml`, as a share.
    reserve: f64,
    /// Whether the battery was short of the reserve when last judged; `None` until judged after
    /// an engage.
    reserve_short: Option<bool>,
    phase_name: &'static str,
    /// Set while the position is too old, so the loss and the return are reported once each.
    position_lost: bool,
    /// GUIDED was selected without a usable position: the route starts when one comes.
    waiting_for_position: bool,
    /// The latest notable events, oldest first. A `VecDeque` is a ring buffer, like Python's
    /// `collections.deque`: cheap to push at one end and pop at the other.
    log: VecDeque<web::LogEntry>,
    /// Number of the next event, so the page can tell new ones from ones it has shown.
    next_seq: u64,
    /// The last parameter check's result, so an unchanged one is not noted again.
    last_params: Option<std::result::Result<params::Params, String>>,
    /// The predictions made when the route started or resumed, and when that was: each
    /// waypoint reached is noted against them.
    eta_check: Option<(EtaCheck, Instant)>,
    /// The same, made again each time a waypoint is reached, for the leg after it.
    leg_check: Option<(EtaCheck, Instant)>,
}

impl<'a, C: MavConnection<MavMessage>> Control<'a, C> {
    pub fn new(
        connection: &'a C,
        me: MavHeader,
        target_system: u8,
        settings: Settings,
        requests: Sender<Request>,
        web: watch::Sender<Snapshot>,
    ) -> Self {
        let fms = Fms::new(settings.tuning);
        Control {
            connection,
            me,
            target_system,
            max_bank_deg: settings.max_bank_deg,
            requests,
            web,
            phase_name: fms.phase().name(),
            fms,
            guided: false,
            gps_fix: false,
            wind: Velocity::CALM,
            nav: None,
            airspeed_ratio: AirspeedRatio::default(),
            hud: None,
            level_since: None,
            cruise_current: CruiseCurrent::new(settings.battery),
            capacity_mah: None,
            reserve: settings.battery.reserve_percent / 100.0,
            reserve_short: None,
            position_lost: false,
            waiting_for_position: false,
            log: VecDeque::with_capacity(LOG_LENGTH),
            next_seq: 0,
            last_params: None,
            eta_check: None,
            leg_check: None,
        }
    }

    /// The measured ratio of true to equivalent airspeed, for tests.
    #[cfg(test)]
    pub fn cruise_current_a(&self) -> f64 {
        self.cruise_current.current_a()
    }

    /// The predictions from the last position, however old, for tests.
    #[cfg(test)]
    pub fn prediction(&self) -> Option<predict::Prediction> {
        self.fms.predict(self.nav?.0)
    }

    #[cfg(test)]
    pub fn airspeed_ratio(&self) -> f64 {
        self.airspeed_ratio.ratio()
    }

    /// A notable event: printed, and kept for the web CDU's log. `impl Into<String>` takes a
    /// `&str` or a `String` alike, like a Python function that accepts either.
    fn note(&mut self, text: impl Into<String>) {
        let text = text.into();
        println!("{text}");
        // Wall-clock time, for the page to show in local time. `Instant` has no date: it only
        // measures intervals.
        let unix_ms = SystemTime::now()
            .duration_since(SystemTime::UNIX_EPOCH)
            .map_or(0, |d| d.as_millis() as u64);
        if self.log.len() == LOG_LENGTH {
            self.log.pop_front();
        }
        self.log.push_back(web::LogEntry {
            seq: self.next_seq,
            unix_ms,
            text,
        });
        self.next_seq += 1;
    }

    /// `now` is the clock's time (see `clock.rs`): `Control` never reads a clock itself, so the
    /// caller decides what time it is, like passing `now` into a Python function to test it.
    pub fn handle(&mut self, event: Event, now: Instant) -> Result<()> {
        match event {
            Event::Message(header, message) => self.on_message(header, message, now),
            Event::Mission(Ok(plan)) => self.on_plan(plan, now),
            Event::Mission(Err(e)) => self.note(format!("Mission download failed: {e}")),
            Event::Params(result) => self.on_params(result),
            Event::LinkLost(e) => return Err(format!("link to the aircraft lost: {e}").into()),
        }
        Ok(())
    }

    /// Asks the request thread to fetch the mission; the answer comes back as an `Event`.
    pub fn request_download(&mut self) {
        self.request(Request::Mission);
    }

    /// Asks the request thread to read ArduPilot's settings, answered by an `Event` too.
    pub fn request_params_check(&mut self) {
        self.request(Request::Params);
    }

    fn request(&mut self, request: Request) {
        if self.requests.send(request).is_err() {
            self.note(format!(
                "Request thread has stopped: no {request:?} request"
            ));
        }
    }

    /// The parameter check's result, noted unless it is the same as last time. The FMS only
    /// warns; flying with the settings is the pilot's call.
    fn on_params(&mut self, result: std::result::Result<params::Params, String>) {
        if let Ok(p) = &result {
            self.fms
                .set_cruise_airspeed(p.airspeed.cruise_mps.map(f64::from));
            self.capacity_mah = p.battery.capacity_mah.map(f64::from);
        }
        // `as_ref` compares without moving `result`: `Option<&T>` against `Option<&T>`.
        if self.last_params.as_ref() == Some(&result) {
            return;
        }
        match &result {
            Ok(p) => {
                let tuning = self.fms.tuning();
                let expected = params::Expected {
                    heading_gain: tuning.heading_gain,
                    sink_limit_mps: tuning.sink_limit_mps,
                    climb_limit_mps: tuning.climb_limit_mps,
                    max_bank_deg: self.max_bank_deg,
                };
                // The FMS sends with the aircraft's own system ID.
                let checks = [
                    params::check(&p.failsafe, self.target_system),
                    params::check_guided(&p.guided, &expected),
                    params::check_airspeed(&p.airspeed),
                    params::check_battery(&p.battery),
                ];
                for check in checks {
                    self.note(check.summary);
                    for warning in check.warnings {
                        self.note(format!("WARNING: {warning}"));
                    }
                }
                // A plan downloaded before the settings were known is checked now.
                let speeds: Vec<Option<f64>> =
                    self.fms.plan().iter().map(|w| w.speed_mps).collect();
                self.check_speeds(&p.airspeed, &speeds);
            }
            Err(e) => self.note(format!(
                "WARNING: ArduPilot's settings not checked (failsafe, guided commands), could not \
                 read them: {e}"
            )),
        }
        self.last_params = Some(result);
    }

    fn on_message(&mut self, header: MavHeader, message: MavMessage, now: Instant) {
        match message {
            // The mode comes from ArduPilot's own heartbeat (component 1), about once a second.
            MavMessage::HEARTBEAT(hb) if header.component_id == 1 => {
                let now_guided = hb.custom_mode == guided::PLANE_MODE_GUIDED;
                if now_guided == self.guided {
                    return;
                }
                self.guided = now_guided;
                if !self.guided {
                    self.note("Not GUIDED: FMS only watches");
                    self.waiting_for_position = false;
                    return;
                }
                self.note("GUIDED: FMS is steering");
                // Steer at once with the plan we have: the mode change cleared ArduPlane's
                // targets. The pilot may have uploaded a new plan meanwhile, so fetch it too;
                // if it differs, `on_plan` switches to it. ArduPilot's settings may have
                // changed as well: checked again, noted if they did.
                self.engage(now);
                self.request_download();
                self.request_params_check();
            }
            MavMessage::COMMAND_ACK(ack)
                if matches!(
                    ack.command,
                    MavCmd::MAV_CMD_GUIDED_CHANGE_HEADING
                        | MavCmd::MAV_CMD_GUIDED_CHANGE_ALTITUDE
                        | MavCmd::MAV_CMD_GUIDED_CHANGE_SPEED
                ) =>
            {
                if ack.result != MavResult::MAV_RESULT_ACCEPTED {
                    self.note(format!("{:?} refused: {:?}", ack.command, ack.result));
                }
            }
            // ArduPlane's (equivalent) airspeed, against the true one at the last position.
            // Only in flight: on the ground both are noise.
            MavMessage::VFR_HUD(hud) if header.component_id == 1 => {
                let equivalent_mps = f64::from(hud.airspeed);
                self.hud = Some((equivalent_mps, now));
                if f64::from(hud.climb).abs() >= LEVEL_CLIMB_MPS {
                    self.level_since = None;
                } else if self.level_since.is_none() {
                    self.level_since = Some(now);
                }
                // `if let ... &&`: unpack, then test more, all in one `if` (Rust 2024).
                if let Some((nav, at)) = self.nav
                    && now.saturating_duration_since(at) < POSITION_TIMEOUT
                    && equivalent_mps >= MIN_FLYING_AIRSPEED_MPS
                {
                    // ArduPlane's airspeed is along the flight path: in a climb or descent
                    // the horizontal part alone is less (takeoff in SITL: 0.93 without this).
                    let horizontal_mps = (nav.ground - self.wind).speed_mps();
                    let true_mps = horizontal_mps.hypot(f64::from(hud.climb));
                    self.airspeed_ratio.add(true_mps, equivalent_mps);
                    self.fms.set_airspeed_ratio(self.airspeed_ratio.ratio());
                }
            }
            // The first battery: the charge used, and the current for the cruise current.
            MavMessage::BATTERY_STATUS(b) if header.component_id == 1 && b.id == 0 => {
                // -1: not measured.
                let current_a =
                    (b.current_battery >= 0).then(|| f64::from(b.current_battery) / 100.0);
                if let Some(current_a) = current_a
                    && let Some((airspeed_mps, at)) = self.hud
                    && now.saturating_duration_since(at) < POSITION_TIMEOUT
                    && airspeed_mps >= MIN_FLYING_AIRSPEED_MPS
                    && self.guided
                    && let Some(since) = self.level_since
                    && now.saturating_duration_since(since) >= LEVEL_FOR
                    && self.cruise_current.add(current_a)
                {
                    self.note(format!(
                        "Cruise current: {:.1} A, two minutes' average in level flight \
                         (fms.toml battery.cruise_current_a)",
                        self.cruise_current.current_a()
                    ));
                }
                let energy = (b.current_consumed >= 0).then(|| Energy {
                    used_mah: f64::from(b.current_consumed),
                    current_a: self.cruise_current.current_a(),
                    measured: self.cruise_current.measured(),
                    capacity_mah: self.capacity_mah,
                    reserve: self.reserve,
                });
                self.fms.set_energy(energy);
            }
            MavMessage::WIND(w) => {
                self.wind = Velocity::wind_from(f64::from(w.direction), f64::from(w.speed));
            }
            MavMessage::GPS_RAW_INT(gps) => {
                let now_fix = gps.fix_type.to_raw() >= GpsFixType::GPS_FIX_TYPE_3D_FIX.to_raw();
                if now_fix != self.gps_fix {
                    self.gps_fix = now_fix;
                    self.note(format!("GPS: {:?}", gps.fix_type));
                }
            }
            // Before a 3D fix the position is meaningless (near 0,0).
            MavMessage::GLOBAL_POSITION_INT(p) if self.gps_fix => {
                let nav = Nav {
                    position: Point {
                        lat: f64::from(p.lat) / 1e7,
                        lon: f64::from(p.lon) / 1e7,
                    },
                    // vx is north and vy east, both in cm/s.
                    ground: Velocity {
                        north_mps: f64::from(p.vx) / 100.0,
                        east_mps: f64::from(p.vy) / 100.0,
                    },
                    wind: self.wind,
                    alt_m: f64::from(p.relative_alt) / 1000.0, // mm
                };
                self.nav = Some((nav, now));
            }
            _ => {}
        }
    }

    fn on_plan(&mut self, plan: Plan, now: Instant) {
        for line in describe_plan(&plan) {
            self.note(line);
        }
        // Once the settings are known. A pattern can look inside nested types at once: here a
        // `Result` inside an `Option`. `airspeed` is copied out, as `self` is changed below.
        if let Some(Ok(p)) = &self.last_params {
            let airspeed = p.airspeed;
            let speeds: Vec<Option<f64>> = plan.waypoints.iter().map(|w| w.speed_mps).collect();
            self.check_speeds(&airspeed, &speeds);
        }
        if self.guided && plan.waypoints.is_empty() {
            self.note("No waypoints: upload a plan from QGroundControl, then select GUIDED again");
        }
        self.fms.set_home(plan.home);
        if self.fms.set_plan(plan.waypoints) {
            self.note("Plan changed");
            if self.guided {
                self.engage(now);
            }
        }
    }

    /// Warns about mission airspeeds that ArduPlane would refuse.
    fn check_speeds(&mut self, airspeed: &params::Airspeed, speeds: &[Option<f64>]) {
        for warning in params::speeds_out_of_range(airspeed, speeds) {
            self.note(format!("WARNING: {warning}"));
        }
    }

    /// Notes each waypoint the route has just moved on past (at its turn; the last one into the
    /// hold) against the predictions made when the route started or resumed.
    fn note_waypoints_reached(&mut self, nav: Nav, now: Instant) {
        // Waypoints up to this point index are behind: the active leg starts there.
        let up_to = match self.fms.phase() {
            Phase::Enroute { route, .. } => route.active_leg(),
            Phase::Hold { .. } => usize::MAX,
            Phase::Standby => return,
        };
        let Some((check, start)) = &mut self.eta_check else {
            return;
        };
        let reached = check.reached(up_to);
        if reached.is_empty() {
            return;
        }
        let flown_s = now.saturating_duration_since(*start).as_secs_f64();
        // Rust sees that `check` borrows only the field `eta_check`, so `leg_check`, another
        // field, may be taken meanwhile. `self.note(..)` needs all of `self`: it comes after.
        let mut leg = self.leg_check.take();
        let lines: Vec<String> = reached
            .iter()
            .map(|w| {
                // From the route's start, the leg would say the same again.
                let leg_eta =
                    leg.as_mut()
                        .filter(|(_, at)| at != start)
                        .and_then(|(leg_check, at)| {
                            let p = leg_check.reached(w.index).pop()?;
                            Some((p, now.saturating_duration_since(*at).as_secs_f64()))
                        });
                let leg_eta = leg_eta.as_ref().map(|(p, s)| (p, *s));
                predict::eta_note(w, flown_s, leg_eta, nav.alt_m)
            })
            .collect();
        // Predicted again from here, with the latest wind, for the next leg.
        self.leg_check = self.fms.predict(nav).map(|p| (EtaCheck::new(&p), now));
        for line in lines {
            self.note(line);
        }
    }

    /// Warns about waypoint altitudes the aircraft is predicted to miss: climbs and descents
    /// steeper than its limits, at the airspeeds and in the wind now. On the ground the airspeed
    /// is unknown, so they are checked on the next engage in the air (every switch into GUIDED).
    fn check_altitudes(&mut self, nav: Option<Nav>) {
        let flying = nav.filter(|n| (n.ground - self.wind).speed_mps() >= MIN_FLYING_AIRSPEED_MPS);
        let Some(nav) = flying else {
            let plan = self.fms.plan();
            let changes = plan
                .windows(2)
                .any(|w| matches!((w[0].alt_m, w[1].alt_m), (Some(a), Some(b)) if a != b));
            if changes {
                self.note(
                    "Altitudes not checked against the climb and sink limits: not flying yet",
                );
            }
            return;
        };
        for miss in self.fms.altitude_misses(nav) {
            let (by_m, how, limit) = if miss.predicted_m > miss.due_m {
                (miss.predicted_m - miss.due_m, "high", "sink")
            } else {
                (miss.due_m - miss.predicted_m, "low", "climb")
            };
            self.note(format!(
                "WARNING: WP{} predicted at {:.0} m where {:.0} m is due, {by_m:.0} m {how}: \
                 steeper than the {limit} limit at this airspeed and wind",
                miss.wp, miss.predicted_m, miss.due_m
            ));
        }
    }

    /// Notes the battery reserve: on engaging, whatever it is; after that, when it becomes short
    /// and when it is met again.
    fn watch_reserve(&mut self, reserve: Option<Reserve>) {
        let Some(r) = reserve else {
            return;
        };
        let short = match self.reserve_short {
            // Short until a minute of hold is possible again.
            Some(true) => r.hold_s < RESERVE_MET_AGAIN_S,
            _ => r.is_short(),
        };
        let line = format!(
            "{:.0} mAh left at home after the route and the way back, reserve {:.0} mAh ({:.0}%)",
            r.at_home_mah,
            r.reserve_mah,
            self.reserve * 100.0
        );
        let message = match (self.reserve_short, short) {
            (None, false) => Some(format!("Battery: {line}: hold up to {}", minutes(r.hold_s))),
            (None | Some(false), true) => Some(format!(
                "WARNING: Battery: {line}, {:.0} mAh short: shorten the route or come back",
                r.reserve_mah - r.at_home_mah
            )),
            (Some(true), false) => Some(format!(
                "Battery: the reserve is met again, {line}: hold up to {}",
                minutes(r.hold_s)
            )),
            (Some(false), false) | (Some(true), true) => None,
        };
        self.reserve_short = Some(short);
        if let Some(message) = message {
            self.note(message);
        }
    }

    fn engage(&mut self, now: Instant) {
        // `match` is an expression: each arm gives the message, noted once below.
        let engage = self.fms.engage(self.fresh_nav(now));
        self.waiting_for_position = engage == Engage::NoPosition;
        let message = match engage {
            Engage::Started {
                legs,
                entry_turn_deg,
            } => match entry_turn_deg {
                Some(turn) => format!(
                    "Route started: {} turn {:.0}° onto direct to waypoint 1, {legs} legs",
                    if turn > 0.0 { "right" } else { "left" },
                    turn.abs()
                ),
                None => format!("Route started: direct to waypoint 1, {legs} legs"),
            },
            Engage::Resumed { leg, legs } => format!("Resuming leg {leg}/{legs}"),
            // The download requested with every engage brings the final word.
            Engage::NoWaypoints => "No waypoints yet: checking the mission".to_string(),
            Engage::NoPosition => "No position: the route starts when there is one".to_string(),
        };
        self.note(message);
        // Compared from here on: a resumed route too, as the old times no longer apply.
        let nav = self.fresh_nav(now);
        self.eta_check = match engage {
            Engage::Started { .. } | Engage::Resumed { .. } => nav
                .and_then(|n| self.fms.predict(n))
                .map(|p| (EtaCheck::new(&p), now)),
            Engage::NoWaypoints | Engage::NoPosition => None,
        };
        self.leg_check = self.eta_check.clone();
        if matches!(engage, Engage::Started { .. } | Engage::Resumed { .. }) {
            self.check_altitudes(nav);
            // Judged afresh, and noted either way.
            self.reserve_short = None;
            self.watch_reserve(nav.and_then(|n| self.fms.reserve(n)));
        }
    }

    /// The last position, if it is recent enough to steer by.
    fn fresh_nav(&self, now: Instant) -> Option<Nav> {
        // `filter` keeps the value only if the test passes, like `x if test(x) else None`.
        self.nav
            .filter(|&(_, at)| now.saturating_duration_since(at) < POSITION_TIMEOUT)
            .map(|(nav, _)| nav)
    }

    /// One control cycle: guidance from the latest position, sent if the FMS is in control,
    /// then a snapshot for the web CDU.
    pub fn tick(&mut self, now: Instant) -> Result<()> {
        // The pilot selected GUIDED before there was a position (no 3D fix, or a stale one).
        if self.guided && self.waiting_for_position && self.fresh_nav(now).is_some() {
            self.engage(now);
        }
        let output = match self.fresh_nav(now) {
            Some(nav) => {
                if self.position_lost {
                    self.position_lost = false;
                    self.note("Position back");
                }
                self.steer(nav, now)?
            }
            None => {
                if let Some((_, at)) = self.nav
                    && !self.position_lost
                {
                    self.position_lost = true;
                    self.note(format!(
                        "No position for {:.1} s: not commanding, ArduPlane keeps the last targets",
                        now.saturating_duration_since(at).as_secs_f64()
                    ));
                }
                None
            }
        };
        self.publish(output, now);
        Ok(())
    }

    /// Guidance for `nav`, sent while GUIDED, and printed.
    fn steer(&mut self, nav: Nav, now: Instant) -> Result<Option<Output>> {
        let status = format!(
            "alt {:5.1} m | gs {:4.1} m/s | flying {:5.1}° | wind {:3.0}°/{:4.1} m/s",
            nav.alt_m,
            nav.ground.speed_mps(),
            nav.ground.track_deg(),
            // The direction the wind comes from, as reported.
            lnav::wrap_360(nav.wind.track_deg() + 180.0),
            nav.wind.speed_mps(),
        );

        // The phases only move on while the FMS is in control.
        let output = self.fms.update(nav, self.guided);
        if self.fms.phase().name() != self.phase_name {
            self.phase_name = self.fms.phase().name();
            // The message is built first: `self.fms.phase()` borrows `self`, and that borrow
            // must end before `note` may change `self`.
            let message = match self.fms.phase() {
                Phase::Hold { .. } => "Route complete: holding at the last waypoint".to_string(),
                other => format!("Phase: {}", other.name()),
            };
            self.note(message);
        }
        self.note_waypoints_reached(nav, now);
        let label = phase_label(self.fms.phase());
        let Some(out) = output else {
            println!("    {label} | {status}");
            return Ok(None);
        };
        let (g, v) = (out.lateral, out.vertical);
        if self.guided {
            let course = guided::change_course(self.target_system, g.course_deg, self.max_bank_deg);
            self.connection.send(&self.me, &course)?;
            let altitude = guided::change_altitude(self.target_system, v);
            self.connection.send(&self.me, &altitude)?;
            // Only if the mission sets one: otherwise ArduPlane keeps its cruise airspeed.
            if let Some(airspeed) = out.airspeed_mps {
                let speed = guided::change_speed(self.target_system, airspeed);
                self.connection.send(&self.me, &speed)?;
            }
        }
        // Time to the next waypoint and to the end of the route; predicted once a tick, as the
        // reserve needs it too.
        let prediction = self.fms.predict(nav);
        let reserve = match &prediction {
            Some(p) => p.reserve(),
            None => self.fms.reserve(nav),
        };
        self.watch_reserve(reserve);
        let hold = reserve.map_or(String::new(), |r| {
            format!(", hold {}", minutes(r.hold_s.max(0.0)))
        });
        let eta = match &prediction {
            Some(p) => p.waypoints.first().map(|next| {
                // At the end: what is left, else what is used.
                let battery = match (p.left_mah(), p.used_mah()) {
                    (Some(left), _) => format!(", {left:.0} mAh left"),
                    (None, Some(used)) => format!(", {used:.0} mAh used"),
                    (None, None) => String::new(),
                };
                format!(
                    " | WP{} in {:3.0} s, end {:4.0} s{battery}{hold}",
                    next.index, next.time_s, p.time_s
                )
            }),
            // In the hold: how much longer it may last.
            None => {
                reserve.map(|r| format!(" | hold {} to the reserve", minutes(r.hold_s.max(0.0))))
            }
        }
        .unwrap_or_default();
        println!(
            "{} {label} | cross-track {:7.1} m | remaining {:7.1} m | course {:5.1}° | {:<7} {:4.0} m{}{eta} | {status}",
            if self.guided { "CMD" } else { "   " },
            g.cross_track_m,
            g.remaining_m,
            g.course_deg,
            format!("{:?}", v.mode).to_uppercase(),
            v.alt_m,
            out.airspeed_mps
                .map_or(String::new(), |s| format!(" | airspeed {s:4.1} m/s")),
        );
        Ok(Some(out))
    }

    /// Hands the web CDU a fresh snapshot. `send_replace` never blocks and works without a
    /// receiver, so the web server can neither slow down nor stop the control loop.
    fn publish(&self, output: Option<Output>, now: Instant) {
        let mut snapshot = Snapshot::of_fms(
            &self.fms,
            phase_label(self.fms.phase()).trim().to_string(),
            self.nav.map(|(nav, _)| nav),
        );
        snapshot.guided = self.guided;
        snapshot.aircraft = self.nav.map(|(nav, at)| web::Aircraft {
            lat: nav.position.lat,
            lon: nav.position.lon,
            alt_m: nav.alt_m,
            track_deg: nav.ground.track_deg(),
            groundspeed_mps: nav.ground.speed_mps(),
            age_s: now.saturating_duration_since(at).as_secs_f64(),
        });
        snapshot.wind = Some(web::Wind::from_velocity(self.wind));
        snapshot.lateral = output.map(|o| o.lateral.into());
        snapshot.vertical = output.map(|o| o.vertical.into());
        snapshot.airspeed_cmd_mps = output.and_then(|o| o.airspeed_mps);
        // `iter().cloned()` copies each entry; the log itself stays here.
        snapshot.log = self.log.iter().cloned().collect();
        self.web.send_replace(snapshot);
    }
}

/// What a downloaded mission contains, one line per fact.
fn describe_plan(plan: &Plan) -> Vec<String> {
    let altitudes: Vec<String> = plan
        .waypoints
        .iter()
        .map(|wp| wp.alt_m.map_or("-".to_string(), |a| format!("{a:.0}")))
        .collect();
    let mut lines = vec![format!(
        "Mission: {} route waypoints, altitudes above home: {} m",
        plan.waypoints.len(),
        altitudes.join(", ")
    )];
    // Each speed and the waypoint whose leg it starts on.
    let mut speeds = Vec::new();
    let mut last = None;
    for (i, wp) in plan.waypoints.iter().enumerate() {
        if wp.speed_mps != last {
            last = wp.speed_mps;
            if let Some(s) = wp.speed_mps {
                speeds.push(format!("{s:.0} m/s to WP{}", i + 1));
            }
        }
    }
    if !speeds.is_empty() {
        lines.push(format!("  airspeeds: {}", speeds.join(", then ")));
    }
    for (seq, command) in &plan.skipped {
        lines.push(format!("  item {seq} skipped: {command:?}"));
    }
    for seq in &plan.no_altitude {
        lines.push(format!(
            "  item {seq}: altitude above terrain is not supported, ignored"
        ));
    }
    lines
}

/// The phase and where in it, for the status line.
fn phase_label(phase: &Phase) -> String {
    match phase {
        Phase::Enroute { route: r, .. } => format!(
            "{} {} {}/{}",
            phase.name(),
            if r.is_turning() { "turn" } else { "leg " },
            r.leg_number(),
            r.leg_count()
        ),
        _ => format!("{:<16}", phase.name()),
    }
}

/// "12 min", or "45 s" under two minutes.
fn minutes(s: f64) -> String {
    if s < 120.0 {
        format!("{s:.0} s")
    } else {
        format!("{:.0} min", s / 60.0)
    }
}
