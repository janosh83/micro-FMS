//! Startup check of ArduPilot's settings. The FMS warns about failsafe settings that would leave
//! the plane following it after a lost RC link or ground station, about firmware without the
//! guided commands it flies with, and about `fms.toml` values that should mirror a parameter but
//! differ. It only warns: the pilot decides.
//!
//! The MAVLink parameter protocol, one parameter at a time:
//!   FMS -> PARAM_REQUEST_READ(name)      ArduPilot -> PARAM_VALUE(name, value)
//! ArduPilot 4.7 answers a name it doesn't have with PARAM_ERROR; older versions don't answer.
//! Values come as `f32` whatever the parameter's type; these are all small integers.
//!
//! What ArduPlane 4.7.3 does with them (checked in its source, see `docs/testing.md`):
//! - `FS_LONG_ACTN` 0 = "continue": a long failsafe (RC or GCS lost) in GUIDED keeps GUIDED.
//! - `THR_FAILSAFE` 0 = RC loss is not detected; 2 = detected, but no failsafe action.
//! - The GCS failsafe counts heartbeats only from system IDs `MAV_GCS_SYSID`..`MAV_GCS_SYSID_HI`
//!   (just `MAV_GCS_SYSID` if `_HI` is lower). Before 4.7 the parameter was `SYSID_MYGCS`.
//! - `FS_GCS_ENABL` 0 = no GCS failsafe, 3 = in AUTO only.
//! - The `GUIDED_` parameters (`GUIDED_P`, ...) exist only in firmware built with the guided
//!   heading, altitude and speed commands (`AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED`). Builds for
//!   boards with little flash leave them out (`minimize_common.inc`), and then the commands are
//!   answered `UNSUPPORTED`. Reading `GUIDED_P` tells without sending a flight command.
//! - `TECS_SINK_MAX` and `TECS_CLMB_MAX` (abbreviated: names have at most 16 characters) are
//!   the fastest ArduPlane sinks and climbs; `ROLL_LIMIT_DEG` caps the bank the FMS asks.
//! - `AIRSPEED_CRUISE` is flown where the mission sets no speed; `MAV_CMD_GUIDED_CHANGE_SPEED`
//!   fails outside `AIRSPEED_MIN`..`AIRSPEED_MAX`, and the plane keeps its speed. Before 4.5
//!   they were `TRIM_ARSPD_CM` (in cm/s), `ARSPD_FBW_MIN` and `ARSPD_FBW_MAX`.
//! - `BATT_MONITOR` 0 = no battery monitor (no `BATTERY_STATUS` worth having); `BATT_CAPACITY`
//!   is the pack's capacity in mAh, 0 if not set.

use crate::clock::Clock;
use crate::link::{Result, exchange};
use mavlink::dialects::ardupilotmega::{MavMessage, PARAM_REQUEST_READ_DATA};
use mavlink::{MavConnection, MavHeader};
use std::sync::mpsc::Receiver;

/// The settings read; `None` where the aircraft has no such parameter or did not answer.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct Failsafe {
    pub long_action: Option<i32>,
    pub gcs_enable: Option<i32>,
    pub rc_failsafe: Option<i32>,
    pub gcs_sysid: Option<i32>,
    pub gcs_sysid_high: Option<i32>,
}

/// The parameters behind the guided commands; `None` where missing or not answered. Kept as the
/// `f32` the aircraft sends, so they print as it has them (4.2, not 4.199999809265137).
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct Guided {
    /// Whether it is missing or only not answered matters here: see `Lookup`.
    pub guided_p: Lookup,
    pub sink_max_mps: Option<f32>,
    pub climb_max_mps: Option<f32>,
    pub roll_limit_deg: Option<f32>,
}

/// ArduPlane's airspeeds, m/s; `None` where not read.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct Airspeed {
    pub cruise_mps: Option<f32>,
    pub min_mps: Option<f32>,
    pub max_mps: Option<f32>,
}

/// How a parameter request went.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub enum Lookup {
    Value(f32),
    /// ArduPilot said it has no such parameter (`PARAM_ERROR`).
    Missing,
    /// No reply: firmware before 4.7 does this for a missing parameter, but so would a log
    /// replayed from before the FMS asked for it.
    #[default]
    NoAnswer,
}

impl Lookup {
    pub fn value(self) -> Option<f32> {
        match self {
            Lookup::Value(v) => Some(v),
            _ => None,
        }
    }
}

/// Everything read at startup and on each switch into GUIDED.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct Params {
    pub failsafe: Failsafe,
    pub guided: Guided,
    pub airspeed: Airspeed,
    pub battery: Battery,
}

/// The first battery monitor's settings.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct Battery {
    pub monitor: Option<i32>,
    /// `None` if not read or not set (0).
    pub capacity_mah: Option<f32>,
}

/// The `fms.toml` values that mirror a parameter, to compare with it.
#[derive(Debug, Clone, Copy)]
pub struct Expected {
    /// `heading_gain`, for `GUIDED_P`.
    pub heading_gain: f64,
    /// `sink_limit_mps`, for `TECS_SINK_MAX`.
    pub sink_limit_mps: f64,
    /// `climb_limit_mps`, for `TECS_CLMB_MAX`.
    pub climb_limit_mps: f64,
    /// `max_bank_deg`, at most `ROLL_LIMIT_DEG`.
    pub max_bank_deg: f64,
}

/// What `check` found: one line to show always, and the warnings.
#[derive(Debug, PartialEq)]
pub struct Check {
    pub summary: String,
    pub warnings: Vec<String>,
}

/// Whether `message` (from ArduPilot itself) answers a parameter request.
pub fn is_reply(message: &MavMessage) -> bool {
    matches!(
        message,
        MavMessage::PARAM_VALUE(_) | MavMessage::PARAM_ERROR(_)
    )
}

/// Reads the settings. An error only if the aircraft answered none of the requests.
pub fn read(
    connection: &impl MavConnection<MavMessage>,
    replies: &Receiver<MavMessage>,
    me: &MavHeader,
    target_system: u8,
    clock: Clock,
) -> Result<Params> {
    // Replies left over from earlier requests, or ArduPilot announcing a parameter that a ground
    // station set, would be taken for answers.
    while replies.try_recv().is_ok() {}
    let mut answered = false;
    // A closure that changes `answered` must be `mut`; `?` inside it returns from the closure.
    // The first of `names` the aircraft has.
    let mut lookup = |names: &[&str]| -> Result<Lookup> {
        let mut result = Lookup::NoAnswer;
        for name in names {
            match read_one(connection, replies, me, target_system, clock, name)? {
                Some(Some(value)) => {
                    answered = true;
                    return Ok(Lookup::Value(value));
                }
                Some(None) => {
                    answered = true;
                    result = Lookup::Missing;
                }
                None => {}
            }
        }
        Ok(result)
    };
    // The failsafe settings are small integers. `Option::map` applies a function inside `Some`,
    // like a Python `None if v is None else round(v)`.
    let mut int = |names: &[&str]| -> Result<Option<i32>> {
        Ok(lookup(names)?.value().map(|v| v.round() as i32))
    };
    let failsafe = Failsafe {
        long_action: int(&["FS_LONG_ACTN"])?,
        gcs_enable: int(&["FS_GCS_ENABL"])?,
        rc_failsafe: int(&["THR_FAILSAFE"])?,
        gcs_sysid: int(&["MAV_GCS_SYSID", "SYSID_MYGCS"])?,
        gcs_sysid_high: int(&["MAV_GCS_SYSID_HI"])?,
    };
    let guided = Guided {
        guided_p: lookup(&["GUIDED_P"])?,
        sink_max_mps: lookup(&["TECS_SINK_MAX"])?.value(),
        climb_max_mps: lookup(&["TECS_CLMB_MAX"])?.value(),
        roll_limit_deg: lookup(&["ROLL_LIMIT_DEG"])?.value(),
    };
    // `match` on the `Option`: the old name only if the new one is not there, as its unit
    // differs (cm/s).
    let cruise_mps = match lookup(&["AIRSPEED_CRUISE"])?.value() {
        Some(v) => Some(v),
        None => lookup(&["TRIM_ARSPD_CM"])?.value().map(|cm| cm / 100.0),
    };
    let airspeed = Airspeed {
        cruise_mps,
        min_mps: lookup(&["AIRSPEED_MIN", "ARSPD_FBW_MIN"])?.value(),
        max_mps: lookup(&["AIRSPEED_MAX", "ARSPD_FBW_MAX"])?.value(),
    };
    let battery = Battery {
        // Not `int(..)`: that closure borrows `lookup` for as long as it is used, and using it
        // here would stretch that over every `lookup(..)` call above.
        monitor: lookup(&["BATT_MONITOR"])?.value().map(|v| v.round() as i32),
        // `filter` keeps the value only if the test passes: 0 means "not set".
        capacity_mah: lookup(&["BATT_CAPACITY"])?.value().filter(|&c| c > 0.0),
    };
    if !answered {
        return Err("no reply from the aircraft".into());
    }
    Ok(Params {
        failsafe,
        guided,
        airspeed,
        battery,
    })
}

/// One parameter: `Some(Some(value))`, `Some(None)` if ArduPilot says it has no such parameter,
/// `None` if it did not answer (which older versions also do for a missing parameter).
fn read_one(
    connection: &impl MavConnection<MavMessage>,
    replies: &Receiver<MavMessage>,
    me: &MavHeader,
    target_system: u8,
    clock: Clock,
    name: &str,
) -> Result<Option<Option<f32>>> {
    let request = MavMessage::PARAM_REQUEST_READ(PARAM_REQUEST_READ_DATA {
        target_system,
        target_component: 1,
        param_id: name.into(),
        // -1: find it by name, not by number.
        param_index: -1,
    });
    // `to_str` stops at the first zero byte; a name of 16 characters has none.
    exchange(connection, replies, me, clock, &request, |m| match m {
        MavMessage::PARAM_VALUE(p) if p.param_id.to_str() == Ok(name) => Some(Some(p.param_value)),
        MavMessage::PARAM_ERROR(e) if e.param_id.to_str() == Ok(name) => Some(None),
        _ => None,
    })
}

/// Checks the settings for flying with the FMS, which sends as system `fms_system_id`.
pub fn check(f: &Failsafe, fms_system_id: u8) -> Check {
    let mut warnings = Vec::new();
    match f.long_action {
        Some(0) => warnings.push(
            "FS_LONG_ACTN = 0 (continue): after losing RC or the ground station in GUIDED, the \
             plane keeps following the FMS. Set 1 (RTL)."
                .to_string(),
        ),
        None => warnings.push("FS_LONG_ACTN not read: the long failsafe action is unknown".into()),
        Some(_) => {}
    }
    match f.rc_failsafe {
        Some(0) => warnings.push("THR_FAILSAFE = 0: a lost RC link is not detected".into()),
        Some(2) => warnings.push("THR_FAILSAFE = 2: a lost RC link triggers no failsafe".into()),
        None => warnings.push("THR_FAILSAFE not read: RC failsafe unknown".into()),
        Some(_) => {}
    }
    if let Some(low) = f.gcs_sysid {
        let high = f.gcs_sysid_high.unwrap_or(0);
        let id = i32::from(fms_system_id);
        let is_gcs = if high <= low {
            id == low
        } else {
            (low..=high).contains(&id)
        };
        if is_gcs {
            warnings.push(format!(
                "Ground station IDs include the FMS's system ID {id}: its messages could keep the \
                 GCS failsafe from triggering. Set MAV_GCS_SYSID to the ground station's ID (255)."
            ));
        }
    }

    let summary = format!(
        "Failsafe: long action {}, RC failsafe {}, GCS failsafe {}, ground station ID {}",
        describe(f.long_action, |v| match v {
            0 => "continue",
            1 => "RTL",
            2 => "glide",
            3 => "parachute",
            4 => "AUTO",
            5 => "AUTOLAND",
            _ => "unknown",
        }),
        describe(f.rc_failsafe, |v| match v {
            0 => "off",
            1 => "on",
            2 => "on without action",
            _ => "unknown",
        }),
        describe(f.gcs_enable, |v| match v {
            0 => "off",
            1 => "heartbeat",
            2 => "heartbeat or radio",
            3 => "AUTO only",
            _ => "unknown",
        }),
        match (f.gcs_sysid, f.gcs_sysid_high) {
            (Some(low), Some(high)) if high > low => format!("{low}-{high}"),
            (Some(low), _) => low.to_string(),
            (None, _) => "not read".to_string(),
        },
    );
    Check { summary, warnings }
}

/// Checks the guided commands' parameters against the `fms.toml` values that mirror them.
pub fn check_guided(g: &Guided, expected: &Expected) -> Check {
    let mut warnings = Vec::new();
    match g.guided_p {
        Lookup::Missing => warnings.push(
            "GUIDED_P missing: this firmware has no guided heading and altitude commands (a build \
             for a board with little flash?), so the FMS cannot steer. Use a full ArduPlane build."
                .to_string(),
        ),
        Lookup::NoAnswer => warnings.push(
            "GUIDED_P not answered: the guided commands are not checked. Firmware before 4.7 \
             does not answer for a missing parameter: then it has no guided commands."
                .to_string(),
        ),
        Lookup::Value(p) if differs(p, expected.heading_gain) => warnings.push(format!(
            "GUIDED_P = {p} but heading_gain = {} in fms.toml: arcs get the wrong lead. \
             Set heading_gain = {p}.",
            expected.heading_gain
        )),
        Lookup::Value(_) => {}
    }
    if let Some(sink) = g.sink_max_mps
        && differs(sink, expected.sink_limit_mps)
    {
        warnings.push(format!(
            "TECS_SINK_MAX = {sink} but sink_limit_mps = {} in fms.toml: steep descents are \
             judged wrongly. Set sink_limit_mps = {sink}.",
            expected.sink_limit_mps
        ));
    }
    if let Some(climb) = g.climb_max_mps
        && differs(climb, expected.climb_limit_mps)
    {
        warnings.push(format!(
            "TECS_CLMB_MAX = {climb} but climb_limit_mps = {} in fms.toml: climbs are predicted \
             wrongly. Set climb_limit_mps = {climb}.",
            expected.climb_limit_mps
        ));
    }
    if let Some(roll) = g.roll_limit_deg
        && f64::from(roll) < expected.max_bank_deg
    {
        warnings.push(format!(
            "ROLL_LIMIT_DEG = {roll} is below max_bank_deg = {} in fms.toml: ArduPlane banks at \
             most {roll}°, so turns planned for more trail.",
            expected.max_bank_deg
        ));
    }
    let number =
        |v: Option<f32>, unit: &str| v.map_or("not read".to_string(), |v| format!("{v}{unit}"));
    let summary = format!(
        "Guided commands: {}, TECS_SINK_MAX {}, TECS_CLMB_MAX {}, ROLL_LIMIT_DEG {}",
        match g.guided_p {
            Lookup::Value(p) => format!("present (GUIDED_P {p})"),
            Lookup::Missing => "missing (no GUIDED_P)".to_string(),
            Lookup::NoAnswer => "not checked (GUIDED_P not answered)".to_string(),
        },
        number(g.sink_max_mps, " m/s"),
        number(g.climb_max_mps, " m/s"),
        number(g.roll_limit_deg, "°"),
    );
    Check { summary, warnings }
}

/// The airspeeds: a summary, and a warning if the cruise airspeed, which the predictions use,
/// is unknown.
pub fn check_airspeed(a: &Airspeed) -> Check {
    let mut warnings = Vec::new();
    if a.cruise_mps.is_none() {
        warnings.push(
            "AIRSPEED_CRUISE not read: legs without a mission speed are predicted at the current \
             airspeed"
                .to_string(),
        );
    }
    let number = |v: Option<f32>| v.map_or("?".to_string(), |v| v.to_string());
    let summary = format!(
        "Airspeed: cruise {} m/s, range {}-{} m/s",
        number(a.cruise_mps),
        number(a.min_mps),
        number(a.max_mps)
    );
    Check { summary, warnings }
}

/// The battery: a summary, and warnings if the predictions cannot say what is left.
pub fn check_battery(b: &Battery) -> Check {
    let mut warnings = Vec::new();
    if b.monitor == Some(0) {
        warnings
            .push("BATT_MONITOR = 0: no battery monitor, so no battery predictions".to_string());
    } else if b.capacity_mah.is_none() {
        warnings.push(
            "BATT_CAPACITY not read or 0: the charge used is predicted, not what is left"
                .to_string(),
        );
    }
    let summary = format!(
        "Battery: monitor {}, capacity {} mAh",
        b.monitor.map_or("?".to_string(), |m| m.to_string()),
        b.capacity_mah.map_or("?".to_string(), |c| c.to_string())
    );
    Check { summary, warnings }
}

/// Warnings for the mission's airspeeds outside ArduPlane's range: it refuses them, and the plane
/// keeps the speed it had. `speeds` is the airspeed for the leg to each waypoint, in plan order,
/// as `mission` gives it (each speed change carries on to the waypoints after it); one warning
/// per change. An end of the range not read is not checked.
pub fn speeds_out_of_range(a: &Airspeed, speeds: &[Option<f64>]) -> Vec<String> {
    let mut warnings = Vec::new();
    let mut previous = None;
    for (i, &speed) in speeds.iter().enumerate() {
        // Only where a new speed starts.
        if speed == previous {
            continue;
        }
        previous = speed;
        let Some(v) = speed else { continue };
        let problem = match (a.min_mps, a.max_mps) {
            (Some(min), _) if v < f64::from(min) => Some(format!("below AIRSPEED_MIN {min}")),
            (_, Some(max)) if v > f64::from(max) => Some(format!("above AIRSPEED_MAX {max}")),
            _ => None,
        };
        if let Some(problem) = problem {
            warnings.push(format!(
                "Airspeed {v} m/s from WP{} is {problem} m/s: ArduPlane refuses it and keeps \
                 its speed",
                i + 1
            ));
        }
    }
    warnings
}

/// More than rounding apart: `a` came as `f32`.
fn differs(a: f32, b: f64) -> bool {
    let a = f64::from(a);
    (a - b).abs() > 1e-3 * a.abs().max(b.abs()).max(1.0)
}

/// `"1 (RTL)"`, or `"not read"`. `name` is a function given as an argument, as in Python.
fn describe(value: Option<i32>, name: fn(i32) -> &'static str) -> String {
    value.map_or("not read".to_string(), |v| format!("{v} ({})", name(v)))
}

#[cfg(test)]
mod tests {
    use super::*;

    const SAFE: Failsafe = Failsafe {
        long_action: Some(1),
        gcs_enable: Some(1),
        rc_failsafe: Some(1),
        gcs_sysid: Some(255),
        gcs_sysid_high: Some(0),
    };

    #[test]
    fn safe_settings_give_no_warning() {
        let check = check(&SAFE, 1);
        assert_eq!(check.warnings, Vec::<String>::new());
        assert_eq!(
            check.summary,
            "Failsafe: long action 1 (RTL), RC failsafe 1 (on), GCS failsafe 1 (heartbeat), \
             ground station ID 255"
        );
    }

    #[test]
    fn arduplane_defaults_warn_about_continuing_in_guided() {
        let defaults = Failsafe {
            long_action: Some(0),
            gcs_enable: Some(0),
            ..SAFE
        };
        let check = check(&defaults, 1);
        assert_eq!(check.warnings.len(), 1);
        assert!(check.warnings[0].starts_with("FS_LONG_ACTN = 0"));
    }

    #[test]
    fn rc_failsafe_off_or_without_action_is_a_warning() {
        for value in [0, 2] {
            let f = Failsafe {
                rc_failsafe: Some(value),
                ..SAFE
            };
            assert_eq!(check(&f, 1).warnings.len(), 1, "THR_FAILSAFE {value}");
        }
    }

    #[test]
    fn fms_id_as_ground_station_is_a_warning() {
        let single = Failsafe {
            gcs_sysid: Some(1),
            ..SAFE
        };
        let range = Failsafe {
            gcs_sysid: Some(1),
            gcs_sysid_high: Some(255),
            ..SAFE
        };
        let other_range = Failsafe {
            gcs_sysid: Some(250),
            gcs_sysid_high: Some(255),
            ..SAFE
        };
        assert_eq!(check(&single, 1).warnings.len(), 1);
        assert_eq!(check(&range, 1).warnings.len(), 1);
        assert_eq!(check(&other_range, 1).warnings.len(), 0);
        assert!(
            check(&range, 1)
                .summary
                .ends_with("ground station ID 1-255")
        );
    }

    #[test]
    fn settings_not_read_are_said_so() {
        let check = check(&Failsafe::default(), 1);
        assert_eq!(check.warnings.len(), 2); // long action and RC failsafe unknown
        assert!(check.summary.contains("long action not read"));
        assert!(check.summary.ends_with("ground station ID not read"));
    }

    const EXPECTED: Expected = Expected {
        heading_gain: 5000.0,
        sink_limit_mps: 5.0,
        climb_limit_mps: 5.0,
        max_bank_deg: 30.0,
    };

    /// ArduPlane 4.7.3's defaults, as read from SITL (`f32` values).
    const DEFAULTS: Guided = Guided {
        guided_p: Lookup::Value(5000.0),
        sink_max_mps: Some(5.0),
        climb_max_mps: Some(5.0),
        roll_limit_deg: Some(45.0),
    };

    #[test]
    fn defaults_match_the_settings() {
        let check = check_guided(&DEFAULTS, &EXPECTED);
        assert_eq!(check.warnings, Vec::<String>::new());
        assert_eq!(
            check.summary,
            "Guided commands: present (GUIDED_P 5000), TECS_SINK_MAX 5 m/s, TECS_CLMB_MAX 5 m/s, \
             ROLL_LIMIT_DEG 45°"
        );
    }

    #[test]
    fn firmware_without_guided_commands_is_a_warning() {
        let g = Guided {
            guided_p: Lookup::Missing,
            ..DEFAULTS
        };
        let check = check_guided(&g, &EXPECTED);
        assert_eq!(check.warnings.len(), 1);
        assert!(check.warnings[0].starts_with("GUIDED_P missing"));
        assert!(check.summary.starts_with("Guided commands: missing"));
    }

    #[test]
    fn no_answer_is_not_taken_for_missing() {
        let g = Guided {
            guided_p: Lookup::NoAnswer,
            ..DEFAULTS
        };
        let check = check_guided(&g, &EXPECTED);
        assert!(check.warnings[0].starts_with("GUIDED_P not answered"));
        assert!(check.summary.starts_with("Guided commands: not checked"));
    }

    #[test]
    fn parameters_that_differ_from_fms_toml_are_warnings() {
        let g = Guided {
            guided_p: Lookup::Value(4000.0),
            sink_max_mps: Some(4.2),
            climb_max_mps: Some(3.5),
            roll_limit_deg: Some(25.0),
        };
        let warnings = check_guided(&g, &EXPECTED).warnings;
        assert_eq!(warnings.len(), 4, "{warnings:?}");
        assert!(warnings[0].ends_with("Set heading_gain = 4000."));
        assert!(warnings[1].ends_with("Set sink_limit_mps = 4.2."));
        assert!(warnings[2].ends_with("Set climb_limit_mps = 3.5."));
        assert!(warnings[3].starts_with("ROLL_LIMIT_DEG = 25 is below"));
    }

    /// ArduPlane 4.7.3's SITL plane, as read from it (`fms-0031.tlog`).
    const SITL_AIRSPEED: Airspeed = Airspeed {
        cruise_mps: Some(22.0),
        min_mps: Some(10.0),
        max_mps: Some(30.0),
    };

    #[test]
    fn airspeeds_are_summed_up() {
        let check = check_airspeed(&SITL_AIRSPEED);
        assert!(check.warnings.is_empty());
        assert_eq!(check.summary, "Airspeed: cruise 22 m/s, range 10-30 m/s");
        let unknown = check_airspeed(&Airspeed::default());
        assert_eq!(unknown.summary, "Airspeed: cruise ? m/s, range ?-? m/s");
        assert!(unknown.warnings[0].starts_with("AIRSPEED_CRUISE not read"));
    }

    #[test]
    fn the_battery_is_summed_up() {
        // SITL: an analog monitor, 3300 mAh.
        let sitl = Battery {
            monitor: Some(4),
            capacity_mah: Some(3300.0),
        };
        let check = check_battery(&sitl);
        assert!(check.warnings.is_empty());
        assert_eq!(check.summary, "Battery: monitor 4, capacity 3300 mAh");
        let none = check_battery(&Battery {
            monitor: Some(0),
            capacity_mah: None,
        });
        assert!(none.warnings[0].starts_with("BATT_MONITOR = 0"), "{none:?}");
        let unknown = check_battery(&Battery::default());
        assert_eq!(unknown.summary, "Battery: monitor ?, capacity ? mAh");
        assert!(unknown.warnings[0].starts_with("BATT_CAPACITY not read"));
    }

    #[test]
    fn speeds_outside_the_range_are_warned_once_per_change() {
        let speeds = [
            None,
            Some(8.0),
            Some(8.0),
            Some(20.0),
            Some(35.0),
            Some(35.0),
        ];
        let warnings = speeds_out_of_range(&SITL_AIRSPEED, &speeds);
        assert_eq!(warnings.len(), 2, "{warnings:?}");
        assert!(warnings[0].starts_with("Airspeed 8 m/s from WP2 is below AIRSPEED_MIN 10"));
        assert!(warnings[1].starts_with("Airspeed 35 m/s from WP5 is above AIRSPEED_MAX 30"));
        // Within the range, or no range known: nothing.
        assert!(speeds_out_of_range(&SITL_AIRSPEED, &[Some(16.0), Some(28.0)]).is_empty());
        assert!(speeds_out_of_range(&Airspeed::default(), &speeds).is_empty());
    }

    #[test]
    fn f32_rounding_is_not_a_difference() {
        let g = Guided {
            sink_max_mps: Some(4.2),
            ..DEFAULTS
        };
        let expected = Expected {
            sink_limit_mps: 4.2,
            ..EXPECTED
        };
        assert!(check_guided(&g, &expected).warnings.is_empty());
    }
}
