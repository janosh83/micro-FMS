//! Startup check of ArduPilot's failsafe settings: the FMS warns about settings that would leave
//! the plane following it after a lost RC link or ground station. It only warns: the pilot decides.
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

/// Reads the failsafe settings. An error only if the aircraft answered none of the requests.
pub fn read(
    connection: &impl MavConnection<MavMessage>,
    replies: &Receiver<MavMessage>,
    me: &MavHeader,
    target_system: u8,
    clock: Clock,
) -> Result<Failsafe> {
    // Replies left over from earlier requests, or ArduPilot announcing a parameter that a ground
    // station set, would be taken for answers.
    while replies.try_recv().is_ok() {}
    let mut answered = false;
    // A closure that changes `answered` must be `mut`; `?` inside it returns from the closure.
    let mut get = |names: &[&str]| -> Result<Option<i32>> {
        for name in names {
            if let Some(reply) = read_one(connection, replies, me, target_system, clock, name)? {
                answered = true;
                if let Some(value) = reply {
                    return Ok(Some(value.round() as i32));
                }
            }
        }
        Ok(None)
    };
    let failsafe = Failsafe {
        long_action: get(&["FS_LONG_ACTN"])?,
        gcs_enable: get(&["FS_GCS_ENABL"])?,
        rc_failsafe: get(&["THR_FAILSAFE"])?,
        gcs_sysid: get(&["MAV_GCS_SYSID", "SYSID_MYGCS"])?,
        gcs_sysid_high: get(&["MAV_GCS_SYSID_HI"])?,
    };
    if !answered {
        return Err("no reply from the aircraft".into());
    }
    Ok(failsafe)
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
}
