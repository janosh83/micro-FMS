//! GUIDED-mode commands for ArduPlane. Builds messages only; sending them is up to the caller.
//!
//! Checked against the ArduPlane source (`GCS_MAVLink_Plane.cpp`, `mode_guided.cpp`):
//! - `MAV_CMD_GUIDED_CHANGE_HEADING` is accepted only as `COMMAND_INT`, only in GUIDED.
//! - param2 must be in [0, 360); 360.0 itself is DENIED.
//! - param3 is a centripetal acceleration in m/s². ArduPlane turns it into a bank limit,
//!   `atan(a / g)`, capped by `ROLL_LIMIT_DEG`. Values below 0.05 become 0.05 (a 0.3° bank).
//! - Every command resets the heading controller's integrator, so don't send it too often.
//! - Any mode change clears the target; it has no timeout otherwise.
//! - `MAV_CMD_GUIDED_CHANGE_ALTITUDE`: likewise `COMMAND_INT` only, GUIDED only, cleared by a mode
//!   change. `z` is the altitude in the command's frame (relative, absolute and terrain frames all
//!   work); 0 and -1 are DENIED. param3 is called a rate in m/s (0 = as fast as possible), but
//!   ArduPlane places its altitude demand `rate × (time since its last update)` beyond the
//!   *current* altitude on every update, so a few m/s puts it only centimeters away and the
//!   aircraft barely moves (seen in SITL: 0.6 m/s sink with 6 m/s). We send 0, which makes the
//!   demand the target itself, and shape descents by moving the target instead.
//! - `MAV_CMD_GUIDED_CHANGE_SPEED`: likewise. param1 must be `SPEED_TYPE_AIRSPEED` (a groundspeed
//!   is DENIED), param2 the airspeed in m/s, FAILED outside `AIRSPEED_MIN`..`AIRSPEED_MAX`.
//!   param3 is the acceleration in m/s², 0 = as fast as possible. Without it GUIDED flies
//!   `AIRSPEED_CRUISE`; once set, it holds until a mode change. The same speed again is ignored.

use crate::lnav::{GRAVITY, wrap_360};
use crate::vnav;
use mavlink::dialects::ardupilotmega::{
    COMMAND_INT_DATA, HeadingType, MavCmd, MavFrame, MavMessage, SpeedType,
};

/// ArduPlane's `custom_mode` for GUIDED.
pub const PLANE_MODE_GUIDED: u32 = 15;

/// Centripetal acceleration in m/s² for a coordinated turn at `bank_deg`.
pub fn turn_accel(bank_deg: f64) -> f64 {
    GRAVITY * bank_deg.to_radians().tan()
}

/// Fly `course_deg` over the ground, banking at most `max_bank_deg`.
pub fn change_course(target_system: u8, course_deg: f64, max_bank_deg: f64) -> MavMessage {
    MavMessage::COMMAND_INT(COMMAND_INT_DATA {
        target_system,
        target_component: 1,
        command: MavCmd::MAV_CMD_GUIDED_CHANGE_HEADING,
        param1: HeadingType::HEADING_TYPE_COURSE_OVER_GROUND.to_raw() as f32,
        param2: wrap_360(course_deg) as f32,
        param3: turn_accel(max_bank_deg) as f32,
        ..Default::default()
    })
}

/// Fly at `airspeed_mps`, reaching it as fast as ArduPlane's speed and height control allows.
pub fn change_speed(target_system: u8, airspeed_mps: f64) -> MavMessage {
    MavMessage::COMMAND_INT(COMMAND_INT_DATA {
        target_system,
        target_component: 1,
        command: MavCmd::MAV_CMD_GUIDED_CHANGE_SPEED,
        param1: SpeedType::SPEED_TYPE_AIRSPEED.to_raw() as f32,
        param2: airspeed_mps as f32,
        param3: 0.0,
        ..Default::default()
    })
}

/// Fly at `target.alt_m` above home, at ArduPlane's own climb and sink limits.
pub fn change_altitude(target_system: u8, target: vnav::Target) -> MavMessage {
    MavMessage::COMMAND_INT(COMMAND_INT_DATA {
        target_system,
        target_component: 1,
        command: MavCmd::MAV_CMD_GUIDED_CHANGE_ALTITUDE,
        frame: MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT,
        param3: 0.0, // see the module notes
        z: target.alt_m as f32,
        ..Default::default()
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn altitude_command_fields() {
        let target = vnav::Target {
            alt_m: 80.0,
            mode: vnav::Mode::Descent,
        };
        let MavMessage::COMMAND_INT(c) = change_altitude(1, target) else {
            panic!("expected COMMAND_INT");
        };
        assert_eq!(c.command, MavCmd::MAV_CMD_GUIDED_CHANGE_ALTITUDE);
        assert_eq!(c.frame, MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT);
        assert_eq!((c.z, c.param3), (80.0, 0.0));
    }

    #[test]
    fn bank_35_is_about_6_9_m_s2() {
        assert!((turn_accel(35.0) - 6.87).abs() < 0.01);
    }

    #[test]
    fn course_command_fields() {
        let MavMessage::COMMAND_INT(c) = change_course(1, 360.0, 30.0) else {
            panic!("expected COMMAND_INT");
        };
        assert_eq!(c.command, MavCmd::MAV_CMD_GUIDED_CHANGE_HEADING);
        assert_eq!(c.param1, 0.0); // course over ground
        assert_eq!(c.param2, 0.0);
        assert!((c.param3 - 5.66).abs() < 0.01);
    }
}
