//! GUIDED-mode commands for ArduPlane. Builds messages only; sending them is up to the caller.
//!
//! Checked against the ArduPlane source (`GCS_MAVLink_Plane.cpp`, `mode_guided.cpp`):
//! - `MAV_CMD_GUIDED_CHANGE_HEADING` is accepted only as `COMMAND_INT`, only in GUIDED.
//! - param2 must be in [0, 360); 360.0 itself is DENIED.
//! - param3 is a centripetal acceleration in m/s². ArduPlane turns it into a bank limit,
//!   `atan(a / g)`, capped by `ROLL_LIMIT_DEG`. Values below 0.05 become 0.05 (a 0.3° bank).
//! - Every command resets the heading controller's integrator, so don't send it too often.
//! - Any mode change clears the target; it has no timeout otherwise.

use mavlink::dialects::ardupilotmega::{COMMAND_INT_DATA, HeadingType, MavCmd, MavMessage};

const GRAVITY: f64 = 9.80665;

/// ArduPlane's `custom_mode` for GUIDED.
pub const PLANE_MODE_GUIDED: u32 = 15;

/// Centripetal acceleration in m/s² for a coordinated turn at `bank_deg`.
pub fn turn_accel(bank_deg: f64) -> f64 {
    GRAVITY * bank_deg.to_radians().tan()
}

/// Wraps any angle into [0, 360). `rem_euclid` alone is not enough: for a tiny negative input
/// such as -1e-15 it rounds to exactly 360.0, which ArduPlane rejects.
pub fn wrap_360(deg: f64) -> f64 {
    let wrapped = deg.rem_euclid(360.0);
    if wrapped >= 360.0 { 0.0 } else { wrapped }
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bank_35_is_about_6_9_m_s2() {
        assert!((turn_accel(35.0) - 6.87).abs() < 0.01);
    }

    #[test]
    fn wrap_stays_below_360() {
        assert_eq!(wrap_360(-1e-15), 0.0);
        assert_eq!(wrap_360(360.0), 0.0);
        assert_eq!(wrap_360(-90.0), 270.0);
        assert_eq!(wrap_360(725.0), 5.0);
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
