//! Downloads ArduPilot's stored mission (as drawn in QGroundControl's Plan view) and turns it
//! into route waypoints. The FMS flies them itself in GUIDED; ArduPilot never flies them in AUTO.
//!
//! The MAVLink mission protocol, download direction:
//!   FMS -> MISSION_REQUEST_LIST          ArduPilot -> MISSION_COUNT(n)
//!   FMS -> MISSION_REQUEST_INT(seq)      ArduPilot -> MISSION_ITEM_INT(seq)   for seq in 0..n
//!   FMS -> MISSION_ACK(accepted)
//!
//! It runs in its own thread, so the FMS keeps steering during a download. The receiving thread
//! passes it ArduPilot's mission replies through a channel; it sends with the shared connection.

use crate::clock::Clock;
use crate::link::Result;
use crate::lnav::Point;
use crate::route::Waypoint;
use mavlink::dialects::ardupilotmega::{
    MISSION_ACK_DATA, MISSION_ITEM_INT_DATA, MISSION_REQUEST_INT_DATA, MISSION_REQUEST_LIST_DATA,
    MavCmd, MavFrame, MavMessage, MavMissionResult,
};
use mavlink::{MavConnection, MavHeader};
use std::sync::mpsc::{Receiver, RecvTimeoutError};
use std::time::Duration;

/// In clock time, like every duration here.
const REPLY_TIMEOUT: Duration = Duration::from_secs(1);
const ATTEMPTS: u32 = 3;

/// The route part of a mission: waypoints in order, plus what was left out and why.
#[derive(Debug, PartialEq)]
pub struct Plan {
    pub waypoints: Vec<Waypoint>,
    /// (sequence number, command) of items that are not route waypoints.
    pub skipped: Vec<(u16, MavCmd)>,
    /// Sequence numbers of waypoints whose altitude could not be used (terrain frames).
    pub no_altitude: Vec<u16>,
}

/// Whether `message` (from ArduPilot itself) belongs to a mission download.
pub fn is_reply(message: &MavMessage) -> bool {
    matches!(
        message,
        MavMessage::MISSION_COUNT(_) | MavMessage::MISSION_ITEM_INT(_)
    )
}

/// Downloads the whole mission from the aircraft. `replies` delivers ArduPilot's messages that
/// pass `is_reply`.
pub fn download(
    connection: &impl MavConnection<MavMessage>,
    replies: &Receiver<MavMessage>,
    me: &MavHeader,
    target_system: u8,
    clock: Clock,
) -> Result<Vec<MISSION_ITEM_INT_DATA>> {
    // Replies left over from an earlier, failed download would confuse this one.
    while replies.try_recv().is_ok() {}

    let list = MavMessage::MISSION_REQUEST_LIST(MISSION_REQUEST_LIST_DATA {
        target_system,
        target_component: 1,
    });
    let count = exchange(connection, replies, me, clock, &list, |m| match m {
        MavMessage::MISSION_COUNT(c) => Some(c.count),
        _ => None,
    })?;

    let mut items = Vec::with_capacity(usize::from(count));
    for seq in 0..count {
        let request = MavMessage::MISSION_REQUEST_INT(MISSION_REQUEST_INT_DATA {
            seq,
            target_system,
            target_component: 1,
        });
        let item = exchange(connection, replies, me, clock, &request, |m| match m {
            MavMessage::MISSION_ITEM_INT(item) if item.seq == seq => Some(item.clone()),
            _ => None,
        })?;
        items.push(item);
    }

    // Tells ArduPilot the transfer is complete; without it, it would resend the last item.
    let ack = MavMessage::MISSION_ACK(MISSION_ACK_DATA {
        target_system,
        target_component: 1,
        mavtype: MavMissionResult::MAV_MISSION_ACCEPTED,
    });
    connection.send(me, &ack)?;
    Ok(items)
}

/// Sends `request` and waits for the reply that `pick` accepts, resending on a timeout.
/// `pick` is a closure, like a Python lambda: it returns `Some(value)` for the reply we want.
fn exchange<T>(
    connection: &impl MavConnection<MavMessage>,
    replies: &Receiver<MavMessage>,
    me: &MavHeader,
    clock: Clock,
    request: &MavMessage,
    pick: impl Fn(&MavMessage) -> Option<T>,
) -> Result<T> {
    for _ in 0..ATTEMPTS {
        connection.send(me, request)?;
        let deadline = clock.now() + REPLY_TIMEOUT;
        loop {
            // `recv_timeout` sleeps until a message arrives or the time is up, like
            // `queue.get(timeout=...)` in Python.
            let left = deadline.saturating_duration_since(clock.now());
            match replies.recv_timeout(clock.real_time(left)) {
                Ok(message) => {
                    if let Some(value) = pick(&message) {
                        return Ok(value);
                    }
                }
                Err(RecvTimeoutError::Timeout) => break, // resend
                Err(RecvTimeoutError::Disconnected) => return Err("receiving stopped".into()),
            }
        }
    }
    Err(format!("no reply from the aircraft after {ATTEMPTS} attempts").into())
}

/// Picks the route waypoints out of a downloaded mission.
pub fn plan(items: &[MISSION_ITEM_INT_DATA]) -> Plan {
    let mut plan = Plan {
        waypoints: Vec::new(),
        skipped: Vec::new(),
        no_altitude: Vec::new(),
    };
    // On ArduPilot item 0 is always the home position, not part of the route. Its altitude is
    // above sea level, which turns other absolute altitudes into heights above home.
    let home_amsl_m = items
        .iter()
        .find(|item| item.seq == 0)
        .map(|home| f64::from(home.z));
    for item in items.iter().filter(|item| item.seq != 0) {
        // The `_INT` frames are deprecated synonyms, but QGroundControl still sends them (frame 6).
        #[allow(deprecated)]
        let global = matches!(
            item.frame,
            MavFrame::MAV_FRAME_GLOBAL
                | MavFrame::MAV_FRAME_GLOBAL_INT
                | MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT
                | MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
                | MavFrame::MAV_FRAME_GLOBAL_TERRAIN_ALT
                | MavFrame::MAV_FRAME_GLOBAL_TERRAIN_ALT_INT
        );
        // 0,0 means "where the aircraft is" to ArduPilot, which is no fixed point for a route.
        let has_position = item.x != 0 || item.y != 0;
        if item.command == MavCmd::MAV_CMD_NAV_WAYPOINT && global && has_position {
            let alt_m = altitude_above_home(item, home_amsl_m);
            if alt_m.is_none() {
                plan.no_altitude.push(item.seq);
            }
            plan.waypoints.push(Waypoint {
                point: Point {
                    lat: f64::from(item.x) / 1e7,
                    lon: f64::from(item.y) / 1e7,
                },
                alt_m,
            });
        } else {
            plan.skipped.push((item.seq, item.command));
        }
    }
    plan
}

/// The item's altitude in meters above home, `None` if that cannot be known here: above-terrain
/// altitudes need terrain data the FMS does not have.
fn altitude_above_home(item: &MISSION_ITEM_INT_DATA, home_amsl_m: Option<f64>) -> Option<f64> {
    let z = f64::from(item.z);
    #[allow(deprecated)]
    match item.frame {
        MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT | MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT_INT => {
            Some(z)
        }
        MavFrame::MAV_FRAME_GLOBAL | MavFrame::MAV_FRAME_GLOBAL_INT => home_amsl_m.map(|h| z - h),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[allow(deprecated)] // the frame QGroundControl sends
    fn item(seq: u16, command: MavCmd, lat: f64, lon: f64) -> MISSION_ITEM_INT_DATA {
        MISSION_ITEM_INT_DATA {
            seq,
            command,
            frame: MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            x: (lat * 1e7) as i32,
            y: (lon * 1e7) as i32,
            z: 100.0,
            ..Default::default()
        }
    }

    #[test]
    fn keeps_waypoints_in_order_without_home() {
        let items = [
            item(0, MavCmd::MAV_CMD_NAV_WAYPOINT, -35.36, 149.16), // home
            item(1, MavCmd::MAV_CMD_NAV_TAKEOFF, 0.0, 0.0),
            item(2, MavCmd::MAV_CMD_NAV_WAYPOINT, -35.35, 149.16),
            item(3, MavCmd::MAV_CMD_NAV_WAYPOINT, -35.35, 149.17),
            item(4, MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH, 0.0, 0.0),
        ];
        let p = plan(&items);
        assert_eq!(p.waypoints.len(), 2);
        assert!((p.waypoints[0].point.lat + 35.35).abs() < 1e-6);
        assert!((p.waypoints[1].point.lon - 149.17).abs() < 1e-6);
        assert_eq!(p.waypoints[0].alt_m, Some(100.0));
        assert_eq!(
            p.skipped,
            vec![
                (1, MavCmd::MAV_CMD_NAV_TAKEOFF),
                (4, MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH)
            ]
        );
    }

    #[test]
    fn skips_waypoint_without_position() {
        let p = plan(&[item(1, MavCmd::MAV_CMD_NAV_WAYPOINT, 0.0, 0.0)]);
        assert!(p.waypoints.is_empty());
        assert_eq!(p.skipped.len(), 1);
    }

    #[test]
    fn absolute_altitudes_become_heights_above_home() {
        let home = MISSION_ITEM_INT_DATA {
            frame: MavFrame::MAV_FRAME_GLOBAL,
            z: 265.0,
            ..item(0, MavCmd::MAV_CMD_NAV_WAYPOINT, 49.08, 16.35)
        };
        let absolute = MISSION_ITEM_INT_DATA {
            frame: MavFrame::MAV_FRAME_GLOBAL,
            z: 345.0,
            ..item(1, MavCmd::MAV_CMD_NAV_WAYPOINT, 49.09, 16.35)
        };
        let terrain = MISSION_ITEM_INT_DATA {
            frame: MavFrame::MAV_FRAME_GLOBAL_TERRAIN_ALT,
            ..item(2, MavCmd::MAV_CMD_NAV_WAYPOINT, 49.10, 16.35)
        };
        let p = plan(&[home, absolute, terrain]);
        assert_eq!(p.waypoints[0].alt_m, Some(80.0));
        assert_eq!(p.waypoints[1].alt_m, None);
        assert_eq!(p.no_altitude, vec![2]);
    }

    #[test]
    fn empty_mission_gives_empty_plan() {
        assert!(plan(&[]).waypoints.is_empty());
    }
}
