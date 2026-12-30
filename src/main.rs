//! FMS, step 2: follows one leg by sending course targets, but only while the pilot has selected GUIDED.

mod guided;
mod lnav;

use lnav::{Leg, Point};
use mavlink::dialects::ardupilotmega::{
    COMMAND_LONG_DATA, GLOBAL_POSITION_INT_DATA, MavCmd, MavMessage, MavResult,
};
use mavlink::error::MessageReadError;
use mavlink::{MavConnection, MavHeader, MessageData};
use std::io::ErrorKind;
use std::time::{Duration, Instant};

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

const SEND_INTERVAL: Duration = Duration::from_millis(500);
const LOOKAHEAD_M: f64 = 50.0;
const MAX_BANK_DEG: f64 = 30.0;

// One kilometer north from the default SITL airfield.
const LEG: Leg = Leg {
    from: Point {
        lat: -35.363262,
        lon: 149.165237,
    },
    to: Point {
        lat: -35.354262,
        lon: 149.165237,
    },
};

/// Waits for the next message. The connection gives up after a short read timeout
/// (100 ms on TCP, 1 ms on serial) and reports it as an error; that only means
/// "nothing yet", so we try again.
fn recv(connection: &impl MavConnection<MavMessage>) -> Result<(MavHeader, MavMessage)> {
    loop {
        match connection.recv() {
            Ok(received) => return Ok(received),
            Err(MessageReadError::Io(e))
                if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => {}
            Err(e) => return Err(e.into()),
        }
    }
}

fn main() -> Result<()> {
    let address = std::env::args()
        .nth(1)
        .unwrap_or_else(|| "udpin:0.0.0.0:14550".to_string());
    let connection = mavlink::connect::<MavMessage>(&address)?;
    println!("Waiting for aircraft on {address}");

    // ArduPilot is identified by a heartbeat from component 1.
    let aircraft_id = loop {
        let (header, message) = recv(&connection)?;
        if let MavMessage::HEARTBEAT(_) = message
            && header.component_id == 1
        {
            break header.system_id;
        }
    };
    println!("Aircraft found, system_id = {aircraft_id}");

    // Ask for position 10 times per second. The companion computer uses its own component ID, 191.
    let me = MavHeader {
        system_id: aircraft_id,
        component_id: 191,
        sequence: 0,
    };
    let request = MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
        target_system: u8::try_from(aircraft_id)?,
        target_component: 1,
        command: MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL,
        param1: GLOBAL_POSITION_INT_DATA::ID as f32,
        param2: 100_000.0, // microseconds
        ..Default::default()
    });
    connection.send(&me, &request)?;

    let target_system = u8::try_from(aircraft_id)?;
    let mut guided = false;
    let mut last_sent: Option<Instant> = None;

    loop {
        let (header, message) = recv(&connection)?;
        if header.system_id != aircraft_id {
            continue;
        }
        match message {
            // The mode comes from ArduPilot's own heartbeat (component 1), about once a second.
            MavMessage::HEARTBEAT(hb) if header.component_id == 1 => {
                let now_guided = hb.custom_mode == guided::PLANE_MODE_GUIDED;
                if now_guided != guided {
                    guided = now_guided;
                    println!(
                        "{}",
                        if guided {
                            "GUIDED: FMS is steering"
                        } else {
                            "Not GUIDED: FMS only watches"
                        }
                    );
                }
            }
            MavMessage::COMMAND_ACK(ack)
                if ack.command == MavCmd::MAV_CMD_GUIDED_CHANGE_HEADING =>
            {
                if ack.result != MavResult::MAV_RESULT_ACCEPTED {
                    println!("Heading command refused: {:?}", ack.result);
                }
            }
            MavMessage::GLOBAL_POSITION_INT(p) => {
                // Before a GPS fix ArduPilot reports 0,0.
                if p.lat == 0 && p.lon == 0 {
                    continue;
                }
                // Twice a second is plenty: each command also resets ArduPlane's heading integrator.
                if last_sent.is_some_and(|t| t.elapsed() < SEND_INTERVAL) {
                    continue;
                }
                last_sent = Some(Instant::now());

                let position = Point {
                    lat: f64::from(p.lat) / 1e7,
                    lon: f64::from(p.lon) / 1e7,
                };
                let g = LEG.guide(position, LOOKAHEAD_M);
                if guided {
                    connection.send(
                        &me,
                        &guided::change_course(target_system, g.course_deg, MAX_BANK_DEG),
                    )?;
                }
                println!(
                    "{} alt {:5.1} m | cross-track {:7.1} m | remaining {:7.1} m | course {:5.1}°",
                    if guided { "CMD" } else { "   " },
                    f64::from(p.relative_alt) / 1000.0,
                    g.cross_track_m,
                    g.remaining_m,
                    g.course_deg,
                );
            }
            _ => {}
        }
    }
}
