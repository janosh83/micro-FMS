//! FMS, step 1: reads telemetry and prints what LNAV would command. Does not control the aircraft yet.

mod lnav;

use lnav::{Leg, Point};
use mavlink::dialects::ardupilotmega::{
    COMMAND_LONG_DATA, GLOBAL_POSITION_INT_DATA, MavCmd, MavMessage,
};
use mavlink::error::MessageReadError;
use mavlink::{MavConnection, MavHeader, MessageData};
use std::io::ErrorKind;

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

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

    loop {
        let (header, message) = recv(&connection)?;
        if header.system_id != aircraft_id {
            continue;
        }
        if let MavMessage::GLOBAL_POSITION_INT(p) = message {
            let position = Point {
                lat: f64::from(p.lat) / 1e7,
                lon: f64::from(p.lon) / 1e7,
            };
            let g = LEG.guide(position, 50.0);
            println!(
                "alt {:5.1} m | cross-track {:7.1} m | remaining {:7.1} m | want course {:5.1}°",
                f64::from(p.relative_alt) / 1000.0,
                g.cross_track_m,
                g.remaining_m,
                g.course_deg,
            );
        }
    }
}
