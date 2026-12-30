//! FMS, step 3: flies a route of several legs, with arcs at the corners, by sending course targets, only while the pilot
//! has selected GUIDED.

mod guided;
mod lnav;
mod route;

use lnav::Point;
use mavlink::dialects::ardupilotmega::{
    COMMAND_LONG_DATA, GLOBAL_POSITION_INT_DATA, GPS_RAW_INT_DATA, GpsFixType, MavCmd, MavMessage,
    MavResult,
};
use mavlink::error::MessageReadError;
use mavlink::{MavConnection, MavHeader, MessageData};
use route::Route;
use std::io::ErrorKind;
use std::time::{Duration, Instant};

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

const SEND_INTERVAL: Duration = Duration::from_millis(500);
/// Seconds of flight ahead used to steer back to track. Shorter overshoots, longer is sluggish.
const LOOKAHEAD_S: f64 = 5.0;
/// Bank limit sent to ArduPlane.
const MAX_BANK_DEG: f64 = 30.0;
/// Bank used to plan turn arcs, well below the limit so ArduPlane has bank left to correct with.
/// The SITL plane, commanded 30°, only turned as fast as a coordinated 25° bank would.
const TURN_BANK_DEG: f64 = 20.0;

/// A 600 m square circuit flown clockwise from the default SITL airfield: north, east, south, west.
fn circuit() -> Vec<Point> {
    let home = Point {
        lat: -35.363262,
        lon: 149.165237,
    };
    let north = Point {
        lat: -35.357872,
        ..home
    };
    let east = 149.171846;
    vec![
        home,
        north,
        Point { lon: east, ..north },
        Point { lon: east, ..home },
        home,
    ]
}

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

/// Asks ArduPilot to send message `id` every `interval_us` microseconds.
fn request_interval(
    connection: &impl MavConnection<MavMessage>,
    me: &MavHeader,
    target_system: u8,
    id: u32,
    interval_us: u32,
) -> Result<()> {
    let request = MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
        target_system,
        target_component: 1,
        command: MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL,
        param1: id as f32,
        param2: interval_us as f32,
        ..Default::default()
    });
    connection.send(me, &request)?;
    Ok(())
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

    // The companion computer uses the aircraft's system ID and its own component ID, 191.
    let me = MavHeader {
        system_id: aircraft_id,
        component_id: 191,
        sequence: 0,
    };
    let target_system = u8::try_from(aircraft_id)?;
    request_interval(
        &connection,
        &me,
        target_system,
        GLOBAL_POSITION_INT_DATA::ID,
        100_000,
    )?;
    request_interval(
        &connection,
        &me,
        target_system,
        GPS_RAW_INT_DATA::ID,
        1_000_000,
    )?;

    let mut guided = false;
    let mut gps_fix = false;
    let mut last_sent: Option<Instant> = None;
    let mut route =
        Route::new(circuit(), LOOKAHEAD_S, TURN_BANK_DEG).ok_or("route needs 2 waypoints")?;
    let mut finished = false;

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
            MavMessage::GPS_RAW_INT(gps) => {
                let now_fix = gps.fix_type.to_raw() >= GpsFixType::GPS_FIX_TYPE_3D_FIX.to_raw();
                if now_fix != gps_fix {
                    gps_fix = now_fix;
                    println!("GPS: {:?}", gps.fix_type);
                }
            }
            MavMessage::GLOBAL_POSITION_INT(p) => {
                // Before a 3D fix the position is meaningless (near 0,0).
                if !gps_fix {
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
                // vx is north and vy east, both in cm/s.
                let (vn, ve) = (f64::from(p.vx) / 100.0, f64::from(p.vy) / 100.0);
                let groundspeed = vn.hypot(ve);
                let track_over_ground = lnav::wrap_360(ve.atan2(vn).to_degrees());
                // The route only moves on while the FMS is in control.
                let guidance = if guided {
                    route.update(position, groundspeed)
                } else {
                    route.preview(position, groundspeed)
                };
                let Some(g) = guidance else {
                    if !finished {
                        finished = true;
                        println!(
                            "Route complete. ArduPlane keeps the last course: switch to LOITER or RTL."
                        );
                    }
                    continue;
                };
                if guided {
                    connection.send(
                        &me,
                        &guided::change_course(target_system, g.course_deg, MAX_BANK_DEG),
                    )?;
                }
                println!(
                    "{} {} {}/{} | alt {:5.1} m | gs {:4.1} m/s | cross-track {:7.1} m | remaining {:7.1} m | course {:5.1}° (flying {:5.1}°)",
                    if guided { "CMD" } else { "   " },
                    if route.is_turning() { "turn" } else { "leg " },
                    route.leg_number(),
                    route.leg_count(),
                    f64::from(p.relative_alt) / 1000.0,
                    groundspeed,
                    g.cross_track_m,
                    g.remaining_m,
                    g.course_deg,
                    track_over_ground,
                );
            }
            _ => {}
        }
    }
}
