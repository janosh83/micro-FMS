//! FMS, step 3: flies the waypoints of ArduPilot's stored mission as a route, with arcs at the
//! corners, by sending course targets. Only while the pilot has selected GUIDED.

mod guided;
mod link;
mod lnav;
mod mission;
mod route;

use link::{Result, recv};
use lnav::{Point, Velocity};
use mavlink::dialects::ardupilotmega::{
    COMMAND_LONG_DATA, GLOBAL_POSITION_INT_DATA, GPS_RAW_INT_DATA, GpsFixType, MavCmd, MavMessage,
    MavResult, WIND_DATA,
};
use mavlink::{MavConnection, MavHeader, MessageData};
use route::{Route, Tuning};
use std::time::{Duration, Instant};

const SEND_INTERVAL: Duration = Duration::from_millis(500);
/// Bank limit sent to ArduPlane.
const MAX_BANK_DEG: f64 = 30.0;
const TUNING: Tuning = Tuning {
    lookahead_s: 5.0,
    // Well below MAX_BANK_DEG. The SITL plane, commanded 30°, turned only as fast as a
    // coordinated 25° bank would.
    turn_bank_deg: 20.0,
    // ArduPlane's default GUIDED_P. Change it here if the parameter is changed on the aircraft.
    heading_gain: 5000.0,
};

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

/// Downloads the mission and reports what it contains. `None` if the download failed: a failed
/// download must not stop the FMS, so the error is printed instead of returned.
fn load_plan(
    connection: &impl MavConnection<MavMessage>,
    me: &MavHeader,
    target_system: u8,
) -> Option<Vec<Point>> {
    match mission::download(connection, me, target_system) {
        Ok(items) => {
            let plan = mission::plan(&items);
            println!("Mission: {} route waypoints", plan.waypoints.len());
            for (seq, command) in &plan.skipped {
                println!("  item {seq} skipped: {command:?}");
            }
            Some(plan.waypoints)
        }
        Err(e) => {
            println!("Mission download failed: {e}");
            None
        }
    }
}

/// A route that flies from the aircraft's position direct to the first waypoint, then the plan.
fn start_route(plan: &[Point], position: Option<Point>) -> Option<Route> {
    let Some(position) = position else {
        println!("No position yet: route not started");
        return None;
    };
    if plan.is_empty() {
        println!("No waypoints: upload a plan from QGroundControl, then select GUIDED again");
        return None;
    }
    // `once` + `chain` builds [position, plan...] without changing `plan`, like
    // `[position] + plan` in Python.
    let waypoints = std::iter::once(position)
        .chain(plan.iter().copied())
        .collect();
    let route = Route::new(waypoints, TUNING)?;
    println!(
        "Route started: direct to waypoint 1, {} legs",
        route.leg_count()
    );
    Some(route)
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
    // ArduPilot's own wind estimate; it only becomes meaningful once flying.
    request_interval(&connection, &me, target_system, WIND_DATA::ID, 1_000_000)?;

    let mut plan = load_plan(&connection, &me, target_system).unwrap_or_default();
    let mut route: Option<Route> = None;
    let mut finish_reported = false;
    let mut guided = false;
    let mut gps_fix = false;
    let mut position: Option<Point> = None;
    let mut wind = Velocity::CALM;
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
                if now_guided == guided {
                    continue;
                }
                guided = now_guided;
                if !guided {
                    println!("Not GUIDED: FMS only watches");
                    continue;
                }
                println!("GUIDED: FMS is steering");

                // Fetch the mission again: the pilot may have uploaded a new plan meanwhile.
                if let Some(new_plan) = load_plan(&connection, &me, target_system)
                    && new_plan != plan
                {
                    plan = new_plan;
                    route = None;
                }
                // Resume an unfinished route of the same plan, otherwise start again.
                match &mut route {
                    Some(r) if !r.is_finished() => {
                        r.resume();
                        println!("Resuming leg {}/{}", r.leg_number(), r.leg_count());
                    }
                    _ => {
                        route = start_route(&plan, position);
                        finish_reported = false;
                    }
                }
            }
            MavMessage::COMMAND_ACK(ack)
                if ack.command == MavCmd::MAV_CMD_GUIDED_CHANGE_HEADING =>
            {
                if ack.result != MavResult::MAV_RESULT_ACCEPTED {
                    println!("Heading command refused: {:?}", ack.result);
                }
            }
            MavMessage::WIND(w) => {
                wind = Velocity::wind_from(f64::from(w.direction), f64::from(w.speed));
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
                let here = Point {
                    lat: f64::from(p.lat) / 1e7,
                    lon: f64::from(p.lon) / 1e7,
                };
                position = Some(here);

                // Twice a second is plenty: each command also resets ArduPlane's heading integrator.
                if last_sent.is_some_and(|t| t.elapsed() < SEND_INTERVAL) {
                    continue;
                }
                last_sent = Some(Instant::now());

                // vx is north and vy east, both in cm/s.
                let ground = Velocity {
                    north_mps: f64::from(p.vx) / 100.0,
                    east_mps: f64::from(p.vy) / 100.0,
                };
                let status = format!(
                    "alt {:5.1} m | gs {:4.1} m/s | flying {:5.1}° | wind {:3.0}°/{:4.1} m/s",
                    f64::from(p.relative_alt) / 1000.0,
                    ground.speed_mps(),
                    ground.track_deg(),
                    // The direction the wind comes from, as reported.
                    lnav::wrap_360(wind.track_deg() + 180.0),
                    wind.speed_mps(),
                );

                // `as_mut` borrows the route inside the Option, so `update` can change it in place.
                let Some(r) = route.as_mut() else {
                    println!("    no route | {status}");
                    continue;
                };
                // The route only moves on while the FMS is in control.
                let guidance = if guided {
                    r.update(here, ground, wind)
                } else {
                    r.preview(here, ground)
                };
                let Some(g) = guidance else {
                    if !finish_reported {
                        finish_reported = true;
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
                    "{} {} {}/{} | cross-track {:7.1} m | remaining {:7.1} m | course {:5.1}° | {status}",
                    if guided { "CMD" } else { "   " },
                    if r.is_turning() { "turn" } else { "leg " },
                    r.leg_number(),
                    r.leg_count(),
                    g.cross_track_m,
                    g.remaining_m,
                    g.course_deg,
                );
            }
            _ => {}
        }
    }
}
