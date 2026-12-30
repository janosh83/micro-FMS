//! FMS, step 4: flies the waypoints of ArduPilot's stored mission as a route, with arcs at the
//! corners and the waypoint altitudes (VNAV), then holds at the last waypoint. Sends course and
//! altitude targets, only while the pilot has selected GUIDED. This file does the MAVLink side;
//! the decisions are in `fms.rs`.

mod config;
mod fms;
mod guided;
mod link;
mod lnav;
mod mission;
mod route;
mod vnav;

use fms::{Engage, Fms, Nav, Phase};
use link::{Result, recv};
use lnav::{Point, Velocity};
use mavlink::dialects::ardupilotmega::{
    COMMAND_LONG_DATA, GLOBAL_POSITION_INT_DATA, GPS_RAW_INT_DATA, GpsFixType, MavCmd, MavMessage,
    MavResult, WIND_DATA,
};
use mavlink::{MavConnection, MavHeader, MessageData};
use route::Waypoint;
use std::path::Path;
use std::process::ExitCode;
use std::time::{Duration, Instant};

const SEND_INTERVAL: Duration = Duration::from_millis(500);
const DEFAULT_ADDRESS: &str = "udpin:0.0.0.0:14550";
const DEFAULT_SETTINGS: &str = "fms.toml";

/// Reads the settings file. A file named on the command line must exist; the default one may be
/// missing, and then the built-in defaults are used. Anything else wrong with it stops the FMS.
fn load_settings(path: Option<&str>) -> Result<config::Settings> {
    let file = Path::new(path.unwrap_or(DEFAULT_SETTINGS));
    // `map_err` changes only the error, adding the file name; `?` then returns it.
    let loaded = config::load(file).map_err(|e| format!("{}: {e}", file.display()))?;
    let settings = match (loaded, path) {
        (Some(settings), _) => {
            println!("Settings from {}", file.display());
            settings
        }
        (None, Some(_)) => return Err(format!("{}: no such file", file.display()).into()),
        (None, None) => {
            println!("No {DEFAULT_SETTINGS}: using the built-in settings");
            config::Settings::default()
        }
    };
    let t = &settings.tuning;
    println!(
        "  max bank {}°, arc bank {}°, lookahead {} s, GUIDED_P {}, descent {} m/s, min alt {} m",
        settings.max_bank_deg,
        t.turn_bank_deg,
        t.lookahead_s,
        t.heading_gain,
        t.descent_rate_mps,
        t.min_alt_m
    );
    Ok(settings)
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

/// Downloads the mission and reports what it contains. `None` if the download failed: a failed
/// download must not stop the FMS, so the error is printed instead of returned.
fn load_plan(
    connection: &impl MavConnection<MavMessage>,
    me: &MavHeader,
    target_system: u8,
) -> Option<Vec<Waypoint>> {
    match mission::download(connection, me, target_system) {
        Ok(items) => {
            let plan = mission::plan(&items);
            let altitudes: Vec<String> = plan
                .waypoints
                .iter()
                .map(|wp| wp.alt_m.map_or("-".to_string(), |a| format!("{a:.0}")))
                .collect();
            println!(
                "Mission: {} route waypoints, altitudes above home: {} m",
                plan.waypoints.len(),
                altitudes.join(", ")
            );
            for (seq, command) in &plan.skipped {
                println!("  item {seq} skipped: {command:?}");
            }
            for seq in &plan.no_altitude {
                println!("  item {seq}: altitude above terrain is not supported, ignored");
            }
            Some(plan.waypoints)
        }
        Err(e) => {
            println!("Mission download failed: {e}");
            None
        }
    }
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

/// Usage: `fms [ADDRESS] [SETTINGS_FILE]`.
///
/// A `main` that returns `Result` prints an error with `Debug`, like `repr()` in Python: quoted,
/// with `\n` for line breaks. So `main` prints it with `Display` itself.
fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("Error: {e}");
            ExitCode::FAILURE
        }
    }
}

fn run() -> Result<()> {
    // `skip(1)` drops the program name, like `sys.argv[1:]`.
    let mut args = std::env::args().skip(1);
    let address = args.next().unwrap_or_else(|| DEFAULT_ADDRESS.to_string());
    let settings = load_settings(args.next().as_deref())?;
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

    let mut fms = Fms::new(settings.tuning);
    if let Some(plan) = load_plan(&connection, &me, target_system) {
        fms.set_plan(plan);
    }
    let mut phase_name = fms.phase().name();
    let mut guided = false;
    let mut gps_fix = false;
    let mut nav: Option<Nav> = None;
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
                if let Some(plan) = load_plan(&connection, &me, target_system) {
                    fms.set_plan(plan);
                }
                match fms.engage(nav) {
                    Engage::Started { legs } => {
                        println!("Route started: direct to waypoint 1, {legs} legs")
                    }
                    Engage::Resumed { leg, legs } => println!("Resuming leg {leg}/{legs}"),
                    Engage::NoWaypoints => println!(
                        "No waypoints: upload a plan from QGroundControl, then select GUIDED again"
                    ),
                    Engage::NoPosition => println!("No position yet: route not started"),
                }
            }
            MavMessage::COMMAND_ACK(ack)
                if matches!(
                    ack.command,
                    MavCmd::MAV_CMD_GUIDED_CHANGE_HEADING | MavCmd::MAV_CMD_GUIDED_CHANGE_ALTITUDE
                ) =>
            {
                if ack.result != MavResult::MAV_RESULT_ACCEPTED {
                    println!("{:?} refused: {:?}", ack.command, ack.result);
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
                // vx is north and vy east, both in cm/s.
                let ground = Velocity {
                    north_mps: f64::from(p.vx) / 100.0,
                    east_mps: f64::from(p.vy) / 100.0,
                };
                let now = Nav {
                    position: here,
                    ground,
                    wind,
                    alt_m: f64::from(p.relative_alt) / 1000.0, // mm
                };
                nav = Some(now);

                // Twice a second is plenty: each command also resets ArduPlane's heading integrator.
                if last_sent.is_some_and(|t| t.elapsed() < SEND_INTERVAL) {
                    continue;
                }
                last_sent = Some(Instant::now());

                let status = format!(
                    "alt {:5.1} m | gs {:4.1} m/s | flying {:5.1}° | wind {:3.0}°/{:4.1} m/s",
                    f64::from(p.relative_alt) / 1000.0,
                    ground.speed_mps(),
                    ground.track_deg(),
                    // The direction the wind comes from, as reported.
                    lnav::wrap_360(wind.track_deg() + 180.0),
                    wind.speed_mps(),
                );

                // The phases only move on while the FMS is in control.
                let output = fms.update(now, guided);
                if fms.phase().name() != phase_name {
                    phase_name = fms.phase().name();
                    match fms.phase() {
                        Phase::Hold { .. } => {
                            println!("Route complete: holding at the last waypoint")
                        }
                        other => println!("Phase: {}", other.name()),
                    }
                }
                let label = phase_label(fms.phase());
                let Some(out) = output else {
                    println!("    {label} | {status}");
                    continue;
                };
                let (g, v) = (out.lateral, out.vertical);
                if guided {
                    connection.send(
                        &me,
                        &guided::change_course(target_system, g.course_deg, settings.max_bank_deg),
                    )?;
                    connection.send(&me, &guided::change_altitude(target_system, v))?;
                }
                println!(
                    "{} {label} | cross-track {:7.1} m | remaining {:7.1} m | course {:5.1}° | {:<7} {:4.0} m | {status}",
                    if guided { "CMD" } else { "   " },
                    g.cross_track_m,
                    g.remaining_m,
                    g.course_deg,
                    format!("{:?}", v.mode).to_uppercase(),
                    v.alt_m,
                );
            }
            _ => {}
        }
    }
}
