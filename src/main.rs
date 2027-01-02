//! FMS: flies the waypoints of ArduPilot's stored mission as a route, with arcs at the corners
//! and the waypoint altitudes (VNAV), then holds at the last waypoint. Sends course and altitude
//! targets, only while the pilot has selected GUIDED. This file starts things up and runs the
//! threads; the decisions are in `fms.rs`, the control loop's state in `control.rs`.
//!
//! Four threads:
//! ```text
//!   receive ── mission and ──> requests: mission download, ──┐
//!      │      parameter replies    parameter check           │ Event::Mission, Event::Params
//!      │                               ^                     │
//!      │ Event::Message                │ Request             v
//!      └────────────────────────> control loop (main thread, 2 Hz tick) ──> commands
//!                                                      │ Snapshot (watch)
//!                                                      v
//!                                            web CDU (async, tokio) ──> browser
//! ```
//! Every message through the connection, both ways, is written to the flight log (`tlog.rs`).
//! They share only the connection (it locks reading and writing separately) and talk through
//! channels: each value sent is moved to the receiving thread, so no data is shared.

mod clock;
mod compare;
mod config;
mod control;
mod fms;
mod guided;
mod link;
mod lnav;
mod mission;
mod params;
mod predict;
mod replay;
mod route;
// The closed-loop simulator exists only in `cargo test` builds, like test-only helpers in Python.
#[cfg(test)]
mod fake;
#[cfg(test)]
mod sim;
mod tlog;
mod vnav;
mod web;

use clock::Clock;
use control::{Control, Event, Request};
use link::{FMS_COMPONENT, Result, recv};
use mavlink::dialects::ardupilotmega::{
    BATTERY_STATUS_DATA, COMMAND_LONG_DATA, GLOBAL_POSITION_INT_DATA, GPS_RAW_INT_DATA, MavCmd,
    MavMessage, VFR_HUD_DATA, WIND_DATA,
};
use mavlink::{MavConnection, MavHeader, MessageData};
use std::path::Path;
use std::process::ExitCode;
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender};
use std::thread;
use std::time::Duration;

/// The control loop's tick, in clock time. Twice a second is plenty: each course command also
/// resets ArduPlane's heading integrator.
const SEND_INTERVAL: Duration = Duration::from_millis(500);
const DEFAULT_ADDRESS: &str = "udpin:0.0.0.0:14550";
const DEFAULT_SETTINGS: &str = "fms.toml";
/// An address `replay:FILE` plays a flight log back instead of connecting.
const REPLAY_PREFIX: &str = "replay:";
/// The fastest replay. A replay at 1000x made the threads' timing jitter tens of milliseconds of
/// clock time: a mission download timed out and half the ticks saw another position. 50x differed
/// from real time in one tick of 179.
const MAX_SPEED: f64 = 100.0;
/// Exit code for a command line or settings file that cannot be used. Apart from the others (1),
/// so the systemd service does not restart the FMS on it (`RestartPreventExitStatus`): settings
/// that are wrong stay wrong, and must never fly.
const SETTINGS_ERROR: u8 = 2;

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
        "  max bank {}°, arc bank {}° (sharp {}°, teardrop {}°), lookahead {} s, GUIDED_P {}, descent {} m/s (sink limit {}, climb limit {}), min alt {} m",
        settings.max_bank_deg,
        t.turn_bank_deg,
        t.sharp_turn_bank_deg,
        t.teardrop_bank_deg,
        t.lookahead_s,
        t.heading_gain,
        t.descent_rate_mps,
        t.sink_limit_mps,
        t.climb_limit_mps,
        t.min_alt_m
    );
    println!(
        "  cruise current {} A until measured in flight",
        settings.battery.cruise_current_a
    );
    Ok(settings)
}

/// Opens a new flight log, or none if `log_dir` is empty. A log that cannot be opened is
/// reported, and the FMS flies without one.
fn start_log(log_dir: &str) -> Option<tlog::Tlog<std::io::BufWriter<std::fs::File>>> {
    if log_dir.is_empty() {
        println!("No flight log (log_dir is empty)");
        return None;
    }
    match tlog::create(Path::new(log_dir)) {
        Ok((path, log)) => {
            println!("Flight log: {}", path.display());
            Some(log)
        }
        Err(e) => {
            eprintln!("No flight log: cannot create one in {log_dir}: {e}");
            None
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

/// Takes `--speed N` out of the arguments: the replay's speed, 1 (real time) if not given.
fn take_speed(args: &mut Vec<String>) -> Result<f64> {
    let Some(i) = args.iter().position(|a| a == "--speed") else {
        return Ok(1.0);
    };
    args.remove(i);
    if i == args.len() {
        return Err("--speed needs a value, e.g. --speed 10".into());
    }
    let text = args.remove(i);
    // `parse` works out the type to parse from the annotation on `speed`.
    let speed: f64 = text
        .parse()
        .map_err(|_| format!("--speed {text}: not a number"))?;
    // Written so that NaN, which fails every comparison, is refused too.
    if !(speed > 0.0 && speed <= MAX_SPEED) {
        return Err(format!("--speed {text}: must be above 0 and at most {MAX_SPEED}").into());
    }
    Ok(speed)
}

/// Usage: `fms [ADDRESS] [SETTINGS_FILE] [--speed N]`, where ADDRESS may be `replay:FILE` for a
/// flight log, and `--speed` replays it N times as fast as real time.
///
/// A `main` that returns `Result` prints an error with `Debug`, like `repr()` in Python: quoted,
/// with `\n` for line breaks. So `main` prints it with `Display` itself.
fn main() -> ExitCode {
    let setup = match setup() {
        Ok(setup) => setup,
        Err(e) => {
            eprintln!("Error: {e}");
            return ExitCode::from(SETTINGS_ERROR);
        }
    };
    match run(setup) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("Error: {e}");
            ExitCode::FAILURE
        }
    }
}

/// What the command line and the settings file ask for.
struct Setup {
    address: String,
    speed: f64,
    settings: config::Settings,
}

/// Reads the command line and the settings, before anything starts.
fn setup() -> Result<Setup> {
    // `skip(1)` drops the program name, like `sys.argv[1:]`.
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    let speed = take_speed(&mut args)?;
    let mut args = args.into_iter();
    let address = args.next().unwrap_or_else(|| DEFAULT_ADDRESS.to_string());
    // Checked before anything starts: a fast clock in flight would make every timeout wrong.
    if !address.starts_with(REPLAY_PREFIX) && speed != 1.0 {
        return Err("--speed is only for a replay (replay:FILE)".into());
    }
    // An address that cannot be parsed is a mistake, not a connection that may come: checked
    // here, so it stops the FMS (exit 2) instead of being tried again and again.
    if !address.starts_with(REPLAY_PREFIX) {
        mavlink::ConnectionAddress::parse_address(&address)
            .map_err(|e| format!("address {address}: {e}"))?;
    }
    let settings = load_settings(args.next().as_deref())?;
    Ok(Setup {
        address,
        speed,
        settings,
    })
}

fn run(setup: Setup) -> Result<()> {
    // Destructuring: takes the struct apart into its fields, like `a, b, c = t` in Python.
    let Setup {
        address,
        speed,
        settings,
    } = setup;
    let replay_path = address.strip_prefix(REPLAY_PREFIX);
    // Started first, so the page answers (showing "no aircraft") while we wait for one.
    let (web_tx, web_rx) = tokio::sync::watch::channel(web::Snapshot::default());
    web::start(settings.web_address.clone(), web_rx);
    // Either kind of connection goes to the same `fly`. It is generic, so the compiler makes one
    // version of it for each; neither knows about the other. (`Box<dyn MavConnection>` would be
    // the alternative: one version, deciding at run time, like Python always does.)
    if let Some(path) = replay_path {
        let clock = Clock::with_speed(speed);
        if speed == 1.0 {
            println!("Replaying {path} in real time; commands go nowhere, no new log");
        } else {
            println!("Replaying {path} at {speed}x; commands go nowhere, no new log");
        }
        let replay =
            replay::Replay::open(Path::new(path), clock).map_err(|e| format!("{path}: {e}"))?;
        let result = fly(&replay, settings, web_tx, clock);
        // The end of the log ends the FMS like a lost link, but that is how a replay finishes.
        if replay.finished() {
            println!("Replay finished: end of {path}");
        }
        print!("{}", replay.comparison());
        if speed != 1.0 {
            println!(
                "  At {speed}x a tick may use the next position (they come at 10 Hz): in turns that \
                 differs by up to about 1°. Replay at 1x for an exact comparison."
            );
        }
        if replay.finished() {
            return Ok(());
        }
        result
    } else {
        println!("Connecting to {address}");
        let clock = Clock::real();
        // Tried until it opens: a serial port opens whether or not the board is on, but one
        // not there yet (UART not enabled) or a TCP server not listening fails.
        let opened = link::open_with_retry(
            || mavlink::connect::<MavMessage>(&address),
            || thread::sleep(clock.real_time(link::CONNECT_RETRY)),
            |note| println!("{note}"),
        );
        // The log only once connected: no empty logs while it waits.
        let connection = tlog::Logged::new(opened, start_log(&settings.log_dir));
        println!("Waiting for aircraft on {address}");
        fly(&connection, settings, web_tx, clock)
    }
}

/// Finds the aircraft, then runs the FMS's threads on `connection` until the link ends. All of
/// them take their time from `clock`.
fn fly(
    connection: &impl MavConnection<MavMessage>,
    settings: config::Settings,
    web_tx: tokio::sync::watch::Sender<web::Snapshot>,
    clock: Clock,
) -> Result<()> {
    // ArduPilot is identified by a heartbeat from component 1.
    let aircraft_id = loop {
        let (header, message) = recv(connection)?;
        if let MavMessage::HEARTBEAT(_) = message
            && header.component_id == 1
        {
            break header.system_id;
        }
    };
    println!("Aircraft found, system_id = {aircraft_id}");

    // The companion computer uses the aircraft's system ID and a component ID of its own.
    let me = MavHeader {
        system_id: aircraft_id,
        component_id: FMS_COMPONENT,
        sequence: 0,
    };
    let target_system = u8::try_from(aircraft_id)?;
    request_interval(
        connection,
        &me,
        target_system,
        GLOBAL_POSITION_INT_DATA::ID,
        100_000,
    )?;
    request_interval(
        connection,
        &me,
        target_system,
        GPS_RAW_INT_DATA::ID,
        1_000_000,
    )?;
    // ArduPilot's own wind estimate; it only becomes meaningful once flying.
    request_interval(connection, &me, target_system, WIND_DATA::ID, 1_000_000)?;
    // ArduPlane's airspeed, for the ratio of true to equivalent airspeed in the predictions.
    request_interval(connection, &me, target_system, VFR_HUD_DATA::ID, 1_000_000)?;
    // Current and charge used, for the battery predictions.
    request_interval(
        connection,
        &me,
        target_system,
        BATTERY_STATUS_DATA::ID,
        1_000_000,
    )?;

    // A channel is a queue between threads, like Python's `queue.Queue`: `Sender` puts, `Receiver`
    // gets. `mpsc` = multiple producer, single consumer: senders can be cloned, receivers not.
    let (events_tx, events) = mpsc::channel();
    let (replies_tx, replies) = mpsc::channel();
    let (requests_tx, requests) = mpsc::channel();
    let request_events = events_tx.clone();

    // Scoped threads may borrow from this function (here the connection) because the scope waits
    // for them all before it returns. `move` hands each thread its own senders and receivers.
    thread::scope(|scope| {
        scope.spawn(move || receive(connection, aircraft_id, events_tx, replies_tx));
        scope.spawn(move || {
            serve_requests(
                connection,
                me,
                target_system,
                requests,
                replies,
                request_events,
                clock,
            )
        });
        let mut control =
            Control::new(connection, me, target_system, settings, requests_tx, web_tx);
        control.request_download();
        control.request_params_check();
        run_control(&mut control, events, clock)
        // Returning drops `control` and `events`, so the other threads find their channels
        // closed and end, and the scope can finish.
    })
}

/// The receiving thread: reads every message and passes it on. Replies to the request thread's
/// requests go to it, the rest to the control loop. Ends when the control loop is gone or the link fails.
fn receive(
    connection: &impl MavConnection<MavMessage>,
    aircraft_id: u32,
    events: Sender<Event>,
    replies: Sender<MavMessage>,
) {
    loop {
        let (header, message) = match recv(connection) {
            Ok(received) => received,
            Err(e) => {
                // `let _ =`: if the control loop is gone too, there is no one left to tell.
                let _ = events.send(Event::LinkLost(e.to_string()));
                return;
            }
        };
        if header.system_id != aircraft_id {
            continue;
        }
        if header.component_id == 1 && (mission::is_reply(&message) || params::is_reply(&message)) {
            // Nobody waiting for replies is fine: they are only wanted during a request.
            let _ = replies.send(message);
            continue;
        }
        // Fails only when the control loop has ended.
        if events.send(Event::Message(header, message)).is_err() {
            return;
        }
    }
}

/// The request thread: mission downloads and parameter checks, one at a time, the results sent
/// back as events. Several requests of a kind waiting are answered once. Ends when the control
/// loop is gone.
fn serve_requests(
    connection: &impl MavConnection<MavMessage>,
    me: MavHeader,
    target_system: u8,
    requests: Receiver<Request>,
    replies: Receiver<MavMessage>,
    events: Sender<Event>,
    clock: Clock,
) {
    // `recv` waits for a request; it fails once every `Sender` is dropped.
    while let Ok(first) = requests.recv() {
        // `try_iter` takes whatever else is waiting, without waiting itself.
        let pending: Vec<Request> = std::iter::once(first).chain(requests.try_iter()).collect();
        // The mission first: the route waits for it. Errors become text: a `Box<dyn Error>`
        // cannot be moved between threads.
        if pending.contains(&Request::Mission) {
            let result = mission::download(connection, &replies, &me, target_system, clock)
                .map(|items| mission::plan(&items))
                .map_err(|e| e.to_string());
            if events.send(Event::Mission(result)).is_err() {
                return;
            }
        }
        if pending.contains(&Request::Params) {
            let result = params::read(connection, &replies, &me, target_system, clock)
                .map_err(|e| e.to_string());
            if events.send(Event::Params(result)).is_err() {
                return;
            }
        }
    }
}

/// The control loop: a tick every `SEND_INTERVAL`, events handled as they come in between.
fn run_control<C: MavConnection<MavMessage>>(
    control: &mut Control<C>,
    events: Receiver<Event>,
    clock: Clock,
) -> Result<()> {
    let mut next_tick = clock.now();
    loop {
        let now = clock.now();
        if now >= next_tick {
            control.tick(now)?;
            next_tick += SEND_INTERVAL;
            // After a stall, carry on from now rather than catch up with a burst of ticks.
            if next_tick < now {
                next_tick = now + SEND_INTERVAL;
            }
            continue;
        }
        match events.recv_timeout(clock.real_time(next_tick - now)) {
            // The time after waiting, when the event came in.
            Ok(event) => control.handle(event, clock.now())?,
            Err(RecvTimeoutError::Timeout) => {}
            Err(RecvTimeoutError::Disconnected) => return Err("receiving stopped".into()),
        }
    }
}
