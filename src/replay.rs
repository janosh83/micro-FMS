//! Replaying a flight log: a connection that plays back a `.tlog` instead of talking to an aircraft.
//!
//! `fms replay:logs/fms-0001.tlog` runs the whole FMS (control loop, mission downloads, web CDU) on
//! a recorded flight, in real time or faster (`--speed`), so a code or tuning change can be tried
//! on the same flight. At a higher speed the whole FMS runs on a faster clock (`clock.rs`).
//! What the replaying FMS sends goes nowhere. The original FMS's own messages in the log (component
//! 191) are left out, so the replay sees only the aircraft.
//!
//! The replay is only as faithful as the aircraft's messages: the aircraft does not react to what
//! the replay commands. Mission downloads work because the recorded replies come back at the moments
//! the original FMS asked for them, which is when the replay asks too.

use crate::clock::Clock;
use crate::link::FMS_COMPONENT;
use crate::tlog;
use mavlink::dialects::ardupilotmega::MavMessage;
use mavlink::error::{MessageReadError, MessageWriteError};
use mavlink::{MAVLinkMessageRaw, MavConnection, MavHeader, MavlinkReader, MavlinkVersion};
use std::fs::File;
use std::io::{self, BufReader};
use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Mutex, PoisonError};
use std::time::{Duration, Instant};

/// A longer gap between two messages is taken as the clock jumping (the Pi setting its clock when
/// it finds a network), not as silence, and is not waited out. In log time, like the clock's.
const MAX_GAP: Duration = Duration::from_secs(10);

pub struct Replay {
    /// Only the receiving thread reads, but the trait's methods take `&self` (see `tlog::Logged`).
    state: Mutex<State>,
    /// Set when the log has been played to its end. An atomic needs no lock for one flag; the
    /// thread that ends the replay sets it, `main` reads it after all threads are done.
    finished: AtomicBool,
}

struct State {
    log: tlog::Reader<BufReader<File>>,
    pacer: Pacer,
}

/// Keeps the replay at the log's pace, on the FMS's clock.
struct Pacer {
    clock: Clock,
    /// The log time that plays at a given clock time: set by the first message, moved by clock
    /// jumps.
    anchor: Option<(u64, Instant)>,
    last_us: u64,
}

impl Replay {
    pub fn open(path: &Path, clock: Clock) -> io::Result<Self> {
        let file = File::open(path)?;
        Ok(Replay {
            state: Mutex::new(State {
                log: tlog::Reader::new(BufReader::new(file)),
                pacer: Pacer::new(clock),
            }),
            finished: AtomicBool::new(false),
        })
    }

    /// Whether the replay ended because the log did, rather than on an error.
    pub fn finished(&self) -> bool {
        self.finished.load(Ordering::Relaxed)
    }

    /// The next record from the aircraft, at its time: frames from the original FMS are skipped.
    fn next_frame(&self) -> Result<Vec<u8>, MessageReadError> {
        let mut state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
        loop {
            let Some((time_us, frame)) = state.log.next_record()? else {
                self.finished.store(true, Ordering::Relaxed);
                // An error ends the receiving thread, and with it the FMS, as a lost link would.
                return Err(MessageReadError::Io(io::Error::new(
                    io::ErrorKind::UnexpectedEof,
                    "end of the flight log",
                )));
            };
            match tlog::parse(&frame) {
                Ok((header, _)) if header.component_id == FMS_COMPONENT => continue,
                // Frames that do not parse are passed on: `recv` skips them, `recv_raw` may want them.
                _ => {}
            }
            state.pacer.wait_until(time_us);
            return Ok(frame);
        }
    }
}

impl Pacer {
    fn new(clock: Clock) -> Self {
        Pacer {
            clock,
            anchor: None,
            last_us: 0,
        }
    }

    /// Sleeps until `time_us` in the log is due on the clock.
    fn wait_until(&mut self, time_us: u64) {
        let gap = Duration::from_micros(time_us.saturating_sub(self.last_us));
        if self.anchor.is_some() && (time_us < self.last_us || gap > MAX_GAP) {
            println!(
                "Replay: log clock jumps by {:+.1} s, carrying on without waiting",
                (time_us as f64 - self.last_us as f64) / 1e6
            );
            self.anchor = None;
        }
        self.last_us = time_us;
        // `get_or_insert` sets the anchor if there is none, and gives it back either way.
        let (anchor_us, anchor_at) = *self.anchor.get_or_insert((time_us, self.clock.now()));
        let due = anchor_at + Duration::from_micros(time_us - anchor_us);
        // `checked_duration_since` is `None` if `due` has passed: then don't wait.
        if let Some(wait) = due.checked_duration_since(self.clock.now()) {
            self.clock.sleep(wait);
        }
    }
}

impl MavConnection<MavMessage> for Replay {
    fn recv(&self) -> Result<(MavHeader, MavMessage), MessageReadError> {
        loop {
            if let Ok(message) = tlog::parse(&self.next_frame()?) {
                return Ok(message);
            }
        }
    }

    fn recv_raw(&self) -> Result<MAVLinkMessageRaw, MessageReadError> {
        let frame = self.next_frame()?;
        MavlinkReader::new(&frame[..]).read_any_raw_message::<MavMessage>()
    }

    /// Waits like `recv`: the FMS does not use it, and a log has no "nothing yet".
    fn try_recv(&self) -> Result<(MavHeader, MavMessage), MessageReadError> {
        self.recv()
    }

    /// Goes nowhere. The size is what it would have been, as a real connection reports.
    fn send(&self, header: &MavHeader, data: &MavMessage) -> Result<usize, MessageWriteError> {
        mavlink::write_v2_msg(&mut io::sink(), *header, data)
    }

    fn send_raw(&self, data: &MAVLinkMessageRaw) -> Result<usize, MessageWriteError> {
        Ok(match data {
            MAVLinkMessageRaw::V1(m) => m.raw_bytes().len(),
            MAVLinkMessageRaw::V2(m) => m.raw_bytes().len(),
        })
    }

    fn set_protocol_version(&mut self, _version: MavlinkVersion) {}

    fn protocol_version(&self) -> MavlinkVersion {
        MavlinkVersion::V2
    }

    fn set_allow_recv_any_version(&mut self, _allow: bool) {}

    fn allow_recv_any_version(&self) -> bool {
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn messages_play_at_their_pace() {
        let mut pacer = Pacer::new(Clock::real());
        let start = Instant::now();
        pacer.wait_until(5_000_000);
        pacer.wait_until(5_050_000);
        let elapsed = start.elapsed();
        assert!(elapsed >= Duration::from_millis(50), "{elapsed:?}");
        assert!(elapsed < Duration::from_millis(500), "{elapsed:?}");
    }

    #[test]
    fn clock_jumps_are_not_waited_out() {
        let mut pacer = Pacer::new(Clock::real());
        let start = Instant::now();
        pacer.wait_until(1_000_000);
        pacer.wait_until(3_600_000_000); // an hour later
        pacer.wait_until(500_000); // and back
        assert!(start.elapsed() < Duration::from_millis(500));
    }

    #[test]
    fn a_fast_clock_plays_faster() {
        let mut pacer = Pacer::new(Clock::with_speed(10.0));
        let start = Instant::now();
        pacer.wait_until(5_000_000);
        pacer.wait_until(5_500_000); // half a second of log: 50 ms at 10x
        let elapsed = start.elapsed();
        assert!(elapsed >= Duration::from_millis(45), "{elapsed:?}");
        assert!(elapsed < Duration::from_millis(300), "{elapsed:?}");
    }
}
