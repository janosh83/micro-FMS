//! Receiving MAVLink messages, with the read timeouts handled, and request/reply exchanges.

use crate::clock::Clock;
use mavlink::dialects::ardupilotmega::MavMessage;
use mavlink::error::MessageReadError;
use mavlink::{MavConnection, MavHeader};
use std::io::ErrorKind;
use std::sync::mpsc::{Receiver, RecvTimeoutError};
use std::time::Duration;

/// The FMS's component ID, sent with the aircraft's system ID.
pub const FMS_COMPONENT: u8 = 191;

pub type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

/// How long to wait for each reply, in clock time, and how often to ask.
const REPLY_TIMEOUT: Duration = Duration::from_secs(1);
const ATTEMPTS: u32 = 3;

/// Waits for the next message. The connection gives up after a short read timeout
/// (100 ms on TCP, 1 ms on serial) and reports it as an error; that only means
/// "nothing yet", so we try again.
pub fn recv(connection: &impl MavConnection<MavMessage>) -> Result<(MavHeader, MavMessage)> {
    loop {
        if let Some(received) = try_recv(connection)? {
            return Ok(received);
        }
    }
}

/// One read: `Some` message, `None` on a read timeout, or a real error.
fn try_recv(
    connection: &impl MavConnection<MavMessage>,
) -> Result<Option<(MavHeader, MavMessage)>> {
    match connection.recv() {
        Ok(received) => Ok(Some(received)),
        Err(MessageReadError::Io(e))
            if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) =>
        {
            Ok(None)
        }
        // The crate's own message for this dumps the error with `{:#?}`, over several lines.
        Err(MessageReadError::Io(e)) => Err(e.into()),
        Err(e) => Err(e.into()),
    }
}

/// Sends `request` and waits for the reply that `pick` accepts, resending on a timeout. `None`
/// if no reply came after every attempt: for some requests that is an answer too (older
/// ArduPilot does not reply for a parameter it lacks). `replies` is the request thread's share
/// of the aircraft's messages (see `main.rs`).
///
/// `pick` is a closure, like a Python lambda: it returns `Some(value)` for the reply we want.
pub fn exchange<T>(
    connection: &impl MavConnection<MavMessage>,
    replies: &Receiver<MavMessage>,
    me: &MavHeader,
    clock: Clock,
    request: &MavMessage,
    pick: impl Fn(&MavMessage) -> Option<T>,
) -> Result<Option<T>> {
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
                        return Ok(Some(value));
                    }
                }
                Err(RecvTimeoutError::Timeout) => break, // resend
                Err(RecvTimeoutError::Disconnected) => return Err("receiving stopped".into()),
            }
        }
    }
    Ok(None)
}
