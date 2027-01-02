//! Receiving MAVLink messages, with the read timeouts handled, and request/reply exchanges.

use crate::clock::Clock;
use mavlink::dialects::ardupilotmega::MavMessage;
use mavlink::error::MessageReadError;
use mavlink::{MavConnection, MavHeader};
use std::io::{self, ErrorKind};
use std::sync::mpsc::{Receiver, RecvTimeoutError};
use std::time::Duration;

/// The FMS's component ID, sent with the aircraft's system ID.
pub const FMS_COMPONENT: u8 = 191;

pub type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

/// How long to wait for each reply, in clock time, and how often to ask.
const REPLY_TIMEOUT: Duration = Duration::from_secs(1);
const ATTEMPTS: u32 = 3;

/// A connection that cannot be opened (a serial port not there yet, a TCP server not
/// listening) is tried again this often, rather than stopping the FMS: the systemd service
/// would only start it again, and its console would fill with startups.
pub const CONNECT_RETRY: Duration = Duration::from_secs(2);

/// Opens a connection with `open`, calling `wait` between failed tries, until it succeeds.
/// Each failure that differs from the one before is told once through `note`, and success
/// after a failure too: not every 2 s.
///
/// Generic over what it opens (`T`) and taking closures, so a test can hand it a fake that
/// fails a few times, and no real waiting: like passing functions as arguments in Python, but
/// each `impl FnMut` is compiled for the closure given.
pub fn open_with_retry<T>(
    mut open: impl FnMut() -> io::Result<T>,
    mut wait: impl FnMut(),
    mut note: impl FnMut(&str),
) -> T {
    let mut last_error: Option<String> = None;
    loop {
        match open() {
            Ok(connection) => {
                if last_error.is_some() {
                    note("Connected");
                }
                return connection;
            }
            Err(e) => {
                let error = e.to_string();
                if last_error.as_deref() != Some(error.as_str()) {
                    note(&format!(
                        "Cannot connect: {error}. Trying again every {} s",
                        CONNECT_RETRY.as_secs()
                    ));
                }
                last_error = Some(error);
                wait();
            }
        }
    }
}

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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_connection_is_tried_again_and_each_error_told_once() {
        let refused = || io::Error::new(ErrorKind::ConnectionRefused, "Connection refused");
        let missing = || io::Error::new(ErrorKind::NotFound, "No such file or directory");
        // Refused three times, then missing twice, then open.
        let mut tries = vec![
            Err(refused()),
            Err(refused()),
            Err(refused()),
            Err(missing()),
            Err(missing()),
            Ok(42),
        ]
        .into_iter();
        let mut waits = 0;
        let mut notes = Vec::new();
        let connection = open_with_retry(
            || tries.next().unwrap(),
            || waits += 1,
            |n| notes.push(n.to_string()),
        );
        assert_eq!(connection, 42);
        assert_eq!(waits, 5);
        assert_eq!(
            notes,
            [
                "Cannot connect: Connection refused. Trying again every 2 s",
                "Cannot connect: No such file or directory. Trying again every 2 s",
                "Connected"
            ]
        );
        // At the first try: nothing to tell.
        let mut notes = Vec::new();
        open_with_retry(|| io::Result::Ok(()), || {}, |n| notes.push(n.to_string()));
        assert!(notes.is_empty());
    }
}
