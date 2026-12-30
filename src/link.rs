//! Receiving MAVLink messages, with the read timeouts handled.

use mavlink::dialects::ardupilotmega::MavMessage;
use mavlink::error::MessageReadError;
use mavlink::{MavConnection, MavHeader};
use std::io::ErrorKind;
use std::time::Instant;

pub type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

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

/// Like `recv`, but gives up at `deadline` and returns `None`. The deadline is checked between
/// messages, so it can be overrun by one read timeout, or longer if no messages arrive at all.
pub fn recv_until(
    connection: &impl MavConnection<MavMessage>,
    deadline: Instant,
) -> Result<Option<(MavHeader, MavMessage)>> {
    while Instant::now() < deadline {
        if let Some(received) = try_recv(connection)? {
            return Ok(Some(received));
        }
    }
    Ok(None)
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
        Err(e) => Err(e.into()),
    }
}
