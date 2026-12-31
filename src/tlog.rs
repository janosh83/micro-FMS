//! Flight log: every MAVLink message received from or sent to the aircraft, in a file.
//!
//! The format is `.tlog`, as written by QGroundControl and MAVProxy: for each message, the time
//! as microseconds since 1970 (8 bytes, big-endian), then the MAVLink frame. QGroundControl can
//! replay it, MAVExplorer can plot it, and Python's `pymavlink` reads it with
//! `mavutil.mavlink_connection("fms-0001.tlog")`.
//!
//! The FMS's own commands are in it too, from component 191, so a log shows what the FMS saw and
//! what it decided. Files are numbered (`fms-0001.tlog`, ...) rather than dated: the Pi has no
//! clock of its own, and away from a network it starts each boot at the time it was last shut
//! down. The times inside are still right relative to each other.

use mavlink::dialects::ardupilotmega::MavMessage;
use mavlink::error::{MessageReadError, MessageWriteError};
use mavlink::{MAVLinkMessageRaw, MavConnection, MavHeader, MavlinkReader, MavlinkVersion};
use std::fs::{self, File, OpenOptions};
use std::io::{self, BufWriter, Read, Write};
use std::path::{Path, PathBuf};
use std::sync::{Mutex, PoisonError};
use std::time::{Duration, Instant, SystemTime};

/// Written to the file at least this often, so a power cut loses at most about a second.
const FLUSH_INTERVAL: Duration = Duration::from_secs(1);

/// A log being written to `out`: a file in flight, a `Vec<u8>` in the tests. Generic over `W`
/// like a Python function that takes "anything with a `write` method", except that the compiler
/// checks it, through the `Write` trait.
pub struct Tlog<W: Write> {
    out: W,
    last_flush: Instant,
}

impl<W: Write> Tlog<W> {
    pub fn new(out: W) -> Self {
        Tlog {
            out,
            last_flush: Instant::now(),
        }
    }

    /// One parsed message. It is encoded again as MAVLink 2, with the header it came with.
    pub fn write(
        &mut self,
        unix_us: u64,
        header: MavHeader,
        message: &MavMessage,
    ) -> io::Result<()> {
        // Built in memory first, so the timestamp and its frame reach the file together.
        let mut record = unix_us.to_be_bytes().to_vec();
        mavlink::write_v2_msg(&mut record, header, message).map_err(io_error)?;
        self.write_record(&record)
    }

    /// One unparsed message, byte for byte.
    pub fn write_raw(&mut self, unix_us: u64, message: &MAVLinkMessageRaw) -> io::Result<()> {
        let mut record = unix_us.to_be_bytes().to_vec();
        record.extend_from_slice(match message {
            MAVLinkMessageRaw::V1(m) => m.raw_bytes(),
            MAVLinkMessageRaw::V2(m) => m.raw_bytes(),
        });
        self.write_record(&record)
    }

    fn write_record(&mut self, record: &[u8]) -> io::Result<()> {
        self.out.write_all(record)?;
        if self.last_flush.elapsed() >= FLUSH_INTERVAL {
            self.out.flush()?;
            self.last_flush = Instant::now();
        }
        Ok(())
    }
}

/// Writing into memory can only fail by encoding.
fn io_error(e: MessageWriteError) -> io::Error {
    match e {
        MessageWriteError::Io(e) => e,
        other => io::Error::other(other.to_string()),
    }
}

/// MAVLink frames start with one of these bytes; the rest of the header tells the length.
const MAGIC_V1: u8 = 0xFE;
const MAGIC_V2: u8 = 0xFD;
/// Bit in a MAVLink 2 frame's `incompat_flags`: a 13-byte signature follows the checksum.
const SIGNED: u8 = 0x01;

/// Reads a `.tlog` back, record by record: ours, or one written by QGroundControl or MAVProxy.
pub struct Reader<R: Read> {
    input: R,
}

impl<R: Read> Reader<R> {
    pub fn new(input: R) -> Self {
        Reader { input }
    }

    /// The next record: its time and its frame's bytes. `None` at the end of the log, also when
    /// the last record was cut short (power lost while it was written).
    pub fn next_record(&mut self) -> io::Result<Option<(u64, Vec<u8>)>> {
        match self.read_record() {
            Err(e) if e.kind() == io::ErrorKind::UnexpectedEof => Ok(None),
            other => other.map(Some),
        }
    }

    fn read_record(&mut self) -> io::Result<(u64, Vec<u8>)> {
        let mut time = [0; 8];
        self.input.read_exact(&mut time)?;
        // The frame's length is in its header, which differs between the versions:
        // v1: magic, length, sequence, system, component, message id (1 byte), payload, 2 CRC.
        // v2: magic, length, incompat flags, compat flags, sequence, system, component,
        //     message id (3 bytes), payload, 2 CRC, maybe a 13-byte signature.
        let mut start = [0; 3];
        self.input.read_exact(&mut start)?;
        let [magic, payload, flags] = start;
        let length = match magic {
            MAGIC_V1 => 6 + usize::from(payload) + 2,
            MAGIC_V2 if flags & SIGNED != 0 => 10 + usize::from(payload) + 2 + 13,
            MAGIC_V2 => 10 + usize::from(payload) + 2,
            // Without a frame where one should start, there is no telling where the next
            // record is.
            _ => {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    format!("not a MAVLink frame (starts with {magic:#04x})"),
                ));
            }
        };
        let mut frame = start.to_vec();
        frame.resize(length, 0);
        self.input.read_exact(&mut frame[3..])?;
        Ok((u64::from_be_bytes(time), frame))
    }
}

/// One frame's bytes as a message. A `&[u8]` is itself a `Read`er, like `io.BytesIO`.
pub fn parse(frame: &[u8]) -> Result<(MavHeader, MavMessage), MessageReadError> {
    MavlinkReader::new(frame).read_any_message::<MavMessage>()
}

/// Microseconds since 1970, the `.tlog` timestamp.
fn unix_us_now() -> u64 {
    SystemTime::now()
        .duration_since(SystemTime::UNIX_EPOCH)
        .map_or(0, |d| d.as_micros() as u64)
}

/// The number in a log file's name: `fms-0042.tlog` is 42. `None` for any other file.
/// `?` on an `Option` returns `None` early, as it returns an error early on a `Result`.
fn log_number(name: &str) -> Option<u32> {
    name.strip_prefix("fms-")?
        .strip_suffix(".tlog")?
        .parse()
        .ok()
}

/// The number for the next log: one more than the highest one there.
fn next_number<'a>(names: impl IntoIterator<Item = &'a str>) -> u32 {
    names
        .into_iter()
        .filter_map(log_number)
        .max()
        .map_or(1, |n| n + 1)
}

/// Starts a new log in `dir`, creating the directory if needed.
pub fn create(dir: &Path) -> io::Result<(PathBuf, Tlog<BufWriter<File>>)> {
    fs::create_dir_all(dir)?;
    // File names that are not valid UTF-8 cannot be ours; `to_str` gives `None` for them.
    let names: Vec<String> = fs::read_dir(dir)?
        .filter_map(|entry| entry.ok()?.file_name().to_str().map(String::from))
        .collect();
    let mut number = next_number(names.iter().map(String::as_str));
    loop {
        let path = dir.join(format!("fms-{number:04}.tlog"));
        // `create_new` refuses a file that exists, so an old log is never overwritten.
        match OpenOptions::new().write(true).create_new(true).open(&path) {
            Ok(file) => return Ok((path, Tlog::new(BufWriter::new(file)))),
            Err(e) if e.kind() == io::ErrorKind::AlreadyExists => number += 1,
            Err(e) => return Err(e),
        }
    }
}

/// A connection that logs every message passing through it, and otherwise behaves exactly like
/// the one inside. It implements the same `MavConnection` trait, so the rest of the FMS, written
/// for any `C: MavConnection`, takes it without a change.
///
/// The trait's methods take `&self`, a shared reference, because the threads use the connection
/// at the same time. Writing to the log changes it, so it sits in a `Mutex`: whoever holds the
/// lock may change what is inside. Rust calls this interior mutability. Python lets any thread
/// change anything, and leaves the locking to you.
pub struct Logged<C> {
    inner: C,
    /// `None` when logging is off, or after a write failed.
    log: Mutex<Option<Tlog<BufWriter<File>>>>,
}

impl<C> Logged<C> {
    pub fn new(inner: C, log: Option<Tlog<BufWriter<File>>>) -> Self {
        Logged {
            inner,
            log: Mutex::new(log),
        }
    }

    /// Runs `write` on the log, if there is one. A failed write stops the log: flying matters
    /// more than logging.
    fn record(&self, write: impl FnOnce(&mut Tlog<BufWriter<File>>, u64) -> io::Result<()>) {
        // A lock is "poisoned" if a thread panicked while holding it. The log is still usable,
        // so take it anyway.
        let mut log = self.log.lock().unwrap_or_else(PoisonError::into_inner);
        if let Some(tlog) = log.as_mut()
            && let Err(e) = write(tlog, unix_us_now())
        {
            eprintln!("Flight log stopped: {e}");
            *log = None;
        }
    }
}

impl<C: MavConnection<MavMessage>> MavConnection<MavMessage> for Logged<C> {
    fn recv(&self) -> Result<(MavHeader, MavMessage), MessageReadError> {
        let (header, message) = self.inner.recv()?;
        self.record(|log, t| log.write(t, header, &message));
        Ok((header, message))
    }

    fn recv_raw(&self) -> Result<MAVLinkMessageRaw, MessageReadError> {
        let message = self.inner.recv_raw()?;
        self.record(|log, t| log.write_raw(t, &message));
        Ok(message)
    }

    fn try_recv(&self) -> Result<(MavHeader, MavMessage), MessageReadError> {
        let (header, message) = self.inner.try_recv()?;
        self.record(|log, t| log.write(t, header, &message));
        Ok((header, message))
    }

    fn send(&self, header: &MavHeader, data: &MavMessage) -> Result<usize, MessageWriteError> {
        let sent = self.inner.send(header, data)?;
        self.record(|log, t| log.write(t, *header, data));
        Ok(sent)
    }

    fn send_raw(&self, data: &MAVLinkMessageRaw) -> Result<usize, MessageWriteError> {
        let sent = self.inner.send_raw(data)?;
        self.record(|log, t| log.write_raw(t, data));
        Ok(sent)
    }

    fn set_protocol_version(&mut self, version: MavlinkVersion) {
        self.inner.set_protocol_version(version);
    }

    fn protocol_version(&self) -> MavlinkVersion {
        self.inner.protocol_version()
    }

    fn set_allow_recv_any_version(&mut self, allow: bool) {
        self.inner.set_allow_recv_any_version(allow);
    }

    fn allow_recv_any_version(&self) -> bool {
        self.inner.allow_recv_any_version()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mavlink::dialects::ardupilotmega::HEARTBEAT_DATA;

    /// The next message with its time, skipping frames that do not parse.
    fn next_message<R: Read>(
        reader: &mut Reader<R>,
    ) -> io::Result<Option<(u64, MavHeader, MavMessage)>> {
        while let Some((time, frame)) = reader.next_record()? {
            if let Ok((header, message)) = parse(&frame) {
                return Ok(Some((time, header, message)));
            }
        }
        Ok(None)
    }

    fn heartbeat() -> (MavHeader, MavMessage) {
        let header = MavHeader {
            system_id: 1,
            component_id: 1,
            sequence: 7,
        };
        let message = MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            custom_mode: 15,
            ..Default::default()
        });
        (header, message)
    }

    #[test]
    fn a_record_is_a_big_endian_time_then_the_frame() {
        let (header, message) = heartbeat();
        let mut log = Tlog::new(Vec::new());
        log.write(0x0102_0304_0506_0708, header, &message).unwrap();
        let bytes = log.out;
        assert_eq!(bytes[..8], [1, 2, 3, 4, 5, 6, 7, 8]);
        // The rest reads back as the same message, header included.
        let mut reader = MavlinkReader::new(&bytes[8..]);
        let (read_header, read_message) = reader
            .read_message::<MavMessage>(MavlinkVersion::V2)
            .unwrap();
        assert_eq!(read_header, header);
        assert_eq!(read_message, message);
    }

    #[test]
    fn records_follow_each_other() {
        let (header, message) = heartbeat();
        let mut log = Tlog::new(Vec::new());
        log.write(1, header, &message).unwrap();
        let first = log.out.len();
        log.write(2, header, &message).unwrap();
        assert_eq!(log.out.len(), 2 * first);
        assert_eq!(log.out[first..first + 8], 2u64.to_be_bytes());
    }

    #[test]
    fn the_reader_gives_back_what_was_written() {
        let (header, message) = heartbeat();
        let mut log = Tlog::new(Vec::new());
        log.write(1_000, header, &message).unwrap();
        log.write(2_000, header, &message).unwrap();
        let mut reader = Reader::new(&log.out[..]);
        assert_eq!(
            next_message(&mut reader).unwrap(),
            Some((1_000, header, message.clone()))
        );
        assert_eq!(
            next_message(&mut reader).unwrap(),
            Some((2_000, header, message))
        );
        assert_eq!(next_message(&mut reader).unwrap(), None);
    }

    #[test]
    fn a_record_cut_short_ends_the_log() {
        let (header, message) = heartbeat();
        let mut log = Tlog::new(Vec::new());
        log.write(1, header, &message).unwrap();
        log.write(2, header, &message).unwrap();
        let cut = &log.out[..log.out.len() - 3];
        let mut reader = Reader::new(cut);
        assert!(next_message(&mut reader).unwrap().is_some());
        assert_eq!(next_message(&mut reader).unwrap(), None);
    }

    #[test]
    fn garbage_is_an_error() {
        let mut bytes = 5u64.to_be_bytes().to_vec();
        bytes.extend_from_slice(&[0x42; 20]);
        assert!(Reader::new(&bytes[..]).next_record().is_err());
    }

    #[test]
    fn next_log_number_follows_the_highest() {
        assert_eq!(next_number([]), 1);
        assert_eq!(
            next_number([
                "notes.txt",
                "fms-0001.tlog",
                "fms-0012.tlog",
                "fms-0003.tlog"
            ]),
            13
        );
        // Look-alikes are not ours.
        assert_eq!(
            next_number(["fms-x.tlog", "fms-0005.tlog.bak", "other-0009.tlog"]),
            1
        );
    }

    #[test]
    fn create_never_overwrites_a_log() {
        let dir = std::env::temp_dir().join(format!("fms-tlog-test-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        let (first, _) = create(&dir).unwrap();
        let (second, _) = create(&dir).unwrap();
        assert_eq!(first.file_name().unwrap(), "fms-0001.tlog");
        assert_eq!(second.file_name().unwrap(), "fms-0002.tlog");
        fs::remove_dir_all(&dir).unwrap();
    }
}
