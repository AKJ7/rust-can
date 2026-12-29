//! Adapters that look like a serial port and speak a protocol of their own. They need no
//! vendor's library, and work on every system.
//!
//! | Interface and feature | Module | Adapters |
//! | --- | --- | --- |
//! | `slcan` | [`slcan`] | Lawicel CANUSB, `CANable` and many others |
//! | `serial` | [`framed`] | gateways that speak python-can's protocol for serial lines |
//! | `robotell` | [`robotell`] | Robotell USB-CAN |
//! | `seeedstudio`, `usbcan_analyzer` | [`seeed`] | "USB-CAN Analyzer" modules, sold by Seeed Studio and others |
//! | `gvret` | [`gvret`] | ESP32RET, Macchina M2 and others that `SavvyCAN` supports |
//!
//! Each module lists its options, and has a configuration to open a [`SerialBus`] without
//! [`open`](crate::open).
//!
//! # What they have in common
//!
//! - **The channel** is the serial port, such as `/dev/ttyUSB0` or `COM5`, or
//!   `socket://192.168.4.1:23` for an adapter that is reached over TCP. These are
//!   pyserial's names.
//! - **Sending** succeeds when the computer has passed the frame on. Whether it got on the
//!   bus is not known.
//! - **Own messages** are therefore reported by the computer, when they are sent.
//! - **Bytes that make no sense** are skipped. If there are many, the baud rate is probably
//!   wrong.
//!
//! On Linux, a user has to be a member of the group that owns the port, which is `dialout`
//! or `uucp`.

// Not every protocol needs all that they share.
#![cfg_attr(
    not(all(
        feature = "gvret",
        feature = "robotell",
        feature = "seeedstudio",
        feature = "serial",
        feature = "slcan",
        feature = "usbcan_analyzer"
    )),
    allow(dead_code)
)]

#[cfg(feature = "serial")]
pub mod framed;
#[cfg(feature = "gvret")]
pub mod gvret;
#[cfg(feature = "robotell")]
pub mod robotell;
#[cfg(any(feature = "seeedstudio", feature = "usbcan_analyzer"))]
pub mod seeed;
#[cfg(feature = "slcan")]
pub mod slcan;
pub(crate) mod transport;

use std::fmt;
use std::io::{self, Read};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, TryLockError};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

pub use transport::Port;

use crate::clock::DeviceClock;
use crate::wire::{Output, Queue, is_timeout, lock, write_command};
use crate::{
    Bus, BusConfig, BusInfo, BusState, BusStats, Channel, Direction, Error, ErrorKind, Filter,
    Frame, Message, Options, Result, SoftwareFilters, Timestamp,
};

/// How long a write may take while opening and closing.
const CONTROL_TIMEOUT: Duration = Duration::from_secs(1);

/// What the start of some received bytes is.
#[derive(Debug, PartialEq)]
enum Step<R> {
    /// So many bytes are a message.
    Item(usize, Item<R>),
    /// So many bytes are nothing.
    Skip(usize),
    /// More bytes are needed to tell.
    Incomplete,
}

#[derive(Debug, PartialEq)]
enum Item<R> {
    Frame {
        frame: Frame,
        /// The adapter's time.
        ticks: Option<u64>,
        /// Which of the adapter's buses it is from, if it has several.
        bus: u8,
    },
    /// An answer to a command.
    Reply(R),
}

impl<R> Item<R> {
    fn frame(frame: impl Into<Frame>, ticks: Option<u64>) -> Self {
        Self::Frame {
            frame: frame.into(),
            ticks,
            bus: 0,
        }
    }
}

/// Reads the start of some bytes, which are never empty. One for each protocol.
type Decode<R> = fn(&[u8]) -> Step<R>;

/// Received bytes that are not decoded yet.
struct Stream<R> {
    decode: Decode<R>,
    buffer: Vec<u8>,
    position: usize,
    skipped: u64,
}

impl<R> Stream<R> {
    fn new(decode: Decode<R>) -> Self {
        Self {
            decode,
            buffer: Vec::new(),
            position: 0,
            skipped: 0,
        }
    }

    fn feed(&mut self, bytes: &[u8]) {
        self.buffer.drain(..self.position);
        self.position = 0;
        self.buffer.extend_from_slice(bytes);
    }
}

impl<R> Iterator for Stream<R> {
    type Item = Item<R>;

    fn next(&mut self) -> Option<Item<R>> {
        loop {
            let rest = &self.buffer[self.position..];
            if rest.is_empty() {
                return None;
            }
            match (self.decode)(rest) {
                Step::Item(used, item) => {
                    self.position += used;
                    return Some(item);
                }
                Step::Skip(n) => {
                    self.position += n;
                    self.skipped += n as u64;
                }
                Step::Incomplete => return None,
            }
        }
    }
}

/// Linux has names for many serial ports that the computer doesn't have.
#[cfg(any(feature = "elm327", feature = "serial", feature = "slcan"))]
fn is_missing(port: &str) -> bool {
    /// `PORT_UNKNOWN`.
    const UNKNOWN: &str = "0";

    let name = port.trim_start_matches("/dev/");
    let kind = std::fs::read_to_string(format!("/sys/class/tty/{name}/type"));
    kind.is_ok_and(|kind| kind.trim() == UNKNOWN)
}

/// The serial ports that are wanted, given what is known about them if they are on USB.
#[cfg(any(feature = "elm327", feature = "serial", feature = "slcan"))]
pub(crate) fn detect_ports(
    interface: &str,
    wanted: impl Fn(Option<&serialport::UsbPortInfo>) -> bool,
) -> Result<Vec<crate::detect::Detected>> {
    let ports = serialport::available_ports().map_err(|e| {
        let message = format!("{interface}: can't list the serial ports: {e}");
        Error::new(ErrorKind::Operation, message).with_source(e)
    })?;
    let mut detected: Vec<_> = ports
        .into_iter()
        .filter_map(|port| {
            let usb = match &port.port_type {
                serialport::SerialPortType::UsbPort(usb) => Some(usb),
                _ => None,
            };
            if !wanted(usb) || (usb.is_none() && is_missing(&port.port_name)) {
                return None;
            }
            let description = usb.map_or_else(
                || "serial port".to_owned(),
                |usb| {
                    let product = usb.product.as_deref().unwrap_or("USB serial port");
                    match &usb.serial_number {
                        Some(serial) => format!("{product}, serial number {serial}"),
                        None => product.to_owned(),
                    }
                },
            );
            let config = crate::BusConfig::new(interface, port.port_name);
            Some(crate::detect::Detected::new(config, description))
        })
        .collect();
    detected.sort_by(|a, b| a.config.channel.cmp(&b.config.channel));
    Ok(detected)
}

/// A connection to an adapter that is being set up.
struct Link<R> {
    interface: &'static str,
    port: Port,
    input: Box<dyn Read + Send>,
    output: Box<dyn Output>,
    stream: Stream<R>,
}

impl<R: Send + 'static> Link<R> {
    fn open(interface: &'static str, port: &Port, decode: Decode<R>) -> Result<Self> {
        let (input, output) = port.open()?;
        Ok(Self {
            interface,
            port: port.clone(),
            input,
            output,
            stream: Stream::new(decode),
        })
    }

    fn error(&self, what: impl fmt::Display) -> Error {
        let message = format!("{} on {}: {what}", self.interface, self.port.address);
        Error::new(ErrorKind::Initialization, message)
    }

    fn write(&mut self, bytes: &[u8]) -> Result<()> {
        write_command(&mut *self.output, bytes, Some(CONTROL_TIMEOUT))
            .map_err(|e| self.error(format!("writing failed: {e}")).with_source(e))
    }

    /// The next answer that `wanted` takes, within a time. Frames are dropped.
    fn answer<T>(
        &mut self,
        timeout: Duration,
        mut wanted: impl FnMut(R) -> Option<T>,
    ) -> Result<Option<T>> {
        let end = Instant::now() + timeout;
        loop {
            for item in &mut self.stream {
                if let Item::Reply(reply) = item {
                    if let Some(answer) = wanted(reply) {
                        return Ok(Some(answer));
                    }
                }
            }
            if Instant::now() >= end {
                return Ok(None);
            }
            let mut chunk = [0; 1024];
            match self.input.read(&mut chunk) {
                Ok(0) => return Err(self.error("the connection was closed")),
                Ok(n) => self.stream.feed(&chunk[..n]),
                Err(e) if is_timeout(&e) || e.kind() == io::ErrorKind::Interrupted => {}
                Err(e) => return Err(self.error(format!("reading failed: {e}")).with_source(e)),
            }
        }
    }

    fn into_bus(self, protocol: BusProtocol<R>) -> Result<SerialBus> {
        let queue = Arc::new(Queue::new(self.interface));
        let writer = Arc::new(Mutex::new(self.output));
        let stop = Arc::<AtomicBool>::default();
        let receiver = Receiver {
            interface: self.interface,
            input: self.input,
            stream: self.stream,
            queue: Arc::clone(&queue),
            writer: Arc::clone(&writer),
            stop: Arc::clone(&stop),
            channel: protocol.channel.clone(),
            clock: protocol.clock,
            only_bus: protocol.only_bus,
            keepalive: protocol.keepalive,
            problem: protocol.problem,
            warned: false,
        };
        let thread = thread::Builder::new()
            .name(format!("canbus-{}", self.interface))
            .spawn(move || receiver.run())
            .map_err(|e| {
                let message = format!("{}: can't start a thread: {e}", self.interface);
                Error::new(ErrorKind::Initialization, message).with_source(e)
            })?;
        Ok(SerialBus {
            info: protocol.info,
            channel: protocol.channel,
            encode: protocol.encode,
            listen_only: protocol.listen_only,
            receive_own_messages: protocol.receive_own_messages,
            goodbye: protocol.goodbye,
            queue,
            writer,
            filters: SoftwareFilters::new(),
            stop,
            thread: Some(thread),
        })
    }
}

type Encode = Box<dyn Fn(&Frame) -> Result<Vec<u8>> + Send + Sync>;

/// What is special about a bus once it is set up.
struct BusProtocol<R> {
    info: BusInfo,
    channel: Channel,
    encode: Encode,
    listen_only: bool,
    receive_own_messages: bool,
    clock: Option<DeviceClock>,
    /// Only frames from this of the adapter's buses count.
    only_bus: u8,
    /// Sent before closing.
    goodbye: Vec<u8>,
    /// Sent now and then.
    keepalive: Option<(Vec<u8>, Duration)>,
    /// What an answer says that went wrong.
    problem: fn(&R) -> Option<&'static str>,
}

impl<R> BusProtocol<R> {
    fn new(info: BusInfo, encode: Encode) -> Self {
        Self {
            channel: info.channel.as_str().into(),
            info,
            encode,
            listen_only: false,
            receive_own_messages: false,
            clock: None,
            only_bus: 0,
            goodbye: Vec::new(),
            keepalive: None,
            problem: |_| None,
        }
    }
}

/// The receiving thread.
struct Receiver<R> {
    interface: &'static str,
    input: Box<dyn Read + Send>,
    stream: Stream<R>,
    queue: Arc<Queue>,
    writer: Arc<Mutex<Box<dyn Output>>>,
    stop: Arc<AtomicBool>,
    channel: Channel,
    clock: Option<DeviceClock>,
    only_bus: u8,
    keepalive: Option<(Vec<u8>, Duration)>,
    problem: fn(&R) -> Option<&'static str>,
    warned: bool,
}

impl<R> Receiver<R> {
    fn run(mut self) {
        let mut chunk = [0; 4096];
        let mut last_sign = Instant::now();
        // Those that came while it was set up.
        self.take(Timestamp::now());
        while !self.stop.load(Ordering::Relaxed) {
            match self.input.read(&mut chunk) {
                Ok(0) => return self.queue.close(self.lost("it was closed")),
                Ok(n) => {
                    let now = Timestamp::now();
                    self.stream.feed(&chunk[..n]);
                    self.take(now);
                }
                Err(e) if is_timeout(&e) || e.kind() == io::ErrorKind::Interrupted => {}
                Err(e) => return self.queue.close(self.lost(e)),
            }
            if let Some((bytes, period)) = &self.keepalive {
                if last_sign.elapsed() >= *period {
                    last_sign = Instant::now();
                    // Without waiting: when it is busy, other things are being sent.
                    let writer = match self.writer.try_lock() {
                        Ok(writer) => Some(writer),
                        Err(TryLockError::Poisoned(e)) => Some(e.into_inner()),
                        Err(TryLockError::WouldBlock) => None,
                    };
                    if let Some(mut writer) = writer {
                        // If the connection broke, reading says so.
                        let _ = write_command(&mut **writer, bytes, Some(CONTROL_TIMEOUT));
                    }
                }
            }
        }
    }

    fn lost(&self, why: impl fmt::Display) -> String {
        format!(
            "{}: lost the connection to the adapter: {why}",
            self.interface
        )
    }

    fn take(&mut self, now: Timestamp) {
        let skipped = self.stream.skipped;
        while let Some(item) = self.stream.next() {
            match item {
                Item::Frame { frame, ticks, bus } if bus == self.only_bus => {
                    let time = match (&mut self.clock, ticks) {
                        (Some(clock), Some(ticks)) => clock.time(ticks, now),
                        _ => now,
                    };
                    let msg = Message::new(frame, time).with_channel(self.channel.clone());
                    self.queue.push(msg);
                }
                Item::Frame { .. } => {}
                Item::Reply(reply) => {
                    if let Some(problem) = (self.problem)(&reply) {
                        self.warn(problem);
                    }
                }
            }
        }
        if self.stream.skipped > skipped {
            self.warn("received bytes that make no sense; is the baud rate right?");
        }
    }

    /// Only the first time, as there can be very many.
    fn warn(&mut self, problem: &str) {
        let level = if std::mem::replace(&mut self.warned, true) {
            log::Level::Debug
        } else {
            log::Level::Warn
        };
        log::log!(level, "{}: {problem}", self.interface);
    }
}

/// A bus of an adapter on a serial port.
pub struct SerialBus {
    info: BusInfo,
    channel: Channel,
    encode: Encode,
    listen_only: bool,
    receive_own_messages: bool,
    goodbye: Vec<u8>,
    queue: Arc<Queue>,
    writer: Arc<Mutex<Box<dyn Output>>>,
    filters: SoftwareFilters,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl fmt::Debug for SerialBus {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("SerialBus")
            .field("info", &self.info)
            .field("listen_only", &self.listen_only)
            .finish_non_exhaustive()
    }
}

impl Bus for SerialBus {
    fn info(&self) -> &BusInfo {
        &self.info
    }

    fn send(&self, frame: &Frame, timeout: Option<Duration>) -> Result<()> {
        self.info.check_send(frame)?;
        if self.listen_only {
            return Err(Error::new(
                ErrorKind::Operation,
                "a bus in listen-only mode can't send",
            ));
        }
        let bytes = (self.encode)(frame)?;
        self.queue.check_open()?;
        let mut writer = lock(&self.writer);
        write_command(&mut **writer, &bytes, timeout).map_err(|e| {
            if is_timeout(&e) {
                return Error::new(ErrorKind::Timeout, "the adapter takes no more frames");
            }
            let why = format!("{}: writing failed: {e}", self.info.interface);
            self.queue.close(why.clone());
            Error::new(ErrorKind::Closed, why).with_source(e)
        })?;
        if self.receive_own_messages {
            // While the lock is held, so that they are in the order they were sent.
            let msg = Message::new(frame.clone(), Timestamp::now())
                .with_channel(self.channel.clone())
                .with_direction(Direction::Tx);
            self.queue.push(msg);
        }
        Ok(())
    }

    fn recv(&self, timeout: Option<Duration>) -> Result<Option<Message>> {
        self.filters.recv(timeout, |t| self.queue.pop(t))
    }

    fn recv_batch(
        &self,
        messages: &mut Vec<Message>,
        max: usize,
        timeout: Option<Duration>,
    ) -> Result<usize> {
        self.filters
            .recv_batch(messages, max, timeout, |m, max, t| {
                self.queue.pop_batch(m, max, t)
            })
    }

    fn stats(&self) -> Result<BusStats> {
        Ok(self.queue.stats())
    }

    fn set_filters(&self, filters: &[Filter]) -> Result<()> {
        self.filters.set(filters, false);
        Ok(())
    }

    fn state(&self) -> Result<BusState> {
        Ok(if self.listen_only {
            BusState::ListenOnly
        } else {
            BusState::Active
        })
    }
}

impl Drop for SerialBus {
    fn drop(&mut self) {
        if self.queue.check_open().is_ok() {
            let mut writer = lock(&self.writer);
            // Nobody is left to tell if this fails.
            let _ = write_command(&mut **writer, &self.goodbye, Some(CONTROL_TIMEOUT));
            // Closing the port can drop what the adapter hasn't taken yet.
            let _ = writer.flush();
        }
        self.stop.store(true, Ordering::Relaxed);
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

/// Splits off a number after an `@`: `COM5@115200`.
pub(crate) fn split_channel(channel: &str) -> (&str, Option<u32>) {
    if let Some((address, number)) = channel.rsplit_once('@') {
        if let Ok(number) = number.parse() {
            return (address, Some(number));
        }
    }
    (channel, None)
}

/// The port, from the channel and the options that all of these backends have. The option
/// for the baud rate has several names, of which python-can uses some.
fn port(
    config: &BusConfig,
    options: &mut Options<'_>,
    names: &[&'static str],
    default: u32,
) -> Result<Port> {
    let (address, mut baud_rate) = split_channel(&config.channel);
    for name in names {
        let given = options.int(name)?;
        baud_rate = baud_rate.or(given);
    }
    let mut port = Port::new(address, baud_rate.unwrap_or(default));
    port.rtscts = options.bool("rtscts")?.unwrap_or(false);
    Ok(port)
}

/// An error for a bus that was asked for CAN FD.
fn check_classic(interface: &str, config: &BusConfig) -> Result<()> {
    if config.is_fd() {
        return Err(Error::new(
            ErrorKind::Unsupported,
            format!("{interface}: this adapter only does classic CAN"),
        ));
    }
    Ok(())
}

/// Decodes the identifier in the lower bits of a number.
fn make_id(raw: u32, extended: bool) -> Option<crate::Id> {
    if extended {
        crate::id::extended(raw).ok()
    } else {
        crate::id::standard(u16::try_from(raw).ok()?).ok()
    }
}

/// Which part of the data of a remote frame follows, given what is after its header: some
/// programs send as many bytes as its DLC says, others none.
///
/// `None` if there are not enough bytes to tell.
fn remote_data(rest: &[u8], dlc: usize, end: u8, start: u8) -> Option<usize> {
    match rest {
        [] => None,
        [first] if *first == end => Some(0),
        [first, next, ..] if *first == end && *next == start => Some(0),
        _ => Some(dlc),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn channels() {
        assert_eq!(split_channel("COM5"), ("COM5", None));
        assert_eq!(split_channel("/dev/ttyACM0@1"), ("/dev/ttyACM0", Some(1)));
        let url = "socket://192.168.4.1:23";
        assert_eq!(split_channel(&format!("{url}@1")), (url, Some(1)));
        assert_eq!(split_channel("weird@name"), ("weird@name", None));
    }
}

/// What the tests of every protocol check.
#[cfg(test)]
mod testing {
    use proptest::prelude::*;

    use super::*;
    use crate::{DataFrame, RemoteFrame, id};

    pub(super) fn all<R>(decode: Decode<R>, bytes: &[u8]) -> (Vec<Item<R>>, u64) {
        let mut stream = Stream::new(decode);
        stream.feed(bytes);
        (stream.by_ref().collect(), stream.skipped)
    }

    pub(super) fn frames<R>(items: Vec<Item<R>>) -> Vec<Frame> {
        let frame = |item| match item {
            Item::Frame { frame, .. } => Some(frame),
            Item::Reply(_) => None,
        };
        items.into_iter().filter_map(frame).collect()
    }

    pub(super) fn any_id() -> impl Strategy<Value = crate::Id> {
        prop_oneof![
            (0..=0x7FFu16).prop_map(|raw| id::standard(raw).unwrap()),
            (0..=0x1FFF_FFFFu32).prop_map(|raw| id::extended(raw).unwrap()),
        ]
    }

    pub(super) fn any_data_frame() -> impl Strategy<Value = Frame> {
        (any_id(), prop::collection::vec(any::<u8>(), 0..=8))
            .prop_map(|(id, data)| DataFrame::new(id, &data).unwrap().into())
    }

    pub(super) fn any_classic_frame() -> impl Strategy<Value = Frame> {
        prop_oneof![
            4 => any_data_frame(),
            1 => (any_id(), 0..=8u8)
                .prop_map(|(id, dlc)| RemoteFrame::new(id, dlc).unwrap().into()),
        ]
    }

    /// Frames come out as they went in, however the bytes are split on the way.
    pub(super) fn round_trip<R: fmt::Debug + PartialEq>(
        decode: Decode<R>,
        encode: impl Fn(&Frame) -> Vec<u8>,
        sent: &[Frame],
        piece: usize,
    ) {
        let bytes: Vec<u8> = sent.iter().flat_map(encode).collect();
        let mut stream = Stream::new(decode);
        let mut got = Vec::new();
        for piece in bytes.chunks(piece) {
            stream.feed(piece);
            got.extend(stream.by_ref());
        }
        assert_eq!(stream.skipped, 0);
        assert_eq!(frames(got), sent);
    }

    /// Any bytes are taken in without a panic, and in the end frames are understood again.
    /// `tail` is long enough to complete whatever the noise began.
    pub(super) fn survives<R>(
        decode: Decode<R>,
        noise: &[u8],
        encode: impl Fn(&Frame) -> Vec<u8>,
        frame: &Frame,
    ) {
        let mut bytes = noise.to_vec();
        for _ in 0..20 {
            bytes.extend(encode(frame));
        }
        let got = frames(all(decode, &bytes).0);
        assert_eq!(got.last(), Some(frame), "{bytes:02X?}");
    }
}
