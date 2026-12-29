//! Buses shared between programs and computers over UDP multicast, as python-can has them.
//!
//! The interface name is `udp_multicast`. The channel is the address of a multicast group,
//! or empty for python-can's default, [`DEFAULT_GROUP_V6`]. [`DEFAULT_GROUP_V4`] is the
//! default for networks without IPv6. These options are read from [`BusConfig::extra`]:
//!
//! | Option | Default | |
//! | --- | --- | --- |
//! | `port` | 43113 | the UDP port |
//! | `hop_limit` | 1 | how many routers may pass the messages on, plus one |
//!
//! - **Anyone in the network** can read and send messages, as there is no protection.
//! - **Messages can get lost** or change their order, as UDP doesn't prevent it, and there is
//!   no arbitration.
//! - **CAN FD** has to be asked for, unlike in python-can. Without it, received CAN FD frames
//!   are dropped.
//! - **Own messages** work here, unlike in python-can.

use std::io;
use std::net::{IpAddr, Ipv4Addr, Ipv6Addr, SocketAddr, UdpSocket};
use std::str;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use socket2::{Domain, Protocol as SocketProtocol, Socket, Type};

use crate::detect::{DetectOptions, Detected};
use crate::udp;
use crate::wire::{Queue, is_timeout};
use crate::{
    Bus, BusConfig, BusInfo, BusStats, Capabilities, DataFrame, Direction, Error, ErrorFrame,
    ErrorKind, FdFrame, Filter, Frame, IdExt as _, Message, Options, Protocol, RemoteFrame, Result,
    SoftwareFilters, Timestamp, id,
};

const NAME: &str = "udp_multicast";
/// python-can's default group, for the site.
pub const DEFAULT_GROUP_V6: Ipv6Addr = Ipv6Addr::new(
    0xFF15, 0x7079, 0x7468, 0x6F6E, 0x6465, 0x6D6F, 0x6D63, 0x6173,
);
/// python-can's group for networks without IPv6.
pub const DEFAULT_GROUP_V4: Ipv4Addr = Ipv4Addr::new(239, 74, 163, 2);
const DEFAULT_PORT: u16 = 43113;
/// More than any message has.
const MAX_DATAGRAM: usize = 4096;
/// Room for some thousand messages.
const RECEIVE_BUFFER: usize = 4 << 20;
/// How long a read waits, after which the receiving thread looks whether to stop.
const READ_TIMEOUT: Duration = Duration::from_millis(50);

/// How to open a [`UdpMulticastBus`].
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct UdpMulticastConfig {
    /// The multicast group.
    pub group: IpAddr,
    /// The UDP port.
    pub port: u16,
    /// How many routers may pass the messages on, plus one.
    pub hop_limit: u8,
    /// Whether to send and receive CAN FD frames.
    pub fd: bool,
    /// Whether to receive the frames this bus sends.
    pub receive_own_messages: bool,
}

impl Default for UdpMulticastConfig {
    /// python-can's default group, for classic CAN.
    fn default() -> Self {
        Self::new(DEFAULT_GROUP_V6)
    }
}

impl UdpMulticastConfig {
    /// A classic bus on the default port.
    pub fn new(group: impl Into<IpAddr>) -> Self {
        Self {
            group: group.into(),
            port: DEFAULT_PORT,
            hop_limit: 1,
            fd: false,
            receive_own_messages: false,
        }
    }
}

fn invalid(what: &str) -> Error {
    Error::new(ErrorKind::InvalidInput, format!("{NAME}: {what}"))
}

impl TryFrom<&BusConfig> for UdpMulticastConfig {
    type Error = Error;

    fn try_from(config: &BusConfig) -> Result<Self> {
        let group: IpAddr = match config.channel.trim() {
            "" => DEFAULT_GROUP_V6.into(),
            text => text
                .parse()
                .map_err(|_| invalid(&format!("`{text}` is not the address of a group")))?,
        };
        let mut options = Options::new(config);
        let default = Self::new(group);
        let result = Self {
            port: options.int("port")?.unwrap_or(default.port),
            hop_limit: options.int("hop_limit")?.unwrap_or(default.hop_limit),
            fd: config.is_fd(),
            receive_own_messages: config.receive_own_messages,
            ..default
        };
        options.finish();
        Ok(result)
    }
}

/// The registry's entry point.
pub(crate) fn open(config: &BusConfig) -> Result<Box<dyn Bus>> {
    Ok(Box::new(UdpMulticastBus::open(&config.try_into()?)?))
}

/// The default groups that this computer can use. Whether anyone else does isn't known.
#[allow(clippy::unnecessary_wraps)] // as every backend's
pub(crate) fn detect(_: &DetectOptions) -> Result<Vec<Detected>> {
    let groups = [IpAddr::from(DEFAULT_GROUP_V6), DEFAULT_GROUP_V4.into()];
    let usable = groups.into_iter().filter(|group| {
        // Another port, as this one may be taken by something else.
        let config = UdpMulticastConfig {
            port: 0,
            ..UdpMulticastConfig::new(*group)
        };
        receiver(&config).is_ok() && sender(&config).is_ok()
    });
    let detected = usable.map(|group| {
        let version = if group.is_ipv6() { "IPv6" } else { "IPv4" };
        let description = format!("python-can's default group for {version}");
        Detected::new(BusConfig::new(NAME, group.to_string()), description)
    });
    Ok(detected.collect())
}

/// A bus over UDP multicast.
#[derive(Debug)]
pub struct UdpMulticastBus {
    info: BusInfo,
    sender: UdpSocket,
    queue: Arc<Queue>,
    filters: SoftwareFilters,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

fn socket(config: &UdpMulticastConfig) -> io::Result<Socket> {
    let domain = if config.group.is_ipv6() {
        Domain::IPV6
    } else {
        Domain::IPV4
    };
    Socket::new(domain, Type::DGRAM, Some(SocketProtocol::UDP))
}

/// Receives what anyone sends to the group.
fn receiver(config: &UdpMulticastConfig) -> io::Result<UdpSocket> {
    let socket = socket(config)?;
    // Other programs use the same port.
    socket.set_reuse_address(true)?;
    #[cfg(all(unix, not(any(target_os = "solaris", target_os = "illumos"))))]
    socket.set_reuse_port(true)?;
    // Messages are lost when it is full. The system may allow less.
    if let Err(e) = socket.set_recv_buffer_size(RECEIVE_BUFFER) {
        log::debug!("{NAME}: the receive buffer stays small: {e}");
    }
    // Else it would get what other groups send to the port. Windows doesn't allow this.
    let address = match config.group {
        group if cfg!(unix) => group,
        IpAddr::V4(_) => Ipv4Addr::UNSPECIFIED.into(),
        IpAddr::V6(_) => Ipv6Addr::UNSPECIFIED.into(),
    };
    socket.bind(&SocketAddr::new(address, config.port).into())?;
    match &config.group {
        IpAddr::V4(group) => socket.join_multicast_v4(group, &Ipv4Addr::UNSPECIFIED)?,
        IpAddr::V6(group) => socket.join_multicast_v6(group, 0)?,
    }
    let socket = socket.into();
    udp::set_timeout(&socket, READ_TIMEOUT)?;
    Ok(socket)
}

/// A socket of its own, so that its address tells which messages are from this bus.
fn sender(config: &UdpMulticastConfig) -> io::Result<UdpSocket> {
    let socket = socket(config)?;
    if config.group.is_ipv6() {
        socket.set_multicast_hops_v6(config.hop_limit.into())?;
    } else {
        socket.set_multicast_ttl_v4(config.hop_limit.into())?;
    }
    // Port 0 is only used to try, and can't be connected to.
    let port = if config.port == 0 {
        DEFAULT_PORT
    } else {
        config.port
    };
    socket.connect(&SocketAddr::new(config.group, port).into())?;
    Ok(socket.into())
}

impl UdpMulticastBus {
    /// Joins the group.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::InvalidInput`] if the address is not that of a group, and
    /// [`ErrorKind::Initialization`] if the computer has no network where it can be used.
    pub fn open(config: &UdpMulticastConfig) -> Result<Self> {
        if !config.group.is_multicast() {
            return Err(invalid(&format!(
                "{} is not a multicast address; those are 224.0.0.0 to 239.255.255.255, and \
                 those that start with ff",
                config.group
            )));
        }
        if config.port == 0 {
            return Err(invalid("the port can't be 0"));
        }
        let failed = |e: io::Error| {
            let hint = if config.group.is_ipv6() {
                format!("; without IPv6, try the channel {DEFAULT_GROUP_V4}")
            } else {
                String::new()
            };
            let message = format!("{NAME}: can't use the group {}: {e}{hint}", config.group);
            Error::new(ErrorKind::Initialization, message).with_source(e)
        };
        let input = receiver(config).map_err(failed)?;
        let sender = sender(config).map_err(failed)?;
        let queue = Arc::new(Queue::new(NAME));
        let stop = Arc::<AtomicBool>::default();
        let receiver = Receiver {
            input,
            own: sender.local_addr().map_err(failed)?,
            own_messages: config.receive_own_messages,
            fd: config.fd,
            channel: config.group.to_string(),
            queue: Arc::clone(&queue),
            stop: Arc::clone(&stop),
        };
        let thread = thread::Builder::new()
            .name("canbus-udp".into())
            .spawn(move || receiver.run())
            .map_err(failed)?;
        let mut capabilities = Capabilities::OWN_MESSAGES | Capabilities::ERROR_FRAMES;
        capabilities.set(Capabilities::FD, config.fd);
        let protocol = if config.fd {
            Protocol::Fd
        } else {
            Protocol::Classic
        };
        Ok(Self {
            info: BusInfo::new(NAME, config.group.to_string(), protocol)
                .with_capabilities(capabilities),
            sender,
            queue,
            filters: SoftwareFilters::new(),
            stop,
            thread: Some(thread),
        })
    }
}

impl Drop for UdpMulticastBus {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

impl Bus for UdpMulticastBus {
    fn info(&self) -> &BusInfo {
        &self.info
    }

    /// The network takes the message at once, so the timeout is not used.
    fn send(&self, frame: &Frame, _timeout: Option<Duration>) -> Result<()> {
        self.info.check_send(frame)?;
        let bytes = encode(frame, Timestamp::now());
        let sent = self.sender.send(&bytes).or_else(|e| {
            // That an earlier message was refused says nothing about this one.
            if e.kind() == io::ErrorKind::ConnectionRefused {
                return self.sender.send(&bytes);
            }
            Err(e)
        });
        sent.map(drop).map_err(|e| {
            let message = format!("{NAME}: sending failed: {e}");
            Error::new(ErrorKind::Operation, message).with_source(e)
        })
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
}

/// What the receiving thread has.
struct Receiver {
    input: UdpSocket,
    /// Where this bus sends from.
    own: SocketAddr,
    own_messages: bool,
    fd: bool,
    channel: String,
    queue: Arc<Queue>,
    stop: Arc<AtomicBool>,
}

impl Receiver {
    fn receive(&self, buffer: &mut [u8]) -> io::Result<(usize, SocketAddr)> {
        udp::readable(&self.input, READ_TIMEOUT)?;
        self.input.recv_from(buffer)
    }

    fn run(&self) {
        let mut buffer = [0; MAX_DATAGRAM];
        let (mut foreign, mut dropped_fd) = (false, false);
        while !self.stop.load(Ordering::Relaxed) {
            let (len, from) = match self.receive(&mut buffer) {
                Ok(received) => received,
                Err(e) if is_timeout(&e) || e.kind() == io::ErrorKind::Interrupted => continue,
                // Windows says so if a datagram is longer than the buffer.
                Err(e) if cfg!(windows) && e.raw_os_error() == Some(10040) => continue,
                Err(e) => return self.queue.close(format!("{NAME}: receiving failed: {e}")),
            };
            let now = Timestamp::now();
            let own = (from.ip(), from.port()) == (self.own.ip(), self.own.port());
            if own && !self.own_messages {
                continue;
            }
            let Some(frame) = decode(&buffer[..len]) else {
                if !std::mem::replace(&mut foreign, true) {
                    log::warn!("{NAME}: {from} sends something else than messages");
                }
                continue;
            };
            if !self.fd && matches!(frame, Frame::Fd(_)) {
                if !std::mem::replace(&mut dropped_fd, true) {
                    log::warn!("{NAME}: dropping CAN FD frames, as the bus was opened without");
                }
                continue;
            }
            let msg = Message::new(frame, now).with_channel(self.channel.as_str());
            self.queue.push(if own {
                msg.with_direction(Direction::Tx)
            } else {
                msg
            });
        }
    }
}

/// A message as python-can sends it: a map in `MessagePack`.
fn encode(frame: &Frame, time: Timestamp) -> Vec<u8> {
    const NIL: u8 = 0xC0;
    let bool = |value| if value { 0xC3 } else { 0xC2 };
    let (id, extended) = frame
        .id()
        .map_or((0, false), |id| (id.as_raw(), id.is_extended()));
    let (brs, esi) = match frame {
        Frame::Fd(f) => (f.brs(), f.esi()),
        _ => (false, false),
    };
    // For CAN FD, python-can has the length here too.
    let len = u8::try_from(match frame {
        Frame::Remote(f) => f.dlc().into(),
        _ => frame.len(),
    })
    .unwrap_or_default();

    let mut out = vec![0x80 | 0x0B];
    let mut field = |name: &str, value: &[u8]| {
        #[allow(clippy::cast_possible_truncation)] // at most 21
        out.push(0xA0 | name.len() as u8);
        out.extend(name.as_bytes());
        out.extend(value);
    };
    let mut float = vec![0xCB];
    float.extend(time.as_secs_f64().to_be_bytes());
    field("timestamp", &float);
    let mut number = vec![0xCE];
    number.extend(id.to_be_bytes());
    field("arbitration_id", &number);
    field("is_extended_id", &[bool(extended)]);
    field(
        "is_remote_frame",
        &[bool(matches!(frame, Frame::Remote(_)))],
    );
    field("is_error_frame", &[bool(false)]);
    field("channel", &[NIL]);
    field("dlc", &[len]);
    let mut data = vec![0xC4, u8::try_from(frame.len()).unwrap_or_default()];
    data.extend(frame.data());
    field("data", &data);
    field("is_fd", &[bool(matches!(frame, Frame::Fd(_)))]);
    field("bitrate_switch", &[bool(brs)]);
    field("error_state_indicator", &[bool(esi)]);
    out
}

/// The values of `MessagePack` that a message can have.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Item<'a> {
    Nil,
    Bool(bool),
    Int(u64),
    /// Its value is of no use here.
    Float,
    Text(&'a str),
    Bytes(&'a [u8]),
}

/// Reads `MessagePack`. `None` is the end, or something that a message doesn't have.
struct Reader<'a>(&'a [u8]);

impl<'a> Reader<'a> {
    fn take(&mut self, len: usize) -> Option<&'a [u8]> {
        if len > self.0.len() {
            return None;
        }
        let (taken, rest) = self.0.split_at(len);
        self.0 = rest;
        Some(taken)
    }

    /// A big-endian number of this many bytes.
    fn number(&mut self, len: usize) -> Option<u64> {
        let bytes = self.take(len)?;
        Some(bytes.iter().fold(0, |n, b| n << 8 | u64::from(*b)))
    }

    fn map(&mut self) -> Option<usize> {
        let len = match self.number(1)? {
            n @ 0x80..=0x8F => n & 0x0F,
            0xDE => self.number(2)?,
            _ => return None,
        };
        usize::try_from(len).ok()
    }

    fn item(&mut self) -> Option<Item<'a>> {
        let tag = self.number(1)?;
        // The sizes double from one to the next.
        let size = |first: u64| 1_usize << (tag - first);
        let (len, text) = match tag {
            0x00..=0x7F => return Some(Item::Int(tag)),
            0xC0 => return Some(Item::Nil),
            0xC2 | 0xC3 => return Some(Item::Bool(tag == 0xC3)),
            0xCA | 0xCB => return self.take(4 * size(0xCA)).map(|_| Item::Float),
            0xCC..=0xCF => return self.number(size(0xCC)).map(Item::Int),
            0xA0..=0xBF => (tag & 0x1F, true),
            0xD9..=0xDB => (self.number(size(0xD9))?, true),
            0xC4..=0xC6 => (self.number(size(0xC4))?, false),
            _ => return None,
        };
        let bytes = self.take(usize::try_from(len).ok()?)?;
        Some(if text {
            Item::Text(str::from_utf8(bytes).ok()?)
        } else {
            Item::Bytes(bytes)
        })
    }
}

fn decode(bytes: &[u8]) -> Option<Frame> {
    let mut reader = Reader(bytes);
    let (mut raw, mut dlc, mut data) = (None, None, &[][..]);
    let [
        mut extended,
        mut remote,
        mut error,
        mut fd,
        mut brs,
        mut esi,
    ] = [false; 6];
    for _ in 0..reader.map()? {
        let Item::Text(name) = reader.item()? else {
            return None;
        };
        let value = reader.item()?;
        let flag = matches!(value, Item::Bool(true));
        match (name, value) {
            ("arbitration_id", Item::Int(value)) => raw = u32::try_from(value).ok(),
            ("dlc", Item::Int(value)) => dlc = u8::try_from(value).ok(),
            ("data", Item::Bytes(value)) => data = value,
            ("is_extended_id", _) => extended = flag,
            ("is_remote_frame", _) => remote = flag,
            ("is_error_frame", _) => error = flag,
            ("is_fd", _) => fd = flag,
            ("bitrate_switch", _) => brs = flag,
            ("error_state_indicator", _) => esi = flag,
            _ => {}
        }
    }
    let raw = raw?;
    if error {
        // Messages of python-can's socketcan have the details, others nothing.
        let mut details = [0; 8];
        let len = data.len().min(8);
        details[..len].copy_from_slice(&data[..len]);
        return Some(ErrorFrame::from_linux(raw & 0x1FFF_FFFF, details).into());
    }
    let id = if extended {
        id::extended(raw).ok()?
    } else {
        id::standard(u16::try_from(raw).ok()?).ok()?
    };
    Some(if remote {
        RemoteFrame::new(id, dlc?).ok()?.into()
    } else if fd {
        let frame = FdFrame::new(id, data).ok()?;
        frame.with_brs(brs).with_esi(esi).into()
    } else {
        DataFrame::new(id, data).ok()?.into()
    })
}

#[cfg(test)]
mod tests {
    use proptest::prelude::*;

    use super::*;

    fn frames() -> Vec<Frame> {
        let (standard, extended) = (
            id::standard(0x123).unwrap(),
            id::extended(0x1234_5678).unwrap(),
        );
        vec![
            DataFrame::new(standard, &[1, 2, 3]).unwrap().into(),
            DataFrame::new(extended, &[]).unwrap().into(),
            RemoteFrame::new(standard, 5).unwrap().into(),
            FdFrame::new(extended, &[7; 64])
                .unwrap()
                .with_brs(true)
                .into(),
            FdFrame::new(standard, &[]).unwrap().with_esi(true).into(),
        ]
    }

    #[test]
    fn messages_survive() {
        for frame in frames() {
            let bytes = encode(&frame, Timestamp::now());
            assert_eq!(decode(&bytes), Some(frame.clone()));
            for end in 0..bytes.len() {
                assert_eq!(decode(&bytes[..end]), None, "{frame:?} up to {end}");
            }
        }
    }

    /// What python-can 4.6 sends for `Message(timestamp=1.5, arbitration_id=0x123,
    /// is_extended_id=False, data=[1, 2], channel="x")`.
    #[test]
    fn reads_python_can() {
        let mut bytes = vec![0x8B];
        let mut field = |name: &str, value: &[u8]| {
            bytes.push(0xA0 | u8::try_from(name.len()).unwrap());
            bytes.extend(name.as_bytes());
            bytes.extend(value);
        };
        field("timestamp", &[0xCB, 0x3F, 0xF8, 0, 0, 0, 0, 0, 0]);
        field("arbitration_id", &[0xCD, 0x01, 0x23]);
        field("is_extended_id", &[0xC2]);
        field("is_remote_frame", &[0xC2]);
        field("is_error_frame", &[0xC2]);
        field("channel", &[0xA1, b'x']);
        field("dlc", &[2]);
        field("data", &[0xC4, 2, 1, 2]);
        field("is_fd", &[0xC2]);
        field("bitrate_switch", &[0xC2]);
        field("error_state_indicator", &[0xC2]);
        let want = DataFrame::new(id::standard(0x123).unwrap(), &[1, 2]).unwrap();
        assert_eq!(decode(&bytes), Some(want.into()));
    }

    #[test]
    fn options() {
        let config = UdpMulticastConfig::try_from(&BusConfig::new(NAME, "")).unwrap();
        assert_eq!(config, UdpMulticastConfig::default());
        let config = BusConfig::new(NAME, "239.1.2.3")
            .with_extra("port", 5000)
            .with_extra("hop_limit", 3);
        let config = UdpMulticastConfig::try_from(&config).unwrap();
        assert_eq!((config.port, config.hop_limit), (5000, 3));
        for bad in ["localhost", "can0"] {
            assert!(UdpMulticastConfig::try_from(&BusConfig::new(NAME, bad)).is_err());
        }
        let config = UdpMulticastConfig::new(Ipv4Addr::LOCALHOST);
        let error = UdpMulticastBus::open(&config).unwrap_err();
        assert_eq!(error.kind(), ErrorKind::InvalidInput);
    }

    proptest! {
        #[test]
        fn anything_can_arrive(bytes in proptest::collection::vec(any::<u8>(), 0..200)) {
            let _ = decode(&bytes);
        }
    }
}
