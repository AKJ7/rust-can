//! Linux's `SocketCAN`: any adapter with a kernel driver, and virtual interfaces.
//!
//! The channel is the name of a network interface that is up, such as `can0`. Opened
//! through [`open`](crate::open), the interface name is `socketcan`, and these options
//! are read from [`BusConfig::extra`]:
//!
//! | Option | Default | |
//! | --- | --- | --- |
//! | `local_loopback` | true | whether other programs on this computer see what this bus sends |
//! | `ignore_rx_error_frames` | false | don't receive error frames |
//! | `receive_buffer` | the system's | bytes of received frames that the kernel keeps for this bus |
//! | `xl` | false | fail unless the interface supports CAN XL |
//!
//! - **CAN FD** is on if the interface has it, whether or not it was asked for. Asking
//!   for it on an interface without it is an error.
//! - **CAN XL** is on in the same way, from Linux 6.2 on. An adapter's interface has it after
//!   `ip link set can0 type can bitrate 500000 xbitrate 10000000 xl on`, and a virtual one
//!   after `ip link set vcan0 mtu 2060`. Before Linux 6.9, only frames with VCID 0 are
//!   received, and all are sent with it.
//! - **Bitrates** belong to the interface and are usually set by the administrator.
//!   Giving one makes sure of it: if the interface runs at another, it is changed,
//!   which needs `CAP_NET_ADMIN` and briefly takes the interface down for everyone.
//! - **Timestamps** come from the adapter if it has them, else from the kernel.
//!   Adapters whose clock doesn't show the time of day are aligned to the kernel's at
//!   the first frame.
//! - **Lost frames:** if the program is too slow, the kernel's buffer gets full and it drops
//!   frames. [`Bus::stats`] counts them, and a [`Notifier`](crate::Notifier) reports them. Each
//!   frame takes several hundred bytes of the buffer. More than `net.core.rmem_max` needs
//!   `CAP_NET_ADMIN`.
//! - **Periodic sending** ([`Periodic`](crate::Periodic)) is done by the kernel's broadcast
//!   manager. While the interface is down, it skips frames without an error. If another
//!   program on this computer sends exactly the same frame as a periodic task of this
//!   bus, the bus takes it for its own.

mod bcm;
mod bitrate;
mod sys;
mod wire;

#[cfg(feature = "tokio")]
mod asynchronous;

use std::fs;
use std::io;
use std::os::fd::{AsFd, AsRawFd, BorrowedFd, RawFd};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Mutex, OnceLock, PoisonError};
use std::thread;
use std::time::{Duration, Instant};

use socketcan::{
    CanFdSocket, CanFilter, CanInterface, SOF_TIMESTAMPING_OPT_CMSG, SOF_TIMESTAMPING_RAW_HARDWARE,
    SOF_TIMESTAMPING_RX_HARDWARE, SOF_TIMESTAMPING_RX_SOFTWARE, SOF_TIMESTAMPING_SOFTWARE, Socket,
    SocketOptions,
};

#[cfg(feature = "tokio")]
pub use asynchronous::AsyncSocketCanBus;

use crate::detect::{self, DetectOptions, Detected};
use crate::poll::{self, Interest};
use crate::{
    Bus, BusConfig, BusInfo, BusState, BusStats, Capabilities, Channel, CyclicTask, Direction,
    Error, ErrorKind, Filter, Frame, Message, Options, Protocol, Result, SoftwareFilters,
    Timestamp, TimestampSource, Timing,
};
use bcm::BroadcastManager;
use bitrate::Bitrates;

/// The most filters the kernel takes (`CAN_RAW_FILTER_MAX`).
const MAX_KERNEL_FILTERS: usize = 512;
/// How long to wait before trying again when the interface's transmit queue is full.
/// The kernel has no event for when it has room.
const QUEUE_FULL_PAUSE: Duration = Duration::from_millis(1);

/// How many frames are received with one system call.
const FRAMES_PER_CALL: usize = 64;

// From `linux/can/netlink.h`.
const CAN_STATE_ERROR_WARNING: u32 = 1;
const CAN_STATE_ERROR_PASSIVE: u32 = 2;
const CAN_STATE_BUS_OFF: u32 = 3;
const CAN_STATE_STOPPED: u32 = 4;

/// How to open a [`SocketCanBus`].
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
#[allow(clippy::struct_excessive_bools)] // independent options
pub struct SocketCanConfig {
    /// The network interface, such as `can0`.
    pub channel: String,
    /// Fail unless the interface supports CAN FD.
    pub fd: bool,
    /// Fail unless the interface supports CAN XL.
    pub xl: bool,
    /// The bitrate the interface must run at, if it matters.
    pub bitrate: Option<u32>,
    /// The data phase bitrate it must run at. Only used with a bitrate.
    pub data_bitrate: Option<u32>,
    /// Where bits are sampled, in tenths of a percent, when the bitrate has to be set.
    pub sample_point: Option<u32>,
    /// The same for the data phase.
    pub data_sample_point: Option<u32>,
    /// Whether to receive the frames this bus sends.
    pub receive_own_messages: bool,
    /// Whether other sockets on this computer receive what this bus sends. Own
    /// messages need it too.
    pub local_loopback: bool,
    /// Whether to receive error frames.
    pub error_frames: bool,
    /// How many bytes of received frames the kernel keeps. The system's default if `None`.
    pub receive_buffer: Option<usize>,
}

impl SocketCanConfig {
    /// The interface as it is set up.
    pub fn new(channel: impl Into<String>) -> Self {
        Self {
            channel: channel.into(),
            fd: false,
            xl: false,
            bitrate: None,
            data_bitrate: None,
            sample_point: None,
            data_sample_point: None,
            receive_own_messages: false,
            local_loopback: true,
            error_frames: true,
            receive_buffer: None,
        }
    }
}

impl TryFrom<&BusConfig> for SocketCanConfig {
    type Error = Error;

    fn try_from(config: &BusConfig) -> Result<Self> {
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)] // 0 to 1000
        let tenths = |percent: f64| (percent * 10.0).round() as u32;
        let (sample_point, data_sample_point) = match &config.timing {
            Some(Timing::Classic(t)) => (Some(tenths(t.sample_point())), None),
            Some(Timing::Fd(t)) => (
                Some(tenths(t.nom_sample_point())),
                Some(tenths(t.data_sample_point())),
            ),
            None => (None, None),
        };
        let mut options = Options::new(config);
        let result = Self {
            fd: config.is_fd(),
            xl: options.bool("xl")?.unwrap_or(false),
            bitrate: config.nominal_bitrate(),
            data_bitrate: config.data_bitrate(),
            sample_point,
            data_sample_point,
            receive_own_messages: config.receive_own_messages,
            local_loopback: options.bool("local_loopback")?.unwrap_or(true),
            error_frames: !options.bool("ignore_rx_error_frames")?.unwrap_or(false),
            receive_buffer: options.int("receive_buffer")?,
            ..Self::new(&config.channel)
        };
        options.finish();
        Ok(result)
    }
}

/// The computer's CAN interfaces.
#[allow(clippy::unnecessary_wraps)] // as every backend's
pub(crate) fn detect(_: &DetectOptions) -> Result<Vec<Detected>> {
    let interfaces = detect::network_interfaces().into_iter();
    let detected = interfaces.map(|i| {
        let description = match (i.product.as_str(), i.driver.as_str()) {
            ("", "") => "virtual interface".to_owned(),
            ("", driver) => format!("driver {driver}"),
            (product, driver) => format!("{product}, driver {driver}"),
        };
        Detected::new(BusConfig::new("socketcan", i.name), description)
    });
    Ok(detected.collect())
}

/// The registry's entry point.
pub(crate) fn open(config: &BusConfig) -> Result<Box<dyn Bus>> {
    Ok(Box::new(SocketCanBus::open(&config.try_into()?)?))
}

/// The registry's entry point for async buses.
#[cfg(feature = "tokio")]
pub(crate) fn open_async(config: &BusConfig) -> Result<Box<dyn crate::DynAsyncBus>> {
    let bus = SocketCanBus::open(&config.try_into()?)?;
    Ok(Box::new(AsyncSocketCanBus::new(bus)?))
}

/// A raw CAN socket on one network interface.
///
/// ```no_run
/// use canbus::socketcan::{SocketCanBus, SocketCanConfig};
/// use canbus::Bus;
///
/// let bus = SocketCanBus::open(&SocketCanConfig::new("can0"))?;
/// while let Some(msg) = bus.recv(None)? {
///     println!("{:?}", msg.frame);
/// }
/// # Ok::<(), canbus::Error>(())
/// ```
#[derive(Debug)]
pub struct SocketCanBus {
    info: BusInfo,
    socket: CanFdSocket,
    interface: CanInterface,
    channel: Channel,
    /// Applied again to what the socket received before the filters changed.
    filters: SoftwareFilters,
    /// What to add to the adapter's clock to get the time of day, in nanoseconds.
    clock_offset: OnceLock<i128>,
    /// The kernel says only once that the interface is gone.
    gone: AtomicBool,
    /// Sends periodic frames, if the kernel has it.
    bcm: Option<BroadcastManager>,
    receive_own_messages: bool,
    xl: bool,
    /// How many frames were dropped, and the kernel's counter then, which can start again.
    dropped: Mutex<(u64, u32)>,
}

impl SocketCanBus {
    /// Opens a socket on an interface.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Initialization`] if there is no such CAN interface, it is down, or
    /// it can't do what the configuration asks for.
    pub fn open(config: &SocketCanConfig) -> Result<Self> {
        let name = config.channel.as_str();
        if name.is_empty() {
            return Err(Error::new(
                ErrorKind::InvalidInput,
                "socketcan needs a channel: the name of a network interface, such as can0",
            ));
        }
        let interface = CanInterface::open(name).map_err(|e| {
            let what = format!("there is no network interface `{name}`");
            initialization(&what, e.into())
        })?;
        if let Some(nominal) = config.bitrate {
            let wanted = Bitrates {
                nominal,
                sample_point: config.sample_point,
                data: config.data_bitrate,
                data_sample_point: config.data_sample_point,
            };
            bitrate::set(&interface, name, &wanted)?;
        }

        let socket = CanFdSocket::open(name)
            .map_err(|e| initialization(&format!("can't open `{name}` as a CAN interface"), e))?;
        let mtu = sys::mtu(socket.as_fd(), name)
            .map_err(|e| initialization(&format!("can't read the MTU of {name}"), e))?;
        let fd = mtu >= sys::FD_MTU;
        if config.fd && !fd {
            return Err(Error::new(
                ErrorKind::Initialization,
                format!(
                    "{name} is not set up for CAN FD: its MTU is {mtu}, not {}",
                    sys::FD_MTU
                ),
            ));
        }
        let xl = mtu >= sys::XL_MIN_MTU && enable_xl(&socket, name);
        if config.xl && !xl {
            return Err(Error::new(
                ErrorKind::Initialization,
                format!(
                    "{name} is not set up for CAN XL (its MTU is {mtu}), or this Linux is too old"
                ),
            ));
        }
        let hardware_timestamps = socket.has_hw_timestamps();
        configure(&socket, config)
            .map_err(|e| initialization(&format!("can't set up the socket on {name}"), e))?;
        // An interface that is down makes binding succeed but leaves this error.
        if let Ok(Some(e)) = socket.as_raw_socket().take_error() {
            let hint = if e.raw_os_error() == Some(libc::ENETDOWN) {
                format!("{name} is down (`sudo ip link set {name} up` starts it)")
            } else {
                format!("can't use {name}")
            };
            return Err(initialization(&hint, e));
        }

        let mut capabilities = Capabilities::HARDWARE_FILTERS;
        capabilities.set(Capabilities::FD, fd);
        capabilities.set(Capabilities::XL, xl);
        capabilities.set(Capabilities::OWN_MESSAGES, config.local_loopback);
        capabilities.set(Capabilities::ERROR_FRAMES, config.error_frames);
        capabilities.set(Capabilities::HARDWARE_TIMESTAMPS, hardware_timestamps);
        // It always loops back, so it can't be used when that is not wanted.
        let bcm = if config.local_loopback {
            BroadcastManager::open(name)
                .inspect_err(|e| log::info!("socketcan: no broadcast manager: {e}"))
                .ok()
        } else {
            None
        };
        capabilities.set(Capabilities::PERIODIC, bcm.is_some());
        let protocol = match (xl, fd) {
            (true, _) => Protocol::Xl,
            (false, true) => Protocol::Fd,
            (false, false) => Protocol::Classic,
        };
        let mut info = BusInfo::new("socketcan", name, protocol).with_capabilities(capabilities);
        // Informative only, so failing to read them doesn't matter.
        if let Ok(details) = interface.details() {
            info.bitrate = details.can.bit_timing.map(|t| t.bitrate);
            info.data_bitrate = details.can.data_bit_timing.map(|t| t.bitrate);
        }
        info.driver = driver(name);
        Ok(Self {
            info,
            socket,
            interface,
            channel: name.into(),
            filters: SoftwareFilters::new(),
            clock_offset: OnceLock::new(),
            gone: AtomicBool::new(false),
            bcm,
            receive_own_messages: config.receive_own_messages,
            xl,
            dropped: Mutex::default(),
        })
    }

    /// Receives a message if one is waiting. It has not been filtered.
    fn try_receive(&self) -> Result<Option<Message>> {
        let (mut short, mut long);
        let buffer: &mut [u8] = if self.xl {
            long = [0; sys::XL_MTU];
            &mut long
        } else {
            short = [0; sys::FD_MTU];
            &mut short
        };
        loop {
            let received = match sys::receive(self.socket.as_fd(), buffer) {
                Ok(received) => received,
                Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => {
                    return self.check_open().map(|()| None);
                }
                Err(e) => return Err(self.failed("receiving", e)),
            };
            if let Some(msg) = self.message(&received, &buffer[..received.len]) {
                return Ok(Some(msg));
            }
        }
    }

    /// Adds the messages that are waiting, up to `max`. They have not been filtered.
    fn try_receive_batch(&self, messages: &mut Vec<Message>, max: usize) -> Result<usize> {
        let size = if self.xl { sys::XL_MTU } else { sys::FD_MTU };
        let (start, per_call) = (messages.len(), max.min(FRAMES_PER_CALL));
        let mut buffers = sys::Buffers::new(per_call, size);
        loop {
            let count = messages.len() - start;
            if count == max {
                return Ok(count);
            }
            let wanted = per_call.min(max - count);
            let received = buffers.receive(self.socket.as_fd(), wanted, |received, bytes| {
                messages.extend(self.message(received, bytes));
            });
            match received {
                // Less than there was room for, so that was all.
                Ok(n) if n < wanted => return Ok(messages.len() - start),
                Ok(_) => {}
                Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => {
                    let count = messages.len() - start;
                    return self.check_open().map(|()| count);
                }
                Err(e) => return Err(self.failed("receiving", e)),
            }
        }
    }

    /// The message in what was received, unless it is not for the program.
    fn message(&self, received: &sys::Received, bytes: &[u8]) -> Option<Message> {
        let frame = match wire::decode(bytes) {
            Some(Ok(frame)) => frame,
            Some(Err(e)) => {
                log::warn!("socketcan: dropped a malformed frame: {e}");
                return None;
            }
            None => {
                log::warn!("socketcan: dropped a frame of {} bytes", received.len);
                return None;
            }
        };
        // The kernel only knows the frames of this very socket as its own.
        let periodic = received.local
            && !received.own
            && self
                .bcm
                .as_ref()
                .is_some_and(|bcm| bcm.sent(&frame, received.software));
        if periodic && !self.receive_own_messages {
            return None;
        }
        let direction = if received.own || periodic {
            Direction::Tx
        } else {
            Direction::Rx
        };
        Some(
            Message::new(frame, self.timestamp(received))
                .with_channel(self.channel.clone())
                .with_direction(direction),
        )
    }

    /// Receives with `receive` once there is something, which it returns `None` for if not.
    fn wait_for<T>(
        &self,
        timeout: Option<Duration>,
        mut receive: impl FnMut() -> Result<Option<T>>,
    ) -> Result<Option<T>> {
        let deadline = timeout.and_then(|t| Instant::now().checked_add(t));
        loop {
            if let Some(received) = receive()? {
                return Ok(Some(received));
            }
            let remaining = deadline.map(|d| d.saturating_duration_since(Instant::now()));
            let ready = poll::wait(self.as_fd(), Interest::Readable, remaining)
                .map_err(|e| self.failed("receiving", e))?;
            if !ready {
                return Ok(None);
            }
        }
    }

    fn timestamp(&self, received: &sys::Received) -> Timestamp {
        let software = received.software.map_or_else(Timestamp::now, |nanos| {
            Timestamp::from_nanos(nanos, TimestampSource::Driver)
        });
        let Some(hardware) = received.hardware else {
            return software;
        };
        let offset = self
            .clock_offset
            .get_or_init(|| clock_offset(hardware, software.as_nanos()));
        u64::try_from(i128::from(hardware) + offset).map_or(software, |nanos| {
            Timestamp::from_nanos(nanos, TimestampSource::Hardware)
        })
    }

    /// Sends if there is room now.
    fn try_send(&self, bytes: &[u8]) -> Result<Sent> {
        loop {
            self.check_open()?;
            let Err(e) = self.socket.as_raw_socket().send(bytes) else {
                return Ok(Sent::Yes);
            };
            return match e.raw_os_error() {
                Some(libc::EINTR) => continue,
                Some(libc::EAGAIN) => Ok(Sent::SocketFull),
                Some(libc::ENOBUFS) => Ok(Sent::QueueFull),
                _ => Err(self.failed("sending", e)),
            };
        }
    }

    /// The bytes of a frame that this bus can send.
    fn encode(&self, frame: &Frame) -> Result<wire::Encoded> {
        self.info.check_send(frame)?;
        wire::encode(frame).ok_or_else(|| {
            Error::new(
                ErrorKind::Unsupported,
                "socketcan can't send this kind of frame",
            )
        })
    }

    fn check_open(&self) -> Result<()> {
        if self.gone.load(Ordering::Relaxed) {
            return Err(self.closed());
        }
        Ok(())
    }

    fn closed(&self) -> Error {
        Error::new(
            ErrorKind::Closed,
            format!("the network interface {} is gone", self.info.channel),
        )
    }

    fn failed(&self, doing: &str, e: io::Error) -> Error {
        let name = &self.info.channel;
        let code = e.raw_os_error();
        if matches!(code, Some(libc::ENODEV | libc::ENXIO)) {
            self.gone.store(true, Ordering::Relaxed);
            return self.closed().with_source(e);
        }
        let message = if code == Some(libc::ENETDOWN) {
            format!("{name} is down")
        } else {
            format!("{doing} on {name} failed: {e}")
        };
        let error = Error::new(ErrorKind::Operation, message);
        match code {
            Some(code) => error.with_code(code.into()),
            None => error,
        }
        .with_source(e)
    }
}

/// How an attempt to send went.
enum Sent {
    Yes,
    /// The socket's buffer is full; it becomes writable when it isn't.
    SocketFull,
    /// The interface's queue is full, which nothing announces the end of.
    QueueFull,
}

/// What aligns an adapter's clock with the time of day: nothing if it already shows it.
fn clock_offset(hardware: u64, software: u64) -> i128 {
    let offset = i128::from(software) - i128::from(hardware);
    if offset.abs() < 1_000_000_000 {
        0
    } else {
        offset
    }
}

fn initialization(what: &str, e: io::Error) -> Error {
    let error = Error::new(ErrorKind::Initialization, format!("{what}: {e}"));
    match e.raw_os_error() {
        Some(code) => error.with_code(code.into()),
        None => error,
    }
    .with_source(e)
}

/// Whether the kernel has CAN XL for this socket now.
fn enable_xl(socket: &CanFdSocket, name: &str) -> bool {
    if let Err(e) = sys::enable_xl(socket.as_fd()) {
        log::info!("socketcan: no CAN XL on {name}: {e}");
        return false;
    }
    if let Err(e) = sys::pass_vcids(socket.as_fd()) {
        log::warn!("socketcan: CAN XL frames on {name} are limited to VCID 0: {e}");
    }
    true
}

fn configure(socket: &CanFdSocket, config: &SocketCanConfig) -> io::Result<()> {
    if let Some(wanted) = config.receive_buffer {
        let size = sys::set_receive_buffer(socket.as_fd(), wanted)?;
        if size < wanted {
            log::warn!(
                "socketcan: the receive buffer has {size} bytes, not {wanted}; `sudo sysctl -w \
                 net.core.rmem_max={wanted}` allows more"
            );
        }
    }
    socket.set_nonblocking(true)?;
    socket.set_loopback(config.local_loopback)?;
    socket.set_recv_own_msgs(config.receive_own_messages)?;
    if config.error_frames {
        socket.set_error_filter_accept_all()?;
    } else {
        socket.set_error_filter_drop_all()?;
    }
    socket.set_timestamping(
        SOF_TIMESTAMPING_RX_HARDWARE
            | SOF_TIMESTAMPING_RAW_HARDWARE
            | SOF_TIMESTAMPING_RX_SOFTWARE
            | SOF_TIMESTAMPING_SOFTWARE
            | SOF_TIMESTAMPING_OPT_CMSG,
    )
}

/// The kernel's forms of a filter. They pass at least the frames the filter does.
fn kernel_filters(filter: &Filter, xl: bool) -> impl Iterator<Item = CanFilter> {
    // The kernel compares an XL frame's priority and VCID as one number, but takes the VCID
    // out if a filter is for standard identifiers. A frame that passes both comes once.
    let priority = xl && filter.extended_only().is_none();
    let priority = priority.then(|| Filter::standard(filter.id(), filter.mask()));
    [
        Some(kernel_filter(filter)),
        priority.as_ref().map(kernel_filter),
    ]
    .into_iter()
    .flatten()
}

fn kernel_filter(filter: &Filter) -> CanFilter {
    const EXTENDED: u32 = 0x8000_0000;
    const ID: u32 = 0x1FFF_FFFF;
    let (id, mask) = (filter.id() & ID, filter.mask() & ID);
    match filter.extended_only() {
        None => CanFilter::new(id, mask),
        Some(false) => CanFilter::new(id, mask | EXTENDED),
        Some(true) => CanFilter::new(id | EXTENDED, mask | EXTENDED),
    }
}

impl AsRawFd for SocketCanBus {
    fn as_raw_fd(&self) -> RawFd {
        self.socket.as_raw_fd()
    }
}

impl AsFd for SocketCanBus {
    fn as_fd(&self) -> BorrowedFd<'_> {
        self.socket.as_fd()
    }
}

/// The interface's driver and the version of Linux, of which it is a part.
fn driver(interface: &str) -> Option<String> {
    // Virtual interfaces have no device.
    let driver = fs::read_link(format!("/sys/class/net/{interface}/device/driver")).ok()?;
    let driver = driver.file_name()?.to_str()?;
    let release = fs::read_to_string("/proc/sys/kernel/osrelease").ok()?;
    Some(format!("{driver}, Linux {}", release.trim()))
}

impl Bus for SocketCanBus {
    fn info(&self) -> &BusInfo {
        &self.info
    }

    fn send(&self, frame: &Frame, timeout: Option<Duration>) -> Result<()> {
        let bytes = self.encode(frame)?;
        // A timeout too long to represent is the same as none.
        let deadline = timeout.and_then(|t| Instant::now().checked_add(t));
        loop {
            let sent = self.try_send(bytes.as_ref())?;
            if matches!(sent, Sent::Yes) {
                return Ok(());
            }
            let remaining = deadline.map(|d| d.saturating_duration_since(Instant::now()));
            if remaining == Some(Duration::ZERO) {
                return Err(Error::new(
                    ErrorKind::Timeout,
                    format!(
                        "the transmit queue of {} stayed full; is another node connected?",
                        self.info.channel
                    ),
                ));
            }
            if matches!(sent, Sent::SocketFull) {
                poll::wait(self.as_fd(), Interest::Writable, remaining)
                    .map_err(|e| self.failed("sending", e))?;
            } else {
                thread::sleep(remaining.map_or(QUEUE_FULL_PAUSE, |r| r.min(QUEUE_FULL_PAUSE)));
            }
        }
    }

    fn recv(&self, timeout: Option<Duration>) -> Result<Option<Message>> {
        self.filters
            .recv(timeout, |t| self.wait_for(t, || self.try_receive()))
    }

    fn recv_batch(
        &self,
        messages: &mut Vec<Message>,
        max: usize,
        timeout: Option<Duration>,
    ) -> Result<usize> {
        self.filters
            .recv_batch(messages, max, timeout, |messages, max, timeout| {
                let count = self.wait_for(timeout, || {
                    let count = self.try_receive_batch(messages, max)?;
                    Ok((count > 0).then_some(count))
                })?;
                Ok(count.unwrap_or(0))
            })
    }

    /// The frames that the kernel dropped. `None` before Linux 4.12.
    fn stats(&self) -> Result<BusStats> {
        let mut dropped = self.dropped.lock().unwrap_or_else(PoisonError::into_inner);
        Ok(match sys::dropped(self.as_fd()) {
            Ok(counter) => {
                let (total, last) = &mut *dropped;
                *total += u64::from(counter.wrapping_sub(*last));
                *last = counter;
                BusStats::new().with_rx_dropped(*total)
            }
            Err(e) => {
                log::debug!("socketcan: can't count dropped frames: {e}");
                BusStats::new()
            }
        })
    }

    fn set_filters(&self, filters: &[Filter]) -> Result<()> {
        let kernel: Vec<CanFilter> = filters
            .iter()
            .flat_map(|f| kernel_filters(f, self.xl))
            .collect();
        let result = if kernel.is_empty() || kernel.len() > MAX_KERNEL_FILTERS {
            self.socket.set_filter_accept_all()
        } else {
            self.socket.set_filters(&kernel)
        };
        result.map_err(|e| self.failed("setting filters", e))?;
        self.filters.set(filters, false);
        Ok(())
    }

    fn send_periodic(
        &self,
        frames: &[Frame],
        period: Duration,
        duration: Option<Duration>,
    ) -> Result<Option<Box<dyn CyclicTask>>> {
        for frame in frames {
            self.info.check_send(frame)?;
        }
        self.check_open()?;
        let Some(bcm) = &self.bcm else {
            return Ok(None);
        };
        let task = bcm
            .start(frames, period, duration)
            .map_err(|e| self.failed("sending periodically", e))?;
        Ok(task.map(|task| Box::new(task) as Box<dyn CyclicTask>))
    }

    /// The controller's state. Virtual interfaces have none and are always active.
    fn state(&self) -> Result<BusState> {
        self.check_open()?;
        let details = self.interface.details().map_err(|e| {
            Error::new(
                ErrorKind::Operation,
                format!("can't read the state of {}: {e}", self.info.channel),
            )
        })?;
        let listen_only = details
            .can
            .ctrl_mode
            .is_some_and(|m| m.has_mode(socketcan::CanCtrlMode::ListenOnly));
        // The crate doesn't export the enum, but its values are the kernel's.
        match details.can.state.map(|s| s as u32) {
            Some(CAN_STATE_BUS_OFF) => Ok(BusState::BusOff),
            Some(CAN_STATE_STOPPED) => Err(Error::new(
                ErrorKind::Operation,
                format!("{} is down", self.info.channel),
            )),
            _ if listen_only => Ok(BusState::ListenOnly),
            Some(CAN_STATE_ERROR_WARNING) => Ok(BusState::Warning),
            Some(CAN_STATE_ERROR_PASSIVE) => Ok(BusState::Passive),
            _ => Ok(BusState::Active),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn adapter_clocks_are_aligned() {
        let now = 1_700_000_000_000_000_000;
        // One that shows the time of day is kept as it is.
        assert_eq!(clock_offset(now - 3_000, now), 0);
        // One that counts from when the adapter was plugged in is not.
        assert_eq!(clock_offset(5_000, now), i128::from(now) - 5_000);
    }

    #[test]
    fn missing_interfaces() {
        let open = |name: &str| SocketCanBus::open(&SocketCanConfig::new(name)).unwrap_err();
        assert_eq!(open("").kind(), ErrorKind::InvalidInput);
        for name in ["canbus-none", "a-name-too-long-for-an-interface"] {
            let err = open(name);
            assert_eq!(err.kind(), ErrorKind::Initialization);
            assert!(err.message().contains(name), "{err}");
        }
    }
}
