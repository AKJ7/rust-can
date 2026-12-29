//! Kvaser's adapters, through CANlib.
//!
//! CANlib comes with Kvaser's drivers for Windows and Linux.
//!
//! Opened through [`open`](crate::open), the interface name is `kvaser`. The channel is
//! CANlib's number for it, from 0 (the default), which depends on the order in which the
//! adapters were plugged in. `serial:12345/2` doesn't: it is the second channel of the
//! adapter with serial number 12345, as they are numbered on the adapter. Without `/2`, it
//! is the first. These options are read from [`BusConfig::extra`]:
//!
//! | Option | Default | |
//! | --- | --- | --- |
//! | `driver_mode` | true | false for listen-only |
//! | `accept_virtual` | true | whether to open Kvaser's virtual channels |
//! | `exclusive` | false | don't share the channel with other programs |
//! | `override_exclusive` | false | open it even if another program has it exclusively |
//! | `no_init_access` | false | leave the bitrate as another program set it |
//! | `fd_non_iso` | false | the CAN FD of before the ISO standard |
//! | `library` | | the path of the library; else `RUST_CAN_KVASER_LIBRARY` |
//!
//! - **Bitrates** default to 500 kbit/s, and the data bitrate to the nominal one.
//! - **Own messages:** CANlib can't tell what this bus sent from what other programs on
//!   this computer sent on the same channel, so this bus receives either both, as
//!   [`Direction::Tx`], or neither.
//! - **Bus-off:** setting [`BusState::Active`] restarts the controller, unless another
//!   program has the channel open too.

mod sys;

use std::path::PathBuf;
use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::{Duration, Instant};

use crate::detect::{self, DetectOptions, Detected};
use crate::vendor::{self, Clock, RawFrame, Reading, Receiver, lock};
use crate::{
    Bus, BusConfig, BusInfo, BusState, BusStats, Capabilities, Channel, Direction, Error,
    ErrorClass, ErrorFrame, ErrorKind, Filter, Frame, IdExt as _, Message, Options, Protocol,
    ProtocolViolation, Result, Samples, SoftwareFilters, Timestamp, Timing,
};
use sys::{Driver, Handle, Params, Received, Status};

/// The clocks that python-can uses CANlib with.
const CLASSIC_CLOCK: u32 = 16_000_000;
const FD_CLOCK: u32 = 80_000_000;
/// The longest wait in the driver, as changing the state has to wait for it too.
const READ_WAIT: Duration = Duration::from_millis(100);
/// How long closing waits for frames that were not sent yet, in milliseconds.
const CLOSE_WAIT: u32 = 100;

/// CANlib's constants for common bitrates. The odd ones are rounded in their names, so both
/// forms are here.
const BITRATES: &[(u32, i32)] = &[
    (1_000_000, -1),
    (500_000, -2),
    (250_000, -3),
    (125_000, -4),
    (100_000, -5),
    (62_000, -6),
    (62_500, -6),
    (50_000, -7),
    (83_000, -8),
    (83_333, -8),
    (10_000, -9),
];

/// The same for either phase of CAN FD, with sample points of 80% (60% for the last).
const FD_BITRATES: &[(u32, i32)] = &[
    (500_000, -1000),
    (1_000_000, -1001),
    (2_000_000, -1002),
    (4_000_000, -1003),
    (8_000_000, -1004),
];

/// How to open a [`KvaserBus`].
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
#[allow(clippy::struct_excessive_bools)] // independent options
pub struct KvaserConfig {
    /// CANlib's number for the channel, or `serial:<serial number>/<channel from 1>`.
    pub channel: String,
    /// Whether to open the channel for CAN FD.
    pub fd: bool,
    /// Whether to use the CAN FD of before the ISO standard.
    pub fd_non_iso: bool,
    /// The nominal bitrate.
    pub bitrate: u32,
    /// The data phase bitrate; the nominal one if `None`.
    pub data_bitrate: Option<u32>,
    /// An exact bit timing instead of the bitrates.
    pub timing: Option<Timing>,
    /// Whether to receive the frames that this computer sends on the channel.
    pub receive_own_messages: bool,
    /// Whether to start in listen-only mode.
    pub listen_only: bool,
    /// Whether to open Kvaser's virtual channels.
    pub accept_virtual: bool,
    /// Whether to keep other programs from opening the channel.
    pub exclusive: bool,
    /// Whether to open it even if another program has it exclusively.
    pub override_exclusive: bool,
    /// Whether to leave the bitrate as another program set it.
    pub no_init_access: bool,
    /// Where CANlib is, if not where the system looks.
    pub library: Option<PathBuf>,
}

impl KvaserConfig {
    /// A classic bus at 500 kbit/s.
    pub fn new(channel: impl Into<String>) -> Self {
        Self {
            channel: channel.into(),
            fd: false,
            fd_non_iso: false,
            bitrate: vendor::DEFAULT_BITRATE,
            data_bitrate: None,
            timing: None,
            receive_own_messages: false,
            listen_only: false,
            accept_virtual: true,
            exclusive: false,
            override_exclusive: false,
            no_init_access: false,
            library: None,
        }
    }
}

impl TryFrom<&BusConfig> for KvaserConfig {
    type Error = Error;

    fn try_from(config: &BusConfig) -> Result<Self> {
        vendor::check_timing(config)?;
        let mut options = Options::new(config);
        let fd_non_iso = options.bool("fd_non_iso")?.unwrap_or(false);
        let result = Self {
            fd: config.is_fd() || fd_non_iso,
            fd_non_iso,
            bitrate: config.nominal_bitrate().unwrap_or(vendor::DEFAULT_BITRATE),
            data_bitrate: config.data_bitrate(),
            timing: config.timing,
            receive_own_messages: config.receive_own_messages,
            listen_only: !options.bool("driver_mode")?.unwrap_or(true),
            accept_virtual: options.bool("accept_virtual")?.unwrap_or(true),
            exclusive: options.bool("exclusive")?.unwrap_or(false),
            override_exclusive: options.bool("override_exclusive")?.unwrap_or(false),
            no_init_access: options.bool("no_init_access")?.unwrap_or(false),
            library: vendor::library_option(&mut options),
            ..Self::new(&config.channel)
        };
        options.finish();
        Ok(result)
    }
}

/// The registry's entry point.
pub(crate) fn open(config: &BusConfig) -> Result<Box<dyn Bus>> {
    Ok(Box::new(KvaserBus::open(&config.try_into()?)?))
}

/// Which channel to open.
#[derive(Debug, PartialEq, Eq)]
enum Selector {
    Index(i32),
    Serial { serial: u64, number: u32 },
}

impl Selector {
    fn parse(text: &str) -> Result<Self> {
        let parsed = if let Some(adapter) = text.strip_prefix("serial:") {
            let (serial, number) = adapter.split_once('/').unwrap_or((adapter, "1"));
            match (serial.parse(), number.parse()) {
                (Ok(serial), Ok(number)) if number > 0 => Some(Self::Serial { serial, number }),
                _ => None,
            }
        } else if text.is_empty() {
            Some(Self::Index(0))
        } else {
            text.parse().ok().filter(|i| *i >= 0).map(Self::Index)
        };
        parsed.ok_or_else(|| {
            Error::new(
                ErrorKind::InvalidInput,
                format!("`{text}` is not a Kvaser channel; use a number or serial:12345/1"),
            )
        })
    }

    fn find(&self, driver: Driver) -> Result<i32> {
        let (serial, number) = match self {
            Self::Index(i) => return Ok(*i),
            Self::Serial { serial, number } => (*serial, *number),
        };
        let count = driver.channel_count().map_err(|s| {
            error(
                driver,
                ErrorKind::Initialization,
                "can't list the channels",
                s,
            )
        })?;
        (0..count)
            .find(|&i| {
                driver
                    .adapter(i)
                    .is_ok_and(|a| (a.serial, a.number) == (serial, number))
            })
            .ok_or_else(|| {
                Error::new(
                    ErrorKind::Initialization,
                    format!(
                        "no Kvaser adapter has the serial number {serial} and a channel {number}"
                    ),
                )
            })
    }
}

/// The bit timing in CANlib's form.
#[derive(Debug, PartialEq, Eq)]
struct Speed {
    nominal: Params,
    /// How often each bit is sampled. Only for classic CAN.
    samples: u32,
    data: Option<Params>,
    bitrate: u32,
    data_bitrate: Option<u32>,
}

fn params(bitrate: u32, tseg1: u32, tseg2: u32, sjw: u32) -> Params {
    Params {
        // No adapter gets anywhere near the limit.
        bitrate: i32::try_from(bitrate).unwrap_or(i32::MAX),
        tseg1,
        tseg2,
        sjw,
    }
}

/// CANlib's constant for a bitrate, if it has one.
fn known(table: &[(u32, i32)], bitrate: u32) -> Option<Params> {
    let (_, constant) = table.iter().find(|(rate, _)| *rate == bitrate)?;
    Some(Params {
        bitrate: *constant,
        tseg1: 0,
        tseg2: 0,
        sjw: 0,
    })
}

impl Speed {
    fn new(config: &KvaserConfig) -> Result<Self> {
        if config.fd || matches!(config.timing, Some(Timing::Fd(_))) {
            return Self::fd(config);
        }
        let exact = match &config.timing {
            Some(Timing::Classic(t)) => Some(t),
            _ => None,
        };
        if let (None, Some(nominal)) = (exact, known(BITRATES, config.bitrate)) {
            return Ok(Self {
                nominal,
                samples: 0,
                data: None,
                bitrate: config.bitrate,
                data_bitrate: None,
            });
        }
        let t = vendor::classic_timing(exact, config.bitrate, CLASSIC_CLOCK)?;
        Ok(Self {
            nominal: params(t.bitrate(), t.tseg1(), t.tseg2(), t.sjw()),
            samples: if t.samples() == Samples::Three { 3 } else { 1 },
            data: None,
            bitrate: t.bitrate(),
            data_bitrate: None,
        })
    }

    fn fd(config: &KvaserConfig) -> Result<Self> {
        let exact = match &config.timing {
            Some(Timing::Fd(t)) => Some(t),
            _ => None,
        };
        let data_bitrate = config.data_bitrate.unwrap_or(config.bitrate);
        if exact.is_none() && data_bitrate >= config.bitrate {
            let nominal = known(FD_BITRATES, config.bitrate);
            let data = known(FD_BITRATES, data_bitrate);
            if let (Some(nominal), Some(data)) = (nominal, data) {
                return Ok(Self {
                    nominal,
                    samples: 0,
                    data: Some(data),
                    bitrate: config.bitrate,
                    data_bitrate: Some(data_bitrate),
                });
            }
        }
        let t = vendor::fd_timing(exact, config.bitrate, data_bitrate, &[FD_CLOCK])?;
        let (n, d) = (t.nominal(), t.data());
        Ok(Self {
            nominal: params(t.nom_bitrate(), n.tseg1, n.tseg2, n.sjw),
            samples: 1,
            data: Some(params(t.data_bitrate(), d.tseg1, d.tseg2, d.sjw)),
            bitrate: t.nom_bitrate(),
            data_bitrate: Some(t.data_bitrate()),
        })
    }
}

fn error(driver: Driver, kind: ErrorKind, doing: &str, status: Status) -> Error {
    let message = match driver.error_text(status) {
        Some(text) if !text.is_empty() => format!("{doing}: {text}"),
        _ => doing.to_owned(),
    };
    Error::new(kind, message).with_code(status.0.into())
}

/// Relates CANlib's 32-bit microseconds, which start again every 71 minutes, to the time of
/// day.
#[derive(Debug)]
struct Timer {
    clock: Clock,
    /// What the counter said at `at`.
    start: u32,
    at: Instant,
}

impl Timer {
    fn new(driver: Driver, handle: &Handle) -> Result<Self> {
        let mut start = 0;
        let clock = Clock::compare(|| {
            start = handle
                .timer()
                .map_err(|s| error(driver, ErrorKind::Initialization, "can't read the clock", s))?;
            Ok(u64::from(start) * 1000)
        })?;
        Ok(Self {
            clock,
            start,
            at: Instant::now(),
        })
    }

    fn timestamp(&self, counter: u32) -> Timestamp {
        let elapsed = self.at.elapsed().as_micros();
        let now = u64::from(self.start) + u64::try_from(elapsed).unwrap_or(u64::MAX / 2);
        self.clock.timestamp(nearest(now, counter) * 1000)
    }
}

/// The value closest to `now` whose lower 32 bits are `counter`.
fn nearest(now: u64, counter: u32) -> u64 {
    #[allow(clippy::cast_possible_truncation, clippy::cast_possible_wrap)] // modulo 2^32
    let difference = counter.wrapping_sub(now as u32) as i32;
    now.saturating_add_signed(difference.into())
}

/// A channel of a Kvaser adapter.
///
/// It has two handles, since CANlib's handles may each be used by one thread at a time, and
/// so that one thread can send while another waits for a message.
#[derive(Debug)]
pub struct KvaserBus {
    info: BusInfo,
    driver: Driver,
    /// Locked for one wait at a time.
    reader: Mutex<Handle>,
    writer: Mutex<Handle>,
    /// Asks the receiving thread to leave the handle alone for a moment.
    changing: AtomicBool,
    listen_only: AtomicBool,
    timer: Timer,
    channel: Channel,
    receiver: Receiver,
    filters: SoftwareFilters,
}

impl KvaserBus {
    /// Opens a channel.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Unavailable`] without CANlib, [`ErrorKind::InvalidInput`] for a
    /// channel or bitrate that can't be, and [`ErrorKind::Initialization`] if the adapter
    /// isn't there, is in use, or can't do what was asked.
    pub fn open(config: &KvaserConfig) -> Result<Self> {
        // Both first, as they can be wrong on any computer.
        let speed = Speed::new(config)?;
        let selector = Selector::parse(&config.channel)?;
        if config.listen_only && config.no_init_access {
            return Err(vendor::cannot_listen("`no_init_access` was given"));
        }

        let driver = Driver::load(config.library.as_deref())?;
        let failed = |doing| move |status| error(driver, ErrorKind::Initialization, doing, status);
        let fd = speed.data.is_some();
        if fd && !driver.has_fd() {
            return Err(Error::new(
                ErrorKind::Initialization,
                "this version of CANlib has no CAN FD",
            ));
        }
        let index = selector.find(driver)?;

        let mut flags = 0;
        for (on, flag) in [
            (config.exclusive, sys::OPEN_EXCLUSIVE),
            (config.override_exclusive, sys::OPEN_OVERRIDE_EXCLUSIVE),
            (config.accept_virtual, sys::OPEN_ACCEPT_VIRTUAL),
            (config.no_init_access, sys::OPEN_NO_INIT_ACCESS),
            (fd && !config.fd_non_iso, sys::OPEN_CAN_FD),
            (fd && config.fd_non_iso, sys::OPEN_CAN_FD_NON_ISO),
        ] {
            flags |= if on { flag } else { 0 };
        }
        let opening = "can't open the channel";
        let reader = driver.open(index, flags).map_err(failed(opening))?;
        if !config.no_init_access {
            let setting = "can't set the bitrate";
            reader
                .set_params(speed.nominal, speed.samples)
                .map_err(failed(setting))?;
            if let Some(data) = speed.data {
                reader.set_params_fd(data).map_err(failed(setting))?;
            }
        }
        reader
            .count_micros()
            .map_err(failed("can't set the resolution of the timestamps"))?;
        let own = config.receive_own_messages;
        reader
            .set_flag(sys::IOCTL_SET_LOCAL_TXECHO, own)
            .map_err(failed("can't choose whether to receive own messages"))?;
        let marks_own = reader.set_flag(sys::IOCTL_SET_LOCAL_TXACK, own);
        if own {
            marks_own.map_err(failed("this driver can't tell which messages are own ones"))?;
        }

        if config.exclusive {
            // The other handle is this bus's own.
            flags &= !sys::OPEN_EXCLUSIVE;
            flags |= sys::OPEN_OVERRIDE_EXCLUSIVE;
        }
        let writer = driver.open(index, flags).map_err(failed(opening))?;
        if !config.no_init_access {
            writer
                .set_output(output(config.listen_only))
                .map_err(failed("can't choose listen-only mode"))?;
        }
        let starting = "can't go on the bus";
        reader.bus_on().map_err(failed(starting))?;
        writer.bus_on().map_err(failed(starting))?;
        // Only valid now that the handle is on the bus.
        let timer = Timer::new(driver, &reader)?;

        let mut capabilities = Capabilities::HARDWARE_TIMESTAMPS | Capabilities::ERROR_FRAMES;
        capabilities.set(Capabilities::FD, fd);
        capabilities.set(Capabilities::OWN_MESSAGES, marks_own.is_ok());
        let access = Capabilities::CONFIGURE | Capabilities::LISTEN_ONLY;
        capabilities.set(access, !config.no_init_access);
        let protocol = if fd { Protocol::Fd } else { Protocol::Classic };
        let mut info = BusInfo::new("kvaser", config.channel.as_str(), protocol)
            .with_capabilities(capabilities);
        if !config.no_init_access {
            info.bitrate = Some(speed.bitrate);
            info.data_bitrate = speed.data_bitrate;
        }
        info.device = driver
            .adapter(index)
            .ok()
            .map(|a| format!("{}, S/N {} (#{})", a.name, a.serial, a.number));
        info.firmware = driver.firmware(index).ok();
        info.driver = library_version(driver).map(|v| format!("CANlib {v}"));
        Ok(Self {
            info,
            driver,
            reader: Mutex::new(reader),
            writer: Mutex::new(writer),
            changing: AtomicBool::new(false),
            listen_only: AtomicBool::new(config.listen_only),
            timer,
            channel: Channel::Index(index.unsigned_abs()),
            receiver: Receiver::default(),
            filters: SoftwareFilters::new(),
        })
    }

    fn error(&self, doing: &str, status: Status) -> Error {
        let kind = match status.0 {
            // What the handles of an unplugged adapter become.
            sys::ERR_INVALID_HANDLE | sys::ERR_NOT_FOUND => ErrorKind::Closed,
            _ => ErrorKind::Operation,
        };
        error(self.driver, kind, doing, status)
    }

    fn read(&self, wait: Duration) -> Result<Reading> {
        if self.changing.load(Ordering::Acquire) {
            thread::sleep(wait.min(Duration::from_millis(1)));
            return Ok(Reading::Empty);
        }
        let received = lock(&self.reader).read(wait.min(READ_WAIT));
        let Some(received) = received.map_err(|s| self.error("can't receive", s))? else {
            return Ok(Reading::Empty);
        };
        let lost = received.flags & sys::MSGERR_OVERRUN != 0;
        let msg = self.message(&received)?;
        Ok(if lost {
            Reading::AfterLoss(msg)
        } else {
            Reading::Message(msg)
        })
    }

    fn message(&self, received: &Received) -> Result<Message> {
        let has = |flag| received.flags & flag != 0;
        let frame = if has(sys::MSG_ERROR_FRAME) {
            error_frame(received.flags).into()
        } else {
            RawFrame {
                id: received.id,
                extended: has(sys::MSG_EXT),
                remote: has(sys::MSG_RTR),
                fd: has(sys::FDMSG_FDF),
                brs: has(sys::FDMSG_BRS),
                esi: has(sys::FDMSG_ESI),
                len: received.len,
                data: &received.data,
            }
            .build()?
        };
        let direction = if has(sys::MSG_LOCAL_TXACK) {
            Direction::Tx
        } else {
            Direction::Rx
        };
        Ok(Message::new(frame, self.timer.timestamp(received.time))
            .with_channel(self.channel.clone())
            .with_direction(direction))
    }

    /// Takes the channel off the bus and on again, which restarts the controller.
    fn restart(&self, reader: &Handle, writer: &Handle, mode: u32) -> Result<()> {
        let failed = |status| self.error("can't restart the controller", status);
        reader.bus_off().map_err(failed)?;
        writer.bus_off().map_err(failed)?;
        writer.set_output(mode).map_err(failed)?;
        reader.bus_on().map_err(failed)?;
        writer.bus_on().map_err(failed)
    }
}

fn output(listen_only: bool) -> u32 {
    if listen_only {
        sys::DRIVER_SILENT
    } else {
        sys::DRIVER_NORMAL
    }
}

impl Drop for KvaserBus {
    fn drop(&mut self) {
        // Fails if there is nothing to wait for.
        let _ = lock(&self.writer).sync(CLOSE_WAIT);
    }
}

impl Bus for KvaserBus {
    fn info(&self) -> &BusInfo {
        &self.info
    }

    /// CANlib can't send the error state indicator of a CAN FD frame.
    fn send(&self, frame: &Frame, timeout: Option<Duration>) -> Result<()> {
        self.info.check_send(frame)?;
        if self.listen_only.load(Ordering::Relaxed) {
            return Err(vendor::listening_only());
        }
        let (id, mut flags) = match frame.id() {
            Some(id) if id.is_extended() => (id.as_raw(), sys::MSG_EXT),
            Some(id) => (id.as_raw(), sys::MSG_STD),
            None => (0, sys::MSG_STD),
        };
        let mut len = frame.len();
        match frame {
            Frame::Remote(f) => {
                flags |= sys::MSG_RTR;
                len = f.dlc().into();
            }
            Frame::Fd(f) => {
                flags |= sys::FDMSG_FDF;
                flags |= if f.brs() { sys::FDMSG_BRS } else { 0 };
            }
            _ => {}
        }
        vendor::send(timeout, || {
            match lock(&self.writer).write(id, frame.data(), len, flags) {
                Ok(()) => Ok(true),
                Err(Status(sys::ERR_TX_FULL)) => Ok(false),
                Err(status) => Err(self.error("can't send", status)),
            }
        })
    }

    fn recv(&self, timeout: Option<Duration>) -> Result<Option<Message>> {
        self.filters
            .recv(timeout, |t| self.receiver.recv(t, |wait| self.read(wait)))
    }

    fn recv_batch(
        &self,
        messages: &mut Vec<Message>,
        max: usize,
        timeout: Option<Duration>,
    ) -> Result<usize> {
        self.filters
            .recv_batch(messages, max, timeout, |m, max, t| {
                self.receiver.recv_batch(m, max, t, |wait| self.read(wait))
            })
    }

    fn stats(&self) -> Result<BusStats> {
        Ok(self.receiver.stats())
    }

    fn set_filters(&self, filters: &[Filter]) -> Result<()> {
        self.filters.set(filters, false);
        Ok(())
    }

    fn state(&self) -> Result<BusState> {
        let flags = lock(&self.writer)
            .status()
            .map_err(|s| self.error("can't read the state", s))?;
        Ok(if flags & sys::STAT_BUS_OFF != 0 {
            BusState::BusOff
        } else if self.listen_only.load(Ordering::Relaxed) {
            BusState::ListenOnly
        } else if flags & sys::STAT_ERROR_PASSIVE != 0 {
            BusState::Passive
        } else if flags & sys::STAT_ERROR_WARNING != 0 {
            BusState::Warning
        } else {
            BusState::Active
        })
    }

    /// This takes the channel off the bus for a moment.
    fn set_state(&self, state: BusState) -> Result<()> {
        let listen_only = match state {
            BusState::Active => false,
            BusState::ListenOnly => true,
            _ => {
                return Err(Error::new(
                    ErrorKind::Unsupported,
                    format!("a bus can't be put in state {state:?}"),
                ));
            }
        };
        if !self.info.capabilities.contains(Capabilities::CONFIGURE) {
            return Err(Error::new(
                ErrorKind::Unsupported,
                "the bus was opened with `no_init_access`",
            ));
        }
        let writer = lock(&self.writer);
        self.changing.store(true, Ordering::Release);
        let result = self.restart(&lock(&self.reader), &writer, output(listen_only));
        self.changing.store(false, Ordering::Release);
        result?;
        self.listen_only.store(listen_only, Ordering::Relaxed);
        Ok(())
    }

    fn flush_tx(&self) -> Result<()> {
        lock(&self.writer)
            .flush()
            .map_err(|s| self.error("can't empty the transmit queue", s))
    }
}

fn error_frame(flags: u32) -> ErrorFrame {
    let has = |flag| flags & flag != 0;
    let mut class = ErrorClass::BUS_ERROR;
    class.set(ErrorClass::RX_OVERFLOW, has(sys::MSGERR_OVERRUN));
    let violation = [
        (sys::MSGERR_STUFF, ProtocolViolation::Stuff),
        (sys::MSGERR_FORM, ProtocolViolation::Form),
        (sys::MSGERR_CRC, ProtocolViolation::Crc),
        (sys::MSGERR_BIT0, ProtocolViolation::Bit0),
        (sys::MSGERR_BIT1, ProtocolViolation::Bit1),
    ]
    .into_iter()
    .find(|(flag, _)| has(*flag));
    match violation {
        Some((_, violation)) => {
            ErrorFrame::new(class | ErrorClass::PROTOCOL).with_protocol_violation(violation)
        }
        None => ErrorFrame::new(class),
    }
}

/// The channels of the adapters that are connected, and the virtual ones.
pub(crate) fn detect(_: &DetectOptions) -> Result<Vec<Detected>> {
    let driver = Driver::load(None).map_err(|e| detect::socketcan_instead(e, "kvaser"))?;
    let count = driver.channel_count().map_err(|status| {
        let what = "can't list the channels";
        error(driver, ErrorKind::Initialization, what, status)
    })?;
    let detected = (0..count).map(|index| {
        let description = driver.adapter(index).map_or_else(
            |_| "Kvaser channel".into(),
            |a| format!("{}, S/N {} (#{})", a.name, a.serial, a.number),
        );
        Detected::new(BusConfig::new("kvaser", index.to_string()), description)
    });
    Ok(detected.collect())
}

/// The library, and its version.
pub(crate) fn check() -> Result<String> {
    let driver = Driver::load(None)?;
    let version = library_version(driver).unwrap_or_default();
    Ok(detect::library(driver.path(), &version))
}

fn library_version(driver: Driver) -> Option<String> {
    let [major, minor] = driver.version()?;
    Some(format!("{major}.{minor}"))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{BitTiming, BitTimingFd, Segments};

    #[test]
    fn channels() {
        let parse = |text| Selector::parse(text).ok();
        let serial = |serial, number| Some(Selector::Serial { serial, number });
        assert_eq!(parse(""), Some(Selector::Index(0)));
        assert_eq!(parse("3"), Some(Selector::Index(3)));
        assert_eq!(parse("serial:12345/2"), serial(12345, 2));
        assert_eq!(parse("serial:12345"), serial(12345, 1));
        for wrong in ["-1", "can0", "serial:", "serial:1/0", "serial:x/1", "1/2"] {
            assert_eq!(parse(wrong), None, "{wrong}");
        }
    }

    #[test]
    fn speeds() {
        let mut config = KvaserConfig::new("0");
        let speed = Speed::new(&config).unwrap();
        assert_eq!((speed.nominal.bitrate, speed.bitrate), (-2, 500_000));

        config.bitrate = 200_000;
        let speed = Speed::new(&config).unwrap();
        assert_eq!(speed.nominal.bitrate, 200_000);
        assert!(speed.nominal.tseg1 > speed.nominal.tseg2);

        let segments = Segments {
            brp: 2,
            tseg1: 11,
            tseg2: 4,
            sjw: 3,
        };
        let t = BitTiming::new(16_000_000, segments).unwrap();
        config.timing = Some(Timing::Classic(t.with_samples(Samples::Three)));
        let speed = Speed::new(&config).unwrap();
        assert_eq!(speed.nominal, params(500_000, 11, 4, 3));
        assert_eq!(speed.samples, 3);

        let mut config = KvaserConfig::new("0");
        config.fd = true;
        config.data_bitrate = Some(2_000_000);
        let speed = Speed::new(&config).unwrap();
        assert_eq!(speed.nominal.bitrate, -1000);
        assert_eq!(speed.data.unwrap().bitrate, -1002);
        // Without a constant for one, both are calculated.
        config.data_bitrate = Some(5_000_000);
        let speed = Speed::new(&config).unwrap();
        assert_eq!(speed.nominal.bitrate, 500_000);
        assert_eq!(speed.data.unwrap().bitrate, 5_000_000);
        config.data_bitrate = Some(100_000);
        assert!(Speed::new(&config).is_err());

        let t = BitTimingFd::from_sample_point(80_000_000, 250_000, 75.0, 1_000_000, 75.0);
        config.timing = Some(Timing::Fd(t.unwrap()));
        assert_eq!(Speed::new(&config).unwrap().data_bitrate, Some(1_000_000));
    }

    #[test]
    fn the_counter_starts_again() {
        const TURN: u64 = 1 << 32;
        assert_eq!(nearest(1000, 990), 990);
        assert_eq!(nearest(1000, 1010), 1010);
        assert_eq!(nearest(3 * TURN + 5, u32::MAX), 3 * TURN - 1);
        assert_eq!(nearest(3 * TURN - 5, 2), 3 * TURN + 2);
        assert_eq!(nearest(5, u32::MAX), 0);
    }

    #[test]
    fn options() {
        let config = BusConfig::new("kvaser", "1")
            .with_extra("driver_mode", false)
            .with_extra("fd_non_iso", true);
        let config = KvaserConfig::try_from(&config).unwrap();
        assert!(config.listen_only && config.fd && config.accept_virtual);
    }

    #[test]
    fn errors_are_decoded() {
        let e = error_frame(sys::MSG_ERROR_FRAME | sys::MSGERR_CRC);
        assert_eq!(e.protocol_violation, Some(ProtocolViolation::Crc));
        assert_eq!(
            error_frame(sys::MSG_ERROR_FRAME).class,
            ErrorClass::BUS_ERROR
        );
    }
}
