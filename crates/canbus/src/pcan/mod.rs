//! PEAK-System's adapters, through the PCAN-Basic library.
//!
//! The library comes with PEAK's driver on Windows, and separately for Linux. On macOS,
//! `MacCAN`'s PCBUSB library takes its place. On Linux it needs PEAK's own driver: with the
//! kernel's, the adapter is a network interface for `canbus::socketcan`.
//!
//! Opened through [`open`](crate::open), the interface name is `pcan`. The channel is
//! PEAK's name for it, such as `PCAN_USBBUS1` (the default), or its number. These options
//! are read from [`BusConfig::extra`]:
//!
//! | Option | Default | |
//! | --- | --- | --- |
//! | `device_id` | | open the channel whose adapter has this device ID, not the one named |
//! | `state` | `active` | `passive` for listen-only |
//! | `auto_reset` | false | let the driver restart the controller after bus-off |
//! | `library` | | the path of the library; else `RUST_CAN_PCAN_LIBRARY` |
//!
//! - **Bitrates** default to 500 kbit/s, and the data bitrate to the nominal one.
//! - **Bus-off:** setting [`BusState::Active`] restarts the controller.
//! - **Error frames** also tell about changes of the controller's state.
//! - **Timestamps** come from PEAK's counter, which doesn't say when it started. It is
//!   taken to be the system's start, or else the first message is taken to be new when it
//!   is received.

mod sys;

use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, OnceLock, PoisonError, RwLock};
use std::thread;
use std::time::Duration;

use crate::detect::{self, DetectOptions, Detected};
use crate::ffi::EventWaiter;
use crate::frame::{dlc_to_len, len_to_dlc};
use crate::vendor::{self, Clock, RawFrame, Reading, Receiver};
use crate::{
    Bus, BusConfig, BusInfo, BusState, BusStats, Capabilities, ControllerState, Direction, Error,
    ErrorClass, ErrorFrame, ErrorKind, Filter, Frame, IdExt as _, Message, Options, Protocol,
    ProtocolViolation, Result, SoftwareFilters, Timing,
};
use sys::{Driver, EventError, Msg};

const DEFAULT_CHANNEL: &str = "PCAN_USBBUS1";
/// The clock PEAK's register values are for.
const CLASSIC_CLOCK: u32 = 8_000_000;
/// The clocks of PEAK's CAN FD adapters, best first.
const FD_CLOCKS: &[u32] = &[
    80_000_000, 60_000_000, 40_000_000, 30_000_000, 24_000_000, 20_000_000,
];
/// How often to look for messages where there is no event.
const POLL: Duration = Duration::from_millis(1);
/// How far the system's start may be off and still explain a timestamp.
const BOOT_TOLERANCE: u64 = 1_000_000_000;

/// PEAK's register values (BTR0 and BTR1) for common bitrates. The odd ones are rounded in
/// their names, so both forms are here.
const BITRATES: &[(u32, u16)] = &[
    (1_000_000, 0x0014),
    (800_000, 0x0016),
    (500_000, 0x001C),
    (250_000, 0x011C),
    (125_000, 0x031C),
    (100_000, 0x432F),
    (95_000, 0xC34E),
    (95_238, 0xC34E),
    (83_000, 0x852B),
    (83_333, 0x852B),
    (50_000, 0x472F),
    (47_000, 0x1414),
    (47_619, 0x1414),
    (33_000, 0x8B2F),
    (33_333, 0x8B2F),
    (20_000, 0x532F),
    (10_000, 0x672F),
    (5_000, 0x7F7F),
];

/// The kinds of channel: the name, how many there are, and the handles of numbers 1 to 8
/// and of those from 9, without the number.
const CHANNELS: &[(&str, u16, u16, u16)] = &[
    ("PCAN_USBBUS", 16, 0x50, 0x500),
    ("PCAN_PCIBUS", 16, 0x40, 0x400),
    ("PCAN_LANBUS", 16, 0x800, 0x800),
    ("PCAN_PCCBUS", 2, 0x60, 0),
    ("PCAN_ISABUS", 8, 0x20, 0),
    ("PCAN_DNGBUS", 1, 0x30, 0),
];

/// Every channel PCAN-Basic knows, by name and handle.
fn channels() -> impl Iterator<Item = (String, u16)> {
    CHANNELS.iter().flat_map(|&(name, count, low, high)| {
        (1..=count).map(move |n| (format!("{name}{n}"), if n > 8 { high } else { low } + n))
    })
}

fn parse_channel(text: &str) -> Result<u16> {
    if let Some((_, handle)) = channels().find(|(name, _)| name.eq_ignore_ascii_case(text)) {
        return Ok(handle);
    }
    let number = match text.strip_prefix("0x") {
        Some(hex) => u16::from_str_radix(hex, 16),
        None => text.parse(),
    };
    // 0 means every channel to some functions.
    number.ok().filter(|n| *n != 0).ok_or_else(|| {
        Error::new(
            ErrorKind::InvalidInput,
            format!("`{text}` is not a PCAN channel, which are named like {DEFAULT_CHANNEL}"),
        )
    })
}

/// How to open a [`PcanBus`].
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
#[allow(clippy::struct_excessive_bools)] // independent options
pub struct PcanConfig {
    /// PEAK's name for the channel, such as `PCAN_USBBUS1`, or its number.
    pub channel: String,
    /// The adapter's device ID, to find the channel by instead.
    pub device_id: Option<u32>,
    /// Whether to open the channel for CAN FD.
    pub fd: bool,
    /// The nominal bitrate.
    pub bitrate: u32,
    /// The data phase bitrate; the nominal one if `None`.
    pub data_bitrate: Option<u32>,
    /// An exact bit timing instead of the bitrates.
    pub timing: Option<Timing>,
    /// Whether to receive the frames this bus sends.
    pub receive_own_messages: bool,
    /// Whether to start in listen-only mode.
    pub listen_only: bool,
    /// Whether the driver restarts the controller after bus-off.
    pub auto_reset: bool,
    /// Where the PCAN-Basic library is, if not where the system looks.
    pub library: Option<PathBuf>,
}

impl PcanConfig {
    /// A classic bus at 500 kbit/s.
    pub fn new(channel: impl Into<String>) -> Self {
        Self {
            channel: channel.into(),
            device_id: None,
            fd: false,
            bitrate: vendor::DEFAULT_BITRATE,
            data_bitrate: None,
            timing: None,
            receive_own_messages: false,
            listen_only: false,
            auto_reset: false,
            library: None,
        }
    }
}

impl TryFrom<&BusConfig> for PcanConfig {
    type Error = Error;

    fn try_from(config: &BusConfig) -> Result<Self> {
        vendor::check_timing(config)?;
        let mut options = Options::new(config);
        let state = options.string("state").unwrap_or_default();
        let listen_only = match state.to_ascii_lowercase().as_str() {
            "" | "active" => false,
            "passive" => true,
            _ => {
                return Err(Error::new(
                    ErrorKind::InvalidInput,
                    format!("`state` must be active or passive, not `{state}`"),
                ));
            }
        };
        let channel = match config.channel.as_str() {
            "" => DEFAULT_CHANNEL,
            channel => channel,
        };
        let result = Self {
            device_id: options.int("device_id")?,
            fd: config.is_fd(),
            bitrate: config.nominal_bitrate().unwrap_or(vendor::DEFAULT_BITRATE),
            data_bitrate: config.data_bitrate(),
            timing: config.timing,
            receive_own_messages: config.receive_own_messages,
            listen_only,
            auto_reset: options.bool("auto_reset")?.unwrap_or(false),
            library: vendor::library_option(&mut options),
            ..Self::new(channel)
        };
        options.finish();
        Ok(result)
    }
}

/// The registry's entry point.
pub(crate) fn open(config: &BusConfig) -> Result<Box<dyn Bus>> {
    Ok(Box::new(PcanBus::open(&config.try_into()?)?))
}

/// The bit timing in PCAN-Basic's form.
#[derive(Debug)]
enum Speed {
    /// The values of BTR0 and BTR1.
    Classic(u16),
    Fd(String),
}

impl Speed {
    /// With the nominal and data bitrates it stands for.
    fn new(config: &PcanConfig) -> Result<(Self, u32, Option<u32>)> {
        if config.fd || matches!(config.timing, Some(Timing::Fd(_))) {
            let exact = match &config.timing {
                Some(Timing::Fd(t)) => Some(t),
                _ => None,
            };
            let data = config.data_bitrate.unwrap_or(config.bitrate);
            let t = vendor::fd_timing(exact, config.bitrate, data, FD_CLOCKS)?;
            let (n, d) = (t.nominal(), t.data());
            let text = format!(
                "f_clock={},nom_brp={},nom_tseg1={},nom_tseg2={},nom_sjw={},\
                 data_brp={},data_tseg1={},data_tseg2={},data_sjw={}",
                t.f_clock(),
                n.brp,
                n.tseg1,
                n.tseg2,
                n.sjw,
                d.brp,
                d.tseg1,
                d.tseg2,
                d.sjw
            );
            return Ok((Self::Fd(text), t.nom_bitrate(), Some(t.data_bitrate())));
        }
        let exact = match &config.timing {
            Some(Timing::Classic(t)) => Some(t),
            _ => None,
        };
        let known = BITRATES.iter().find(|(rate, _)| *rate == config.bitrate);
        if let (None, Some(&(rate, registers))) = (exact, known) {
            return Ok((Self::Classic(registers), rate, None));
        }
        let t = vendor::classic_timing(exact, config.bitrate, CLASSIC_CLOCK)?;
        let registers = u16::from_be_bytes([t.btr0(), t.btr1()]);
        Ok((Self::Classic(registers), t.bitrate(), None))
    }
}

/// What of the configuration is needed again to restart the controller.
#[derive(Debug)]
struct Setup {
    driver: Driver,
    handle: u16,
    speed: Speed,
    own_messages: bool,
    auto_reset: bool,
}

/// An initialized channel.
#[derive(Debug)]
struct Connection {
    event: Option<Arc<EventWaiter>>,
    error_frames: bool,
    can_echo: bool,
}

impl Setup {
    fn error(&self, kind: ErrorKind, doing: &str, status: u32) -> Error {
        error(self.driver, kind, doing, status)
    }

    fn set(&self, parameter: u8, on: bool) -> std::result::Result<(), u32> {
        match self.driver.set(self.handle, parameter, on.into()) {
            sys::OK => Ok(()),
            status => Err(status),
        }
    }

    fn start(&self, listen_only: bool) -> Result<Connection> {
        // Before initializing, so that the controller never acknowledges a frame if it
        // shouldn't. Whether that worked is checked below.
        let _ = self.set(sys::LISTEN_ONLY, listen_only);
        let status = match &self.speed {
            Speed::Classic(registers) => self.driver.initialize(self.handle, *registers),
            Speed::Fd(text) => self.driver.initialize_fd(self.handle, text),
        };
        if status == sys::CAUTION {
            log::warn!("pcan: another program had set the channel up; its bitrate is used");
        } else if status != sys::OK {
            let mut e = self.error(ErrorKind::Initialization, "can't open the channel", status);
            let missing = status == sys::ILLEGAL_HARDWARE || status == sys::NO_DRIVER;
            if cfg!(target_os = "linux") && missing {
                let hint = "with the kernel's own driver, use the socketcan interface";
                let message = format!("{}; {hint}", e.message());
                e = Error::new(ErrorKind::Initialization, message).with_code(status.into());
            }
            return Err(e);
        }
        self.configure(listen_only).inspect_err(|_| self.stop())
    }

    fn configure(&self, listen_only: bool) -> Result<Connection> {
        let failed = |doing| move |status| self.error(ErrorKind::Initialization, doing, status);
        if listen_only {
            self.set(sys::LISTEN_ONLY, true)
                .map_err(failed("can't turn on listen-only mode"))?;
        }
        // Not everywhere possible, and no reason not to open the bus.
        let error_frames = self.set(sys::ALLOW_ERROR_FRAMES, true);
        if let Err(status) = error_frames {
            let e = failed("can't turn on error frames")(status);
            log::warn!("pcan: {e}");
        }
        let echo = self.set(sys::ALLOW_ECHO_FRAMES, self.own_messages);
        if self.own_messages {
            echo.map_err(failed("this driver can't report own messages"))?;
        }
        if self.auto_reset {
            self.set(sys::BUSOFF_AUTORESET, true)
                .map_err(failed("can't turn on `auto_reset`"))?;
        }
        let event = self
            .driver
            .receive_event(self.handle)
            .map_err(|e| match e {
                EventError::Driver(status) => failed("can't get the receive event")(status),
                EventError::System(e) => e,
            })?;
        Ok(Connection {
            event: event.map(Arc::new),
            error_frames: error_frames.is_ok(),
            can_echo: echo.is_ok(),
        })
    }

    fn stop(&self) {
        self.driver.forget_event(self.handle);
        let status = self.driver.uninitialize(self.handle);
        if status != sys::OK {
            let e = self.error(ErrorKind::Operation, "can't close the channel", status);
            log::debug!("pcan: {e}");
        }
    }
}

fn error(driver: Driver, kind: ErrorKind, doing: &str, status: u32) -> Error {
    // Several bits may be set, and there may only be texts for each.
    let text = driver.error_text(status).unwrap_or_else(|| {
        let bits = (0..u32::BITS).map(|n| 1 << n).filter(|b| status & b != 0);
        let texts: Vec<_> = bits.filter_map(|b| driver.error_text(b)).collect();
        texts.join("; ")
    });
    let message = if text.is_empty() {
        doing.to_owned()
    } else {
        format!("{doing}: {text}")
    };
    Error::new(kind, message).with_code(status.into())
}

/// A channel of a PEAK adapter.
#[derive(Debug)]
pub struct PcanBus {
    info: BusInfo,
    setup: Setup,
    /// Locked for writing only to restart the controller, and never while waiting.
    connection: RwLock<Connection>,
    listen_only: AtomicBool,
    /// When the system started, in nanoseconds since 1970, if it says.
    boot: Option<u64>,
    opened: u64,
    clock: OnceLock<Clock>,
    receiver: Receiver,
    filters: SoftwareFilters,
}

impl PcanBus {
    /// Opens a channel.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Unavailable`] without the library, [`ErrorKind::InvalidInput`] for a
    /// channel or bitrate PCAN doesn't have, and [`ErrorKind::Initialization`] if the
    /// adapter isn't there, is in use, or can't do what was asked.
    pub fn open(config: &PcanConfig) -> Result<Self> {
        // Both first, as they can be wrong on any computer.
        let (speed, bitrate, data_bitrate) = Speed::new(config)?;
        let named = config
            .device_id
            .is_none()
            .then(|| parse_channel(&config.channel))
            .transpose()?;

        let driver = Driver::load(config.library.as_deref())?;
        let fd = matches!(speed, Speed::Fd(_));
        if fd && !driver.has_fd() {
            return Err(Error::new(
                ErrorKind::Initialization,
                "this version of PCAN-Basic has no CAN FD",
            ));
        }
        let (channel, handle) = match (named, config.device_id) {
            (Some(handle), _) => (config.channel.clone(), handle),
            (None, id) => find_device(driver, id.unwrap_or_default())?,
        };

        let setup = Setup {
            driver,
            handle,
            speed,
            own_messages: config.receive_own_messages,
            auto_reset: config.auto_reset,
        };
        let connection = setup.start(config.listen_only)?;

        let mut capabilities =
            Capabilities::HARDWARE_TIMESTAMPS | Capabilities::LISTEN_ONLY | Capabilities::CONFIGURE;
        capabilities.set(Capabilities::FD, fd);
        capabilities.set(Capabilities::OWN_MESSAGES, connection.can_echo);
        capabilities.set(Capabilities::ERROR_FRAMES, connection.error_frames);
        let protocol = if fd { Protocol::Fd } else { Protocol::Classic };
        let mut info = BusInfo::new("pcan", channel, protocol)
            .with_bitrate(bitrate)
            .with_capabilities(capabilities);
        info.data_bitrate = data_bitrate;
        info.device = describe(driver, handle);
        info.firmware = driver.get_text(handle, sys::FIRMWARE_VERSION);
        info.driver = library_version(driver).map(|v| format!("PCAN-Basic {v}"));

        let opened = vendor::wall_clock();
        Ok(Self {
            info,
            setup,
            connection: RwLock::new(connection),
            listen_only: AtomicBool::new(config.listen_only),
            boot: uptime().map(|up| opened.saturating_sub(up)),
            opened,
            clock: OnceLock::new(),
            receiver: Receiver::default(),
            filters: SoftwareFilters::new(),
        })
    }

    fn read(&self, wait: Duration) -> Result<Reading> {
        if !wait.is_zero() {
            let event = {
                let connection = self.connection.read();
                connection
                    .unwrap_or_else(PoisonError::into_inner)
                    .event
                    .clone()
            };
            match event {
                Some(event) => drop(event.wait(Some(wait))?),
                None => thread::sleep(wait.min(POLL)),
            }
        }
        let _connection = self
            .connection
            .read()
            .unwrap_or_else(PoisonError::into_inner);
        let (driver, handle) = (self.setup.driver, self.setup.handle);
        if self.info.protocol == Protocol::Fd {
            let (status, msg, micros) = driver.read_fd(handle);
            let len = dlc_to_len(msg.len).unwrap_or(msg.data.len());
            self.reading(status, &msg, len, micros)
        } else {
            let (status, msg, micros) = driver.read(handle);
            self.reading(status, &msg, msg.len.into(), micros)
        }
    }

    fn reading<const N: usize>(
        &self,
        status: u32,
        msg: &Msg<N>,
        len: usize,
        micros: u64,
    ) -> Result<Reading> {
        let has = |bits| status & bits != 0;
        if status == sys::OK {
            return Ok(Reading::Message(self.message(msg, len, micros)?));
        }
        if has(sys::ILLEGAL_HANDLE) || has(sys::INITIALIZE | sys::NO_DRIVER) {
            let what = "the channel is gone";
            return Err(self.setup.error(ErrorKind::Closed, what, status));
        }
        if has(sys::OVERRUN) {
            let error = vendor::messages_lost().with_code(status.into());
            return Ok(Reading::Lost(error));
        }
        if has(sys::BUS_OFF) {
            let what = "can't receive";
            return Err(self.setup.error(ErrorKind::Operation, what, status));
        }
        if has(sys::RX_EMPTY) {
            return Ok(Reading::Empty);
        }
        if status == sys::ILLEGAL_DATA {
            // Announces the error frame that comes next.
            return Ok(Reading::Skip);
        }
        if has(sys::BUS_LIGHT | sys::BUS_HEAVY | sys::BUS_PASSIVE) {
            return Ok(Reading::Unsure);
        }
        Err(self
            .setup
            .error(ErrorKind::Operation, "can't receive", status))
    }

    fn message<const N: usize>(&self, msg: &Msg<N>, len: usize, micros: u64) -> Result<Message> {
        let has = |bits| msg.kind & bits != 0;
        let frame = if has(sys::MESSAGE_ERROR) {
            error_frame(msg.id, &msg.data[..len.min(N)]).into()
        } else if has(sys::MESSAGE_STATUS) {
            let status = [msg.data[0], msg.data[1], msg.data[2], msg.data[3]];
            status_frame(u32::from_be_bytes(status)).into()
        } else {
            RawFrame {
                id: msg.id,
                extended: has(sys::MESSAGE_EXTENDED),
                remote: has(sys::MESSAGE_RTR),
                fd: has(sys::MESSAGE_FD),
                brs: has(sys::MESSAGE_BRS),
                esi: has(sys::MESSAGE_ESI),
                len,
                data: &msg.data,
            }
            .build()?
        };
        let direction = if has(sys::MESSAGE_ECHO) {
            Direction::Tx
        } else {
            Direction::Rx
        };
        let counter = micros.saturating_mul(1000);
        let clock = self
            .clock
            .get_or_init(|| align(self.boot, self.opened, vendor::wall_clock(), counter));
        Ok(Message::new(frame, clock.timestamp(counter))
            .with_channel(self.info.channel.as_str())
            .with_direction(direction))
    }

    fn write(&self, frame: &Frame) -> u32 {
        let mut kind = 0;
        let id = frame.id().map_or(0, |id| {
            if id.is_extended() {
                kind |= sys::MESSAGE_EXTENDED;
            }
            id.as_raw()
        });
        // The same in both forms for classic frames.
        let mut len = len_to_dlc(frame.len()).unwrap_or(0);
        match frame {
            Frame::Remote(f) => {
                kind |= sys::MESSAGE_RTR;
                len = f.dlc();
            }
            Frame::Fd(f) => {
                kind |= sys::MESSAGE_FD;
                kind |= if f.brs() { sys::MESSAGE_BRS } else { 0 };
                kind |= if f.esi() { sys::MESSAGE_ESI } else { 0 };
            }
            _ => {}
        }
        let _connection = self
            .connection
            .read()
            .unwrap_or_else(PoisonError::into_inner);
        let (driver, handle) = (self.setup.driver, self.setup.handle);
        if self.info.protocol == Protocol::Fd {
            driver.write_fd(handle, msg(id, kind, len, frame.data()))
        } else {
            driver.write(handle, msg(id, kind, len, frame.data()))
        }
    }
}

fn msg<const N: usize>(id: u32, kind: u8, len: u8, data: &[u8]) -> Msg<N> {
    let mut bytes = [0; N];
    // `check_send` made sure that it fits.
    bytes[..data.len()].copy_from_slice(data);
    Msg {
        id,
        kind,
        len,
        data: bytes,
    }
}

impl Drop for PcanBus {
    fn drop(&mut self) {
        self.setup.stop();
    }
}

impl Bus for PcanBus {
    fn info(&self) -> &BusInfo {
        &self.info
    }

    fn send(&self, frame: &Frame, timeout: Option<Duration>) -> Result<()> {
        self.info.check_send(frame)?;
        if self.listen_only.load(Ordering::Relaxed) {
            return Err(vendor::listening_only());
        }
        vendor::send(timeout, || match self.write(frame) {
            sys::OK => Ok(true),
            status if status & sys::TX_FULL != 0 => Ok(false),
            status => Err(self.setup.error(ErrorKind::Operation, "can't send", status)),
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
        let _connection = self
            .connection
            .read()
            .unwrap_or_else(PoisonError::into_inner);
        let status = self.setup.driver.status(self.setup.handle);
        let bus = sys::BUS_LIGHT | sys::BUS_HEAVY | sys::BUS_PASSIVE | sys::BUS_OFF;
        // Full or overrun queues are no problem of the bus.
        if status & !(bus | sys::TX_FULL | sys::OVERRUN | sys::RX_EMPTY) != 0 {
            let what = "can't read the state";
            return Err(self.setup.error(ErrorKind::Operation, what, status));
        }
        Ok(match controller_state(status) {
            ControllerState::BusOff => BusState::BusOff,
            _ if self.listen_only.load(Ordering::Relaxed) => BusState::ListenOnly,
            state => state.into(),
        })
    }

    /// [`BusState::Active`] also restarts a controller that is bus-off. Messages that were
    /// not received yet are lost then.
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
        let mut connection = self
            .connection
            .write()
            .unwrap_or_else(PoisonError::into_inner);
        if self.setup.driver.status(self.setup.handle) & sys::BUS_OFF != 0 {
            // CAN_Reset only empties the queues.
            self.setup.stop();
            *connection = self.setup.start(listen_only)?;
        } else {
            self.setup.set(sys::LISTEN_ONLY, listen_only).map_err(|s| {
                let what = "can't change listen-only mode";
                self.setup.error(ErrorKind::Operation, what, s)
            })?;
        }
        self.listen_only.store(listen_only, Ordering::Relaxed);
        Ok(())
    }
}

fn find_device(driver: Driver, id: u32) -> Result<(String, u16)> {
    channels()
        .find(|(_, handle)| driver.get(*handle, sys::DEVICE_ID) == Ok(id))
        .ok_or_else(|| {
            Error::new(
                ErrorKind::Initialization,
                format!("no PCAN adapter has the device ID {id}"),
            )
        })
}

/// The adapter's name and device ID.
fn describe(driver: Driver, handle: u16) -> Option<String> {
    let name = driver.get_text(handle, sys::HARDWARE_NAME)?;
    Some(match driver.get(handle, sys::DEVICE_ID) {
        Ok(id) => format!("{name}, device ID {id}"),
        Err(_) => name,
    })
}

fn controller_state(status: u32) -> ControllerState {
    if status & sys::BUS_OFF != 0 {
        ControllerState::BusOff
    } else if status & sys::BUS_PASSIVE != 0 {
        ControllerState::Passive
    } else if status & (sys::BUS_HEAVY | sys::BUS_LIGHT) != 0 {
        ControllerState::Warning
    } else {
        ControllerState::Active
    }
}

/// What a status message says.
fn status_frame(status: u32) -> ErrorFrame {
    let state = controller_state(status);
    let mut class = ErrorClass::CONTROLLER;
    class.set(ErrorClass::BUS_OFF, state == ControllerState::BusOff);
    class.set(ErrorClass::RX_OVERFLOW, status & sys::OVERRUN != 0);
    ErrorFrame::new(class).with_controller_state(state)
}

/// What an error message says: the identifier has the kind of error, and the data the
/// direction, the position in the frame, and the receive and transmit error counters.
fn error_frame(kind: u32, data: &[u8]) -> ErrorFrame {
    /// The position of the acknowledge slot, in the SJA1000's numbering.
    const ACK_SLOT: u8 = 0x19;

    let position = data.get(1).map(|ecc| ecc & 0x1F);
    let violation = match kind {
        1 => ProtocolViolation::Bit,
        2 => ProtocolViolation::Form,
        4 => ProtocolViolation::Stuff,
        _ if position == Some(ACK_SLOT) => ProtocolViolation::Ack,
        _ => ProtocolViolation::Unspecified,
    };
    let mut class = ErrorClass::PROTOCOL | ErrorClass::BUS_ERROR;
    class.set(ErrorClass::NO_ACK, violation == ProtocolViolation::Ack);
    let frame = ErrorFrame::new(class).with_protocol_violation(violation);
    match data {
        [_, _, rx, tx, ..] => frame.with_error_counts(*tx, *rx),
        _ => frame,
    }
}

/// Relates PEAK's counter to the time of day, at the first message, by when the system
/// started if that puts it between opening the bus and now.
fn align(boot: Option<u64>, opened: u64, now: u64, counter: u64) -> Clock {
    let earliest = opened.saturating_sub(BOOT_TOLERANCE);
    let latest = now.saturating_add(BOOT_TOLERANCE);
    match boot {
        Some(boot) if (earliest..=latest).contains(&boot.saturating_add(counter)) => {
            Clock::new(boot, 0)
        }
        _ => Clock::new(now, counter),
    }
}

/// How long the system has been running, in nanoseconds, if it can tell.
#[cfg(target_os = "linux")]
fn uptime() -> Option<u64> {
    let text = std::fs::read_to_string("/proc/uptime").ok()?;
    let seconds: f64 = text.split_whitespace().next()?.parse().ok()?;
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)] // years at most
    Some((seconds * 1e9) as u64)
}

#[cfg(windows)]
#[allow(unsafe_code, clippy::unnecessary_wraps)] // as on the other systems
fn uptime() -> Option<u64> {
    use windows_sys::Win32::System::SystemInformation::GetTickCount64;
    // SAFETY: takes nothing and can't fail.
    Some(unsafe { GetTickCount64() }.saturating_mul(1_000_000))
}

#[cfg(not(any(target_os = "linux", windows)))]
fn uptime() -> Option<u64> {
    None
}

/// The adapters that are connected.
pub(crate) fn detect(_: &DetectOptions) -> Result<Vec<Detected>> {
    const AVAILABLE: u32 = 1;

    let driver = Driver::load(None).map_err(|e| detect::socketcan_instead(e, "peak"))?;
    let detected = channels().filter_map(|(name, handle)| {
        // Without the driver, or for a kind of adapter it doesn't know, this is an error.
        let condition = driver.get(handle, sys::CHANNEL_CONDITION).ok()?;
        if condition == 0 {
            return None;
        }
        let description = describe(driver, handle).unwrap_or_else(|| "PCAN adapter".into());
        let detected = Detected::new(BusConfig::new("pcan", name), description);
        Some(if condition & AVAILABLE == 0 {
            detected.with_hint("another program uses it")
        } else {
            detected
        })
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
    let version = driver.get_text(0, sys::API_VERSION)?;
    // With spaces after the commas.
    Some(version.replace(", ", "."))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{BitTiming, BitTimingFd};

    #[test]
    fn channel_names() {
        for (name, handle) in [
            ("PCAN_USBBUS1", 0x51),
            ("pcan_usbbus8", 0x58),
            ("PCAN_USBBUS9", 0x509),
            ("PCAN_USBBUS16", 0x510),
            ("PCAN_PCIBUS2", 0x42),
            ("PCAN_PCIBUS10", 0x40A),
            ("PCAN_LANBUS1", 0x801),
            ("PCAN_LANBUS16", 0x810),
            ("PCAN_PCCBUS2", 0x62),
            ("PCAN_ISABUS8", 0x28),
            ("PCAN_DNGBUS1", 0x31),
            ("0x51", 0x51),
            ("81", 0x51),
        ] {
            assert_eq!(parse_channel(name).unwrap(), handle, "{name}");
        }
        for name in ["PCAN_USBBUS17", "PCAN_USBBUS0", "PCAN_NONEBUS", "0", "can0"] {
            assert!(parse_channel(name).is_err(), "{name}");
        }
    }

    #[test]
    fn known_registers_have_their_bitrates() {
        for &(bitrate, registers) in BITRATES {
            let [btr0, btr1] = registers.to_be_bytes();
            let t = BitTiming::from_registers(CLASSIC_CLOCK, btr0, btr1).unwrap();
            // 33000 is really 33333.
            assert!(t.bitrate().abs_diff(bitrate) * 50 < bitrate, "{bitrate}");
        }
    }

    #[test]
    fn speeds() {
        let mut config = PcanConfig::new(DEFAULT_CHANNEL);
        let classic = |config: &PcanConfig| match Speed::new(config).unwrap() {
            (Speed::Classic(registers), bitrate, None) => (registers, bitrate),
            other => panic!("{other:?}"),
        };
        assert_eq!(classic(&config), (0x001C, 500_000));
        config.bitrate = 200_000;
        assert_eq!(classic(&config).1, 200_000);
        config.bitrate = 501_234;
        assert!(Speed::new(&config).is_err());
        // The registers are for 8 MHz, whatever the clock of the timing.
        let t = BitTiming::from_registers(8_000_000, 0x01, 0x1C).unwrap();
        let t = t.recreate_with_f_clock(16_000_000).unwrap();
        config.timing = Some(Timing::Classic(t));
        assert_eq!(classic(&config).1, 250_000);

        let t = BitTimingFd::from_sample_point(80_000_000, 500_000, 80.0, 2_000_000, 80.0);
        config.timing = Some(Timing::Fd(t.unwrap()));
        let (speed, nominal, data) = Speed::new(&config).unwrap();
        assert_eq!((nominal, data), (500_000, Some(2_000_000)));
        let Speed::Fd(text) = speed else { panic!() };
        assert!(text.starts_with("f_clock=80000000,nom_brp="), "{text}");
        assert!(!text.contains(' '), "{text}");
    }

    #[test]
    fn errors_are_decoded() {
        let e = error_frame(4, &[1, 0x08, 3, 97]);
        assert_eq!(e.protocol_violation, Some(ProtocolViolation::Stuff));
        assert_eq!((e.tx_error_count, e.rx_error_count), (Some(97), Some(3)));
        let e = error_frame(8, &[0, 0x19, 0, 8]);
        assert!(e.class.contains(ErrorClass::NO_ACK));
        assert_eq!(error_frame(2, &[]).tx_error_count, None);

        let e = status_frame(0x10);
        assert!(e.class.contains(ErrorClass::BUS_OFF));
        assert_eq!(e.controller_state, Some(ControllerState::BusOff));
        let e = status_frame(0);
        assert_eq!(e.controller_state, Some(ControllerState::Active));
    }

    #[test]
    fn the_counter_is_related_to_the_clock() {
        const S: u64 = 1_000_000_000;
        // The system started at 1000 s, and the bus was opened at 5000 s.
        let clock = align(Some(1000 * S), 5000 * S, 5010 * S, 4005 * S);
        assert_eq!(clock.timestamp(4005 * S).as_nanos(), 5005 * S);
        // A counter that started with something else.
        let clock = align(Some(1000 * S), 5000 * S, 5010 * S, 20 * S);
        assert_eq!(clock.timestamp(21 * S).as_nanos(), 5011 * S);
        let clock = align(None, 5000 * S, 5010 * S, 20 * S);
        assert_eq!(clock.timestamp(20 * S).as_nanos(), 5010 * S);
    }

    #[test]
    fn options() {
        let config = BusConfig::new("pcan", "")
            .with_extra("state", "PASSIVE")
            .with_extra("device_id", 5)
            .with_extra("library", "/x/lib.so");
        let config = PcanConfig::try_from(&config).unwrap();
        assert_eq!(config.channel, DEFAULT_CHANNEL);
        assert_eq!((config.listen_only, config.device_id), (true, Some(5)));
        assert_eq!(config.library, Some(PathBuf::from("/x/lib.so")));
        let wrong = BusConfig::new("pcan", "").with_extra("state", "off");
        assert!(PcanConfig::try_from(&wrong).is_err());
    }
}
