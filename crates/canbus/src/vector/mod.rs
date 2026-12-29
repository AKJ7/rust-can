//! Vector's adapters, through the XL Driver Library.
//!
//! The library is made for Windows only, and comes with Vector's drivers.
//!
//! Opened through [`open`](crate::open), the interface name is `vector`. Which adapter the
//! channel, a number from 0 (the default), is on depends on these options, read from
//! [`BusConfig::extra`]:
//!
//! | Option | Default | |
//! | --- | --- | --- |
//! | `app_name` | `CANalyzer` | the channel is assigned to this application in Vector Hardware Config, where they are numbered from 1; if empty, it counts all channels |
//! | `serial` | | the channel is one of the adapter with this serial number |
//! | `channel_index` | | the channel's number among all, instead of the channel |
//! | `listen_only` | false | |
//! | `rx_queue_size` | 16384 | how many events the driver keeps: a power of 2, up to 32768, or from 8192 to 524288 for CAN FD |
//! | `library` | | the path of the library; else `RUST_CAN_VECTOR_LIBRARY` |
//!
//! - **Bitrates:** without one, a classic bus uses what the channel is set to, and a CAN FD
//!   bus 500 kbit/s. The data bitrate defaults to the nominal one.
//! - **Access:** only one program may set up a channel. If that is another one, the bus
//!   opens without [`Capabilities::CONFIGURE`] if the channel runs as asked for, and fails
//!   otherwise.
//! - **State:** the driver reports it along with the messages. [`Bus::state`] is what it was
//!   when the last message was received, and asks for an update.
//! - **Bus-off:** setting [`BusState::Active`] restarts the controller.

#[cfg(feature = "vector_lin")]
pub(crate) mod lin;
mod sys;

use std::ffi::CString;
use std::path::PathBuf;
use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, AtomicU8, Ordering};
use std::time::Duration;

use crate::detect::{self, DetectOptions, Detected};
use crate::frame::len_to_dlc;
use crate::vendor::{self, Clock, RawFrame, Reading, Receiver, lock};
use crate::{
    Bus, BusConfig, BusInfo, BusState, BusStats, Capabilities, Channel, ControllerState, Direction,
    Error, ErrorClass, ErrorFrame, ErrorKind, Filter, Frame, IdExt as _, Message, Options,
    Protocol, ProtocolViolation, Result, Samples, SoftwareFilters, Timing,
};
use sys::{CanMessage, ChannelInfo, ChipParams, Driver, FdConf, Port, Received, Status};

const DEFAULT_APP: &str = "CANalyzer";
const DEFAULT_QUEUE_SIZE: u32 = 1 << 14;
/// The clocks that python-can uses the library with.
const CLASSIC_CLOCK: u32 = 16_000_000;
const FD_CLOCK: u32 = 80_000_000;

/// How to open a [`VectorBus`].
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct VectorConfig {
    /// The channel, from 0. What it counts depends on the next three.
    pub channel: u32,
    /// The application in Vector Hardware Config whose channel it is. If `None`, it is
    /// among all channels.
    pub app_name: Option<String>,
    /// The serial number of the adapter whose channel it is, instead of an application.
    pub serial: Option<u32>,
    /// The channel's number among all, instead of [`VectorConfig::channel`].
    pub channel_index: Option<u32>,
    /// Whether to open the channel for CAN FD.
    pub fd: bool,
    /// The nominal bitrate, if it matters.
    pub bitrate: Option<u32>,
    /// The data phase bitrate; the nominal one if `None`.
    pub data_bitrate: Option<u32>,
    /// An exact bit timing instead of the bitrates.
    pub timing: Option<Timing>,
    /// Whether to receive the frames this bus sends.
    pub receive_own_messages: bool,
    /// Whether to start in listen-only mode.
    pub listen_only: bool,
    /// How many events the driver keeps.
    pub rx_queue_size: u32,
    /// Where the library is, if not where the system looks.
    pub library: Option<PathBuf>,
}

impl VectorConfig {
    /// A classic bus on a channel of the application `CANalyzer`, as it is set up.
    pub fn new(channel: u32) -> Self {
        Self {
            channel,
            app_name: Some(DEFAULT_APP.into()),
            serial: None,
            channel_index: None,
            fd: false,
            bitrate: None,
            data_bitrate: None,
            timing: None,
            receive_own_messages: false,
            listen_only: false,
            rx_queue_size: DEFAULT_QUEUE_SIZE,
            library: None,
        }
    }

    fn is_fd(&self) -> bool {
        self.fd || matches!(self.timing, Some(Timing::Fd(_)))
    }
}

impl TryFrom<&BusConfig> for VectorConfig {
    type Error = Error;

    fn try_from(config: &BusConfig) -> Result<Self> {
        vendor::check_timing(config)?;
        let channel = match config.channel.trim() {
            "" => 0,
            text => text.parse().map_err(|_| {
                Error::new(
                    ErrorKind::InvalidInput,
                    format!("`{text}` is not a Vector channel; use one number, from 0"),
                )
            })?,
        };
        let mut options = Options::new(config);
        let app_name = options.string("app_name");
        let app_name = app_name.unwrap_or_else(|| DEFAULT_APP.into());
        let result = Self {
            app_name: Some(app_name).filter(|name| !name.is_empty()),
            serial: options.int("serial")?,
            channel_index: options.int("channel_index")?,
            fd: config.is_fd(),
            bitrate: config.nominal_bitrate(),
            data_bitrate: config.data_bitrate(),
            timing: config.timing,
            receive_own_messages: config.receive_own_messages,
            listen_only: options.bool("listen_only")?.unwrap_or(false),
            rx_queue_size: options.int("rx_queue_size")?.unwrap_or(DEFAULT_QUEUE_SIZE),
            library: vendor::library_option(&mut options),
            ..Self::new(channel)
        };
        options.finish();
        Ok(result)
    }
}

/// The registry's entry point.
pub(crate) fn open(config: &BusConfig) -> Result<Box<dyn Bus>> {
    Ok(Box::new(VectorBus::open(&config.try_into()?)?))
}

/// How to set up the controller.
#[derive(Debug)]
enum Speed {
    /// It may run at any bitrate.
    AsIs,
    Bitrate(u32),
    Params(ChipParams),
    Fd {
        config: FdConf,
        /// Whether the program chose the segments, and not only the bitrates.
        exact: bool,
    },
}

impl Speed {
    fn new(config: &VectorConfig) -> Result<Self> {
        if config.is_fd() {
            let exact = match &config.timing {
                Some(Timing::Fd(t)) => Some(t),
                _ => None,
            };
            let bitrate = config.bitrate.unwrap_or(vendor::DEFAULT_BITRATE);
            let data = config.data_bitrate.unwrap_or(bitrate);
            let t = vendor::fd_timing(exact, bitrate, data, &[FD_CLOCK])?;
            let (n, d) = (t.nominal(), t.data());
            let config = FdConf {
                bitrate: t.nom_bitrate(),
                sjw: n.sjw,
                tseg1: n.tseg1,
                tseg2: n.tseg2,
                data_bitrate: t.data_bitrate(),
                data_sjw: d.sjw,
                data_tseg1: d.tseg1,
                data_tseg2: d.tseg2,
                ..FdConf::default()
            };
            let exact = exact.is_some();
            return Ok(Self::Fd { config, exact });
        }
        Ok(match (&config.timing, config.bitrate) {
            (Some(Timing::Classic(t)), _) => {
                let t = vendor::classic_timing(Some(t), t.bitrate(), CLASSIC_CLOCK)?;
                #[allow(clippy::cast_possible_truncation)] // at most 16
                Self::Params(ChipParams {
                    bitrate: t.bitrate(),
                    sjw: t.sjw() as u8,
                    tseg1: t.tseg1() as u8,
                    tseg2: t.tseg2() as u8,
                    samples: if t.samples() == Samples::Three { 3 } else { 1 },
                })
            }
            (_, Some(bitrate)) => Self::Bitrate(bitrate),
            (_, None) => Self::AsIs,
        })
    }

    /// The nominal and data bitrates.
    fn bitrates(&self) -> Option<(u32, Option<u32>)> {
        match self {
            Self::AsIs => None,
            Self::Bitrate(bitrate) => Some((*bitrate, None)),
            Self::Params(p) => Some((p.bitrate, None)),
            Self::Fd { config: c, .. } => Some((c.bitrate, Some(c.data_bitrate))),
        }
    }

    fn apply(&self, port: &Port) -> std::result::Result<(), Status> {
        match self {
            Self::AsIs => Ok(()),
            Self::Bitrate(bitrate) => port.set_bitrate(*bitrate),
            Self::Params(params) => port.set_params(*params),
            Self::Fd { config, .. } => port.set_fd(*config),
        }
    }

    /// Whether the sample points are the same, within 2 %, if the program chose them.
    fn samples_like(&self, active: &ChannelInfo) -> bool {
        let wanted = match self {
            Self::AsIs | Self::Bitrate(_) | Self::Fd { exact: false, .. } => return true,
            Self::Params(p) => vec![[p.tseg1.into(), p.tseg2.into()]],
            Self::Fd { config: c, .. } => {
                vec![[c.tseg1, c.tseg2], [c.data_tseg1, c.data_tseg2]]
            }
        };
        // In thousandths of a bit.
        let point = |[before, after]: [u32; 2]| (1 + before) * 1000 / (1 + before + after);
        wanted
            .iter()
            .zip(active.segments)
            .all(|(wanted, active)| point(*wanted).abs_diff(point(active.map(u32::from))) <= 20)
    }

    /// Whether a channel that another program set up runs at this speed.
    fn matches(&self, active: &ChannelInfo) -> bool {
        // As python-can allows.
        let close = |a: u32, b: u32| a.abs_diff(b) < b.div_ceil(256);
        let Some((bitrate, data_bitrate)) = self.bitrates() else {
            return true;
        };
        self.samples_like(active)
            && close(active.bitrate, bitrate)
            && active.fd.is_none_or(|fd| fd == data_bitrate.is_some())
            && data_bitrate.is_none_or(|data| close(active.data_bitrate, data))
    }
}

/// The channel to open.
fn select(driver: &Driver, config: &VectorConfig, app: &CString) -> Result<ChannelInfo> {
    let missing = |what: String| {
        Error::new(ErrorKind::Initialization, what).with_code(sys::ERR_HW_NOT_PRESENT.into())
    };
    let channels = driver.channels().map_err(|status| {
        let what = "can't list the channels";
        driver.error(ErrorKind::Initialization, what, status)
    })?;
    let mut channels = channels.into_iter();
    let number = config.channel;
    if let Some(index) = config.channel_index {
        return channels
            .find(|c| c.index == index)
            .ok_or_else(|| missing(format!("there is no Vector channel with index {index}")));
    }
    if let Some(serial) = config.serial {
        return channels
            .find(|c| (c.serial, c.hw_channel) == (serial, number))
            .ok_or_else(|| {
                missing(format!(
                    "no Vector adapter has the serial number {serial} and a channel {number}"
                ))
            });
    }
    let index = match &config.app_name {
        None => number,
        Some(name) => driver.application_channel(app, number).map_err(|status| {
            let what = format!(
                "channel {} of the application `{name}` is not assigned to an adapter that is \
                 there; see Vector Hardware Config, or use the `serial` or `channel_index` option",
                u64::from(number) + 1
            );
            driver.error(ErrorKind::Initialization, &what, status)
        })?,
    };
    channels
        .find(|c| c.index == index)
        .ok_or_else(|| missing(format!("there is no Vector channel with index {index}")))
}

/// A channel of a Vector adapter.
#[derive(Debug)]
pub struct VectorBus {
    info: BusInfo,
    port: Port,
    /// Held to send, and to take the channel off the bus.
    sending: Mutex<()>,
    listen_only: AtomicBool,
    /// The last reported chip state.
    chip_state: AtomicU8,
    clock: Clock,
    channel: Channel,
    receiver: Receiver,
    filters: SoftwareFilters,
}

impl VectorBus {
    /// Opens a channel.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Unavailable`] without the library, [`ErrorKind::InvalidInput`] for a
    /// bitrate or queue size that can't be, and [`ErrorKind::Initialization`] if the
    /// adapter isn't there, another program set it up differently, or it can't do what was
    /// asked.
    pub fn open(config: &VectorConfig) -> Result<Self> {
        // First what can be wrong on any computer.
        let speed = Speed::new(config)?;
        let fd = config.is_fd();
        let sizes = if fd { 8192..=524_288 } else { 16..=32768 };
        let size = config.rx_queue_size;
        if !size.is_power_of_two() || !sizes.contains(&size) {
            return Err(Error::new(
                ErrorKind::InvalidInput,
                format!("`rx_queue_size` must be a power of 2 in {sizes:?} here, not {size}"),
            ));
        }
        let app = CString::new(config.app_name.as_deref().unwrap_or_default())
            .ok()
            // XL_MAX_APPNAME, with the 0 at the end
            .filter(|name| name.as_bytes_with_nul().len() <= 32)
            .ok_or_else(|| {
                let what = "`app_name` is longer than Vector allows";
                Error::new(ErrorKind::InvalidInput, what)
            })?;

        let driver = Driver::open(config.library.as_deref())?;
        if fd && !driver.has_fd() {
            return Err(Error::new(
                ErrorKind::Initialization,
                "this version of the XL Driver Library has no CAN FD",
            ));
        }
        let channel = select(&driver, config, &app)?;

        let want_access = config.listen_only || !matches!(speed, Speed::AsIs);
        let bus_type = sys::BUS_TYPE_CAN;
        let (mut port, access) =
            driver.open_port(&app, channel.mask, want_access, size, bus_type, fd)?;
        let event = port.set_notification();
        let failed = |doing| {
            let driver = &port.driver;
            move |status| driver.error(ErrorKind::Initialization, doing, status)
        };
        event.map_err(failed("can't get the receive event"))?;
        if access {
            speed
                .apply(&port)
                .map_err(failed("can't set the bitrate"))?;
            // In either case, as the last program may have left it on.
            port.set_listen_only(config.listen_only)
                .map_err(failed("can't choose listen-only mode"))?;
        } else if want_access {
            check_foreign_setup(&channel, &speed)?;
            if config.listen_only {
                return Err(vendor::cannot_listen("another program set the channel up"));
            }
            log::info!("vector: another program set the channel up, as asked for");
        }
        port.set_own_messages(config.receive_own_messages)
            .map_err(failed("can't choose whether to receive own messages"))?;
        port.activate().map_err(failed("can't go on the bus"))?;
        let clock = Clock::compare(|| port.time().map_err(failed("can't read the clock")))?;

        let (bitrate, data_bitrate) = match speed.bitrates() {
            Some((nominal, data)) => (Some(nominal), data),
            None => (Some(channel.bitrate).filter(|b| *b != 0), None),
        };
        let mut capabilities = Capabilities::HARDWARE_TIMESTAMPS
            | Capabilities::OWN_MESSAGES
            | Capabilities::ERROR_FRAMES;
        capabilities.set(Capabilities::FD, fd);
        capabilities.set(Capabilities::CONFIGURE | Capabilities::LISTEN_ONLY, access);
        let protocol = if fd { Protocol::Fd } else { Protocol::Classic };
        let mut info = BusInfo::new("vector", config.channel.to_string(), protocol)
            .with_capabilities(capabilities)
            .with_device(format!("{}, S/N {}", channel.name, channel.serial));
        info.bitrate = bitrate;
        info.data_bitrate = data_bitrate;
        Ok(Self {
            info,
            port,
            sending: Mutex::default(),
            listen_only: AtomicBool::new(config.listen_only),
            chip_state: AtomicU8::new(0),
            clock,
            channel: Channel::Index(config.channel),
            receiver: Receiver::default(),
            filters: SoftwareFilters::new(),
        })
    }

    fn error(&self, doing: &str, status: Status) -> Error {
        let kind = match status.0 {
            // An unplugged adapter.
            sys::ERR_HW_NOT_PRESENT | sys::ERR_INVALID_PORT => ErrorKind::Closed,
            _ => ErrorKind::Operation,
        };
        self.port.driver.error(kind, doing, status)
    }

    fn read(&self, wait: Duration) -> Result<Reading> {
        if !wait.is_zero() {
            self.port.wait(wait)?;
        }
        let received = if self.info.protocol == Protocol::Fd {
            self.port.receive_fd()
        } else {
            self.port.receive()
        };
        let Some(event) = received.map_err(|s| self.error("can't receive", s))? else {
            return Ok(Reading::Empty);
        };
        let mut direction = Direction::Rx;
        let frame = match event.what {
            Received::Message { message, own } => {
                if own {
                    direction = Direction::Tx;
                }
                frame(&message)?
            }
            Received::Error(code) => error_frame(code).into(),
            Received::ChipState {
                state,
                tx_errors,
                rx_errors,
            } => match self.chip_state_changed(state) {
                Some(frame) => frame.with_error_counts(tx_errors, rx_errors).into(),
                None if event.after_loss => return Ok(Reading::Lost(vendor::messages_lost())),
                None => return Ok(Reading::Skip),
            },
            Received::Other if event.after_loss => {
                return Ok(Reading::Lost(vendor::messages_lost()));
            }
            Received::Other => return Ok(Reading::Skip),
        };
        let msg = Message::new(frame, self.clock.timestamp(event.time))
            .with_channel(self.channel.clone())
            .with_direction(direction);
        Ok(if event.after_loss {
            Reading::AfterLoss(msg)
        } else {
            Reading::Message(msg)
        })
    }

    /// Notes the reported state. Most reports are answers to `state`, and only changes are
    /// for the program.
    fn chip_state_changed(&self, new: u8) -> Option<ErrorFrame> {
        let old = self.chip_state.swap(new, Ordering::Relaxed);
        let state = controller_state(new);
        if state == controller_state(old) {
            return None;
        }
        let mut class = ErrorClass::CONTROLLER;
        class.set(ErrorClass::BUS_OFF, state == ControllerState::BusOff);
        Some(ErrorFrame::new(class).with_controller_state(state))
    }

    fn restart(&self, listen_only: bool) -> std::result::Result<(), Status> {
        self.port.deactivate()?;
        let result = self.port.set_listen_only(listen_only);
        // Also if that failed, so that the bus stays usable.
        self.port.activate()?;
        result
    }
}

/// Whether the channel, which another program set up, runs as this one needs it to.
fn check_foreign_setup(active: &ChannelInfo, speed: &Speed) -> Result<()> {
    if speed.matches(active) {
        return Ok(());
    }
    let mut now = format!("{} bit/s", active.bitrate);
    if active.fd == Some(true) {
        now = format!(
            "{}/{} bit/s with CAN FD",
            active.bitrate, active.data_bitrate
        );
    }
    Err(Error::new(
        ErrorKind::Initialization,
        format!(
            "can't set the bitrate: another program set up {}, S/N {}, at {now}, or with \
             another sample point, and keeps the right to change it",
            active.name, active.serial
        ),
    ))
}

impl Bus for VectorBus {
    fn info(&self) -> &BusInfo {
        &self.info
    }

    /// The library can't send the error state indicator of a CAN FD frame.
    fn send(&self, frame: &Frame, timeout: Option<Duration>) -> Result<()> {
        self.info.check_send(frame)?;
        if self.listen_only.load(Ordering::Relaxed) {
            return Err(vendor::listening_only());
        }
        let (id, extended) = frame
            .id()
            .map_or((0, false), |i| (i.as_raw(), i.is_extended()));
        let mut message = CanMessage {
            id,
            extended,
            len: frame.len(),
            data: [0; 64],
            remote: false,
            fd: false,
            brs: false,
            esi: false,
        };
        message.data[..frame.len()].copy_from_slice(frame.data());
        let mut dlc = len_to_dlc(frame.len()).unwrap_or(0);
        match frame {
            Frame::Remote(f) => {
                message.remote = true;
                dlc = f.dlc();
                message.len = dlc.into();
            }
            Frame::Fd(f) => {
                message.fd = true;
                message.brs = f.brs();
            }
            _ => {}
        }
        vendor::send(timeout, || {
            let _sending = lock(&self.sending);
            let result = if self.info.protocol == Protocol::Fd {
                self.port.transmit_fd(&message, dlc)
            } else {
                self.port.transmit(&message)
            };
            match result {
                Ok(()) => Ok(true),
                Err(Status(sys::ERR_QUEUE_IS_FULL)) => Ok(false),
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
        self.port
            .request_chip_state()
            .map_err(|s| self.error("can't ask for the state", s))?;
        Ok(
            match controller_state(self.chip_state.load(Ordering::Relaxed)) {
                ControllerState::BusOff => BusState::BusOff,
                _ if self.listen_only.load(Ordering::Relaxed) => BusState::ListenOnly,
                state => state.into(),
            },
        )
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
                "only a bus that set the channel up, by giving a bitrate, can change its state",
            ));
        }
        let _sending = lock(&self.sending);
        self.restart(listen_only)
            .map_err(|s| self.error("can't change the state", s))?;
        self.listen_only.store(listen_only, Ordering::Relaxed);
        self.chip_state.store(0, Ordering::Relaxed);
        Ok(())
    }

    fn flush_tx(&self) -> Result<()> {
        self.port
            .flush()
            .map_err(|s| self.error("can't empty the transmit queue", s))
    }
}

fn frame(msg: &CanMessage) -> Result<Frame> {
    RawFrame {
        id: msg.id,
        extended: msg.extended,
        remote: msg.remote,
        fd: msg.fd,
        brs: msg.brs,
        esi: msg.esi,
        len: msg.len,
        data: &msg.data,
    }
    .build()
}

/// A state of several bits, of which the worst counts.
fn controller_state(chip_state: u8) -> ControllerState {
    if chip_state & sys::CHIPSTAT_BUSOFF != 0 {
        ControllerState::BusOff
    } else if chip_state & sys::CHIPSTAT_ERROR_PASSIVE != 0 {
        ControllerState::Passive
    } else if chip_state & sys::CHIPSTAT_ERROR_WARNING != 0 {
        ControllerState::Warning
    } else {
        ControllerState::Active
    }
}

/// The error with one of Vector's codes (`XL_CAN_ERRC_*`).
fn error_frame(code: Option<u8>) -> ErrorFrame {
    let mut class = ErrorClass::BUS_ERROR;
    let violation = match code {
        None => return ErrorFrame::new(class),
        Some(1) => ProtocolViolation::Bit,
        Some(2) => ProtocolViolation::Form,
        Some(3) => ProtocolViolation::Stuff,
        Some(5) => ProtocolViolation::Crc,
        Some(6 | 7) => ProtocolViolation::Ack,
        Some(8) => ProtocolViolation::Overload,
        Some(_) => ProtocolViolation::Unspecified,
    };
    class |= ErrorClass::PROTOCOL;
    class.set(ErrorClass::NO_ACK, violation == ProtocolViolation::Ack);
    ErrorFrame::new(class).with_protocol_violation(violation)
}

/// The channels of the adapters that are connected, and the virtual ones.
pub(crate) fn detect(_: &DetectOptions) -> Result<Vec<Detected>> {
    let driver = Driver::open(None)?;
    let channels = driver.channels().map_err(|status| {
        let what = "can't list the channels";
        driver.error(ErrorKind::Initialization, what, status)
    })?;
    let detected = channels.into_iter().map(|channel| {
        // The number on the adapter stays the same when others are connected.
        let config = BusConfig::new("vector", channel.hw_channel.to_string());
        let config = config.with_extra("serial", i64::from(channel.serial));
        Detected::new(config, format!("{}, S/N {}", channel.name, channel.serial))
    });
    Ok(detected.collect())
}

/// The library. Opening the driver also says whether it is installed properly.
pub(crate) fn check() -> Result<String> {
    Ok(detect::library(Driver::open(None)?.path(), ""))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{BitTiming, FdConfig, Segments};

    fn active(bitrate: u32, data_bitrate: u32, fd: Option<bool>) -> ChannelInfo {
        ChannelInfo {
            name: "VN1610 Channel 1".into(),
            index: 0,
            hw_channel: 0,
            mask: 1,
            serial: 7,
            bitrate,
            data_bitrate,
            segments: [[11, 4], [7, 2]],
            fd,
            buses: 1,
        }
    }

    #[test]
    fn comparing_with_another_programs_setup() {
        let classic = Speed::Bitrate(500_000);
        assert!(classic.matches(&active(500_000, 0, Some(false))));
        assert!(classic.matches(&active(500_100, 0, None)));
        assert!(!classic.matches(&active(500_000, 0, Some(true))));
        assert!(!classic.matches(&active(250_000, 0, Some(false))));
        assert!(Speed::AsIs.matches(&active(1, 2, Some(true))));

        let mut config = VectorConfig::new(0);
        config.fd = true;
        config.data_bitrate = Some(2_000_000);
        let fd = Speed::new(&config).unwrap();
        assert!(fd.matches(&active(500_000, 2_000_000, Some(true))));
        assert!(!fd.matches(&active(500_000, 1_000_000, Some(true))));
        let err = check_foreign_setup(&active(250_000, 0, Some(false)), &fd).unwrap_err();
        assert!(err.message().contains("S/N 7, at 250000 bit/s"), "{err}");
    }

    #[test]
    fn exact_timings() {
        let segments = Segments {
            brp: 1,
            tseg1: 11,
            tseg2: 4,
            sjw: 2,
        };
        let t = BitTiming::new(8_000_000, segments).unwrap();
        let mut config = VectorConfig::new(0);
        config.timing = Some(Timing::Classic(t));
        let Speed::Params(p) = Speed::new(&config).unwrap() else {
            panic!("no parameters");
        };
        assert_eq!((p.bitrate, p.tseg1, p.tseg2, p.sjw), (500_000, 11, 4, 2));
        let speed = Speed::Params(p);
        assert!(speed.matches(&active(500_000, 0, Some(false))));
        let other = ChannelInfo {
            segments: [[13, 2], [0, 0]],
            ..active(500_000, 0, Some(false))
        };
        assert!(!speed.matches(&other));
        assert!(Speed::Bitrate(500_000).matches(&other));
    }

    #[test]
    fn options() {
        let config = BusConfig::new("vector", "1").with_extra("app_name", "");
        let config = VectorConfig::try_from(&config).unwrap();
        assert_eq!((config.channel, config.app_name), (1, None));
        let config = VectorConfig::try_from(&BusConfig::new("vector", "")).unwrap();
        assert_eq!(config.app_name.as_deref(), Some(DEFAULT_APP));
        assert_eq!(config.bitrate, None);
        for wrong in ["0,1", "PCAN_USBBUS1", "-1"] {
            let config = BusConfig::new("vector", wrong);
            assert!(VectorConfig::try_from(&config).is_err(), "{wrong}");
        }

        let invalid = |fd: bool, size: u32| {
            let config = BusConfig {
                fd: fd.then(FdConfig::default),
                ..BusConfig::new("vector", "0").with_extra("rx_queue_size", size)
            };
            // The library is missing, but that comes later.
            open(&config).err().unwrap().kind() == ErrorKind::InvalidInput
        };
        assert!(invalid(false, 1000) && invalid(false, 65536) && invalid(true, 4096));
        assert!(!invalid(false, 4096));
    }

    #[test]
    fn errors_are_decoded() {
        let e = error_frame(Some(7));
        assert!(e.class.contains(ErrorClass::NO_ACK));
        assert_eq!(e.protocol_violation, Some(ProtocolViolation::Ack));
        assert_eq!(error_frame(None).protocol_violation, None);
        assert_eq!(controller_state(8), ControllerState::Active);
        assert_eq!(controller_state(6), ControllerState::Passive);
    }
}
