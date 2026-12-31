//! LIN, through the LIN channels that many CAN adapters have.
//!
//! [`open`] gives a [`LinBus`], which has headers, responses and checksums as they are.
//! [`canbus::open`](crate::open) opens the same interfaces as a [`Bus`](crate::Bus) that shows
//! LIN as CAN frames, for programs that only know those: see [`LinAsCan`]. Except for
//! `virtual`, which is a CAN bus there.
//!
//! | Interface | Adapters | Channel |
//! | --- | --- | --- |
//! | `socketcan` | serial LIN transceivers, through Linux's `sllin` driver: see [`Sllin`] | `sllin0` |
//! | `plin` | PEAK's, through the PLIN-API (Windows) | the hardware handle, from `1` |
//! | `kvaser_lin` | Kvaser's, through `LINlib` (Windows, Linux) | the CANlib channel number, from `0` |
//! | `vector_lin` | Vector's, through the XL Driver Library (Windows) | the number among all channels, from `0` |
//! | `tosun_lin` | TOSUN's, through `libTSCAN` (Windows, Linux) | `[SERIAL:]NUMBER`, from `0` |
//! | `virtual` | none: a bus inside this process, for tests and simulations | any name |
//!
//! The channel may end in `@master` (the default) or `@slave`. The bitrate is the baud rate,
//! 1000 to 20000, and 19200 if there is none. These options are read from
//! [`BusConfig::extra`]:
//!
//! | Option | Default | |
//! | --- | --- | --- |
//! | `checksum` | `enhanced` | `classic` for LIN 1.x; diagnostic frames always have the classic one |
//! | `listen_only` | false | never sends anything: a slave without responses |
//! | `library` | | the path of the vendor's library |
//!
//! ```no_run
//! use std::{sync::Arc, time::Duration};
//! use canbus::BusConfig;
//! use canbus::lin::{self, LinBus, LinFrame, LinId, Schedule};
//!
//! let bus: Arc<dyn LinBus> = lin::open(&BusConfig::new("plin", "1@master"))?.into();
//! let slot = Duration::from_millis(20);
//! let schedule = Schedule::new()
//!     .publish(LinFrame::new(LinId::new(0x10)?, &[1, 2])?, slot)
//!     .header(LinId::new(0x11)?, None, slot);
//! let _task = schedule.run(&bus)?;
//! while let Some(msg) = bus.recv(None)? {
//!     println!("{:?}", msg.frame);
//! }
//! # Ok::<(), canbus::Error>(())
//! ```

mod as_can;
#[cfg(feature = "kvaser_lin")]
pub(crate) mod kvaser;
#[cfg(feature = "plin")]
pub(crate) mod plin;
mod schedule;
mod sllin;
#[cfg(feature = "tosun_lin")]
pub(crate) mod tosun;
#[cfg(feature = "virtual")]
mod virtual_bus;

use std::path::PathBuf;
use std::time::Duration;

pub use canbus_core::lin::*;

pub use as_can::LinAsCan;
pub use schedule::{Between, Schedule, ScheduleTask};
pub use sllin::Sllin;

use crate::vendor::{self, Reading, Receiver};
use crate::{BusConfig, Direction, Error, ErrorKind, Options, Result, Timestamp};

const DEFAULT_BAUDRATE: u32 = 19_200;

type OpenFn = fn(&Settings) -> Result<Box<dyn LinBus>>;

/// The backends whose cargo features are on.
const BACKENDS: &[(&str, OpenFn)] = &[
    #[cfg(feature = "kvaser_lin")]
    ("kvaser_lin", kvaser::open),
    #[cfg(feature = "plin")]
    ("plin", plin::open),
    #[cfg(all(feature = "socketcan", target_os = "linux"))]
    ("socketcan", sllin::open),
    #[cfg(feature = "tosun_lin")]
    ("tosun_lin", tosun::open),
    #[cfg(feature = "vector_lin")]
    ("vector_lin", crate::vector::lin::open),
    #[cfg(feature = "virtual")]
    ("virtual", virtual_bus::open),
];

/// The names that [`open`] accepts, sorted.
pub fn interfaces() -> Vec<&'static str> {
    BACKENDS.iter().map(|(name, _)| *name).collect()
}

/// Opens a LIN channel.
///
/// # Errors
///
/// - [`ErrorKind::Unavailable`] if there is no such backend, or it can't be used here.
/// - [`ErrorKind::InvalidInput`] if an option can't be.
/// - [`ErrorKind::Initialization`] if the backend can't open the channel.
pub fn open(config: &BusConfig) -> Result<Box<dyn LinBus>> {
    let name = config.interface.as_str();
    let Some((_, open)) = BACKENDS.iter().find(|(n, _)| *n == name) else {
        let known = interfaces().join(", ");
        return Err(Error::new(
            ErrorKind::Unavailable,
            format!("`{name}` is no LIN interface of this build (available: {known})"),
        ));
    };
    open(&Settings::new(config)?)
}

/// The registry's entry point: the same as a CAN bus.
#[allow(dead_code)] // depends on the backends
pub(crate) fn open_as_can(config: &BusConfig) -> Result<Box<dyn crate::Bus>> {
    Ok(Box::new(LinAsCan::new(open(config)?)))
}

/// How to open a channel, for any backend.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct Settings {
    pub(crate) info: LinInfo,
    pub(crate) listen_only: bool,
    pub(crate) own_messages: bool,
    #[allow(dead_code)] // depends on the backends
    pub(crate) library: Option<PathBuf>,
}

impl Settings {
    fn new(config: &BusConfig) -> Result<Self> {
        let invalid = |what: String| Err(Error::new(ErrorKind::InvalidInput, what));
        if config.is_fd() || config.timing.is_some() {
            return invalid("LIN has no CAN FD and no bit timing; give a bitrate".into());
        }
        let (channel, mut mode) = match config.channel.rsplit_once('@') {
            None => (config.channel.as_str(), LinMode::Master),
            Some((channel, mode)) => match mode.trim().to_ascii_lowercase().as_str() {
                "master" => (channel, LinMode::Master),
                "slave" => (channel, LinMode::Slave),
                _ => {
                    return invalid(format!("`{mode}` after the @ must be master or slave"));
                }
            },
        };
        let baudrate = config.bitrate.unwrap_or(DEFAULT_BAUDRATE);
        if !(1000..=20_000).contains(&baudrate) {
            return invalid(format!("LIN runs at 1000 to 20000 bit/s, not {baudrate}"));
        }
        let mut options = Options::new(config);
        let checksum = match options.string("checksum") {
            None => Checksum::Enhanced,
            Some(name) => match name.to_ascii_lowercase().as_str() {
                "enhanced" => Checksum::Enhanced,
                "classic" => Checksum::Classic,
                _ => {
                    return invalid(format!(
                        "`checksum` must be enhanced or classic, not `{name}`"
                    ));
                }
            },
        };
        let listen_only = options.bool("listen_only")?.unwrap_or(false);
        if listen_only {
            // A master would send headers.
            mode = LinMode::Slave;
        }
        let library = vendor::library_option(&mut options);
        options.finish();
        Ok(Self {
            info: LinInfo::new(&config.interface, channel.trim(), mode, baudrate)
                .with_checksum(checksum),
            listen_only,
            own_messages: config.receive_own_messages,
            library,
        })
    }
}

/// What a backend does for a [`LinChannel`], which checks everything before.
pub(crate) trait Driver: Send + Sync {
    /// Whether frames on one bus can have different checksums.
    const CHECKSUM_PER_FRAME: bool;

    /// Master: sends a header with its response.
    fn publish(&self, frame: &LinFrame) -> Result<()>;
    /// Master: sends a header.
    fn send_header(&self, id: LinId, len: Option<u8>) -> Result<()>;
    /// Slave: sets a response.
    fn set_response(&self, frame: &LinFrame) -> Result<()>;
    /// Slave: sets responses that are given once.
    fn respond_once(&self, _: LinId, _: &[LinFrame]) -> Result<()> {
        Err(Error::new(
            ErrorKind::Unsupported,
            "this LIN interface can't give a response only once",
        ))
    }
    /// The next message, waiting no longer than it is told. Own ones are always reported,
    /// as `Tx`.
    fn read(&self, wait: Duration) -> Result<Reading<LinMessage>>;
}

/// An open channel: what every backend does the same way.
#[derive(Debug)]
pub(crate) struct LinChannel<D> {
    info: LinInfo,
    listen_only: bool,
    own_messages: bool,
    receiver: Receiver<LinMessage>,
    driver: D,
}

impl<D: Driver> LinChannel<D> {
    pub(crate) fn new(settings: &Settings, driver: D) -> Self {
        Self {
            info: settings.info.clone(),
            listen_only: settings.listen_only,
            own_messages: settings.own_messages,
            receiver: Receiver::default(),
            driver,
        }
    }

    #[allow(dead_code)] // depends on the backends
    pub(crate) fn with_device(mut self, device: impl Into<String>) -> Self {
        self.info.device = Some(device.into());
        self
    }

    fn check_mode(&self, needed: LinMode) -> Result<()> {
        if self.listen_only {
            return Err(vendor::listening_only());
        }
        if self.info.mode != needed {
            let what = match needed {
                LinMode::Master => "only the master sends headers, and this bus is a slave",
                LinMode::Slave => "only a slave sets responses, and this bus is the master",
            };
            return Err(Error::new(ErrorKind::Unsupported, what));
        }
        Ok(())
    }

    fn check_checksum(&self, frame: &LinFrame) -> Result<()> {
        if !D::CHECKSUM_PER_FRAME && frame.checksum_type() != self.info.checksum.for_id(frame.id())
        {
            return Err(Error::new(
                ErrorKind::InvalidInput,
                format!(
                    "{} sends every frame with the checksum that the bus was opened with",
                    self.info.interface
                ),
            ));
        }
        Ok(())
    }
}

impl<D: Driver> LinBus for LinChannel<D> {
    fn info(&self) -> &LinInfo {
        &self.info
    }

    fn publish(&self, frame: &LinFrame) -> Result<()> {
        self.check_mode(LinMode::Master)?;
        self.check_checksum(frame)?;
        self.driver.publish(frame)
    }

    fn send_header(&self, id: LinId, len: Option<u8>) -> Result<()> {
        self.check_mode(LinMode::Master)?;
        if len.is_some_and(|len| !(1..=8).contains(&len)) {
            return Err(Error::new(
                ErrorKind::InvalidInput,
                "a LIN response has 1 to 8 bytes",
            ));
        }
        self.driver.send_header(id, len)
    }

    fn set_response(&self, frame: &LinFrame) -> Result<()> {
        self.check_mode(LinMode::Slave)?;
        self.check_checksum(frame)?;
        self.driver.set_response(frame)
    }

    fn respond_once(&self, id: LinId, frames: &[LinFrame]) -> Result<()> {
        self.check_mode(LinMode::Slave)?;
        for frame in frames {
            self.check_checksum(frame)?;
            if frame.id() != id {
                let what = "a response has another identifier than its header";
                return Err(Error::new(ErrorKind::InvalidInput, what));
            }
        }
        self.driver.respond_once(id, frames)
    }

    fn recv(&self, timeout: Option<Duration>) -> Result<Option<LinMessage>> {
        self.receiver.recv(timeout, |wait| {
            let reading = self.driver.read(wait)?;
            Ok(match reading {
                Reading::Message(msg)
                    if !self.own_messages
                        && msg.direction == Direction::Tx
                        && matches!(msg.frame, LinEvent::Frame(_)) =>
                {
                    Reading::Skip
                }
                other => other,
            })
        })
    }
}

/// A received response, or none if there are no data.
pub(crate) fn response(id: LinId, data: &[u8], checksum: Checksum) -> LinEvent {
    LinFrame::new(id, &data[..data.len().min(LIN_MAX_LEN)])
        .map_or(LinEvent::NoResponse(id), |frame| {
            frame.with_checksum(checksum).into()
        })
}

/// The data with zeros after them, and their length.
#[allow(dead_code)] // depends on the backends
pub(crate) fn padded(frame: &LinFrame) -> ([u8; 8], u8) {
    let mut data = [0; 8];
    data[..frame.data().len()].copy_from_slice(frame.data());
    #[allow(clippy::cast_possible_truncation)] // at most 8
    (data, frame.data().len() as u8)
}

/// A message of this channel.
pub(crate) fn message(info: &LinInfo, event: LinEvent, time: Timestamp, own: bool) -> LinMessage {
    let msg = LinMessage::new(event, time).with_channel(info.channel.as_str());
    if own {
        msg.with_direction(Direction::Tx)
    } else {
        msg
    }
}

/// The channel, for drivers that number them.
#[allow(dead_code)] // depends on the backends
pub(crate) fn channel_number<T: std::str::FromStr>(info: &LinInfo, default: T) -> Result<T> {
    match info.channel.as_str() {
        "" => Ok(default),
        text => text.parse().map_err(|_| {
            Error::new(
                ErrorKind::InvalidInput,
                format!(
                    "`{text}` is not a channel of {}; use a number",
                    info.interface
                ),
            )
        }),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn settings(channel: &str) -> Result<Settings> {
        Settings::new(&BusConfig::new("plin", channel))
    }

    #[test]
    fn channels_have_a_mode() {
        let s = settings("1").unwrap();
        assert_eq!(
            (s.info.channel.as_str(), s.info.mode),
            ("1", LinMode::Master)
        );
        assert_eq!(s.info.baudrate, 19_200);
        let s = settings("A1:2@Slave").unwrap();
        assert_eq!(
            (s.info.channel.as_str(), s.info.mode),
            ("A1:2", LinMode::Slave)
        );
        assert!(settings("1@monitor").is_err());
    }

    #[test]
    fn options() {
        let config = BusConfig::new("plin", "1@master");
        let listening = config.clone().with_extra("listen_only", true);
        let s = Settings::new(&listening).unwrap();
        assert_eq!(s.info.mode, LinMode::Slave);
        let classic = config.clone().with_extra("checksum", "classic");
        let s = Settings::new(&classic).unwrap();
        assert_eq!(s.info.checksum, Checksum::Classic);
        assert!(Settings::new(&config.clone().with_extra("checksum", "crc")).is_err());
        let fast = BusConfig {
            bitrate: Some(500_000),
            ..config
        };
        assert!(Settings::new(&fast).is_err());
    }

    #[test]
    fn says_which_interfaces_there_are() {
        let err = open(&BusConfig::new("nonsense", "")).err().unwrap();
        assert_eq!(err.kind(), ErrorKind::Unavailable);
        assert!(interfaces().is_sorted());
    }
}
