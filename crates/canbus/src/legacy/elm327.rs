//! CAN through ELM327 adapters and OBDLink adapters.
//!
//! The interface name is `elm327`. The channel is the serial port, or an address as
//! [`legacy`](super#channels) says. These options are read from [`BusConfig::extra`]:
//!
//! | Option | Default | |
//! | --- | --- | --- |
//! | `serial_baudrate`, `baudrate` | tried | the speed of the serial port, usually 115200, 38400 or 9600 |
//! | `listen_only` | false | don't send, and don't acknowledge what others send |
//! | `timeout` | 3 | how many seconds the adapter may take to answer when it is opened |
//!
//! These adapters are made for diagnosis, and can do much less than others:
//!
//! - **Busy buses** are too fast for them: the adapter says so, and an error frame with
//!   [`ErrorClass::RX_OVERFLOW`] is received.
//! - **Sending** makes the adapter stop listening for some milliseconds, in which it misses
//!   what others send. About 15 frames can be sent per second.
//! - **Frames** to send are classic data frames with 1 to 8 bytes. Whether the adapter could
//!   send one is only known later, and an error frame says if not.
//! - **The bitrate** is 500 kbit/s divided by a whole number up to 64. Old adapters only have
//!   500 and 250 kbit/s.
//! - **Times** are those of when the computer got a frame.

use std::time::{Duration, Instant};

pub use super::at::Adapter;
use super::at::{Elm, LISTEN, Output, hex, hex_bytes, is_failure};
use super::worker::{Driver, Sink, Worker};
use crate::detect::{DetectOptions, Detected};
use crate::{
    Bus, BusConfig, BusInfo, BusState, BusStats, Capabilities, DataFrame, Error, ErrorClass,
    ErrorFrame, ErrorKind, Filter, Frame, Id, IdExt as _, Message, Options, Protocol, RemoteFrame,
    Result, SoftwareFilters, Timestamp, id,
};

const NAME: &str = "elm327";
/// What the bitrates are divided from.
const BASE_BITRATE: u32 = 500_000;
const MAX_DIVISOR: u32 = 64;

// The options of AT PB.
const SEND_STANDARD: u8 = 0x80;
const ANY_LENGTH: u8 = 0x40;
const RECEIVE_BOTH: u8 = 0x20;

/// How to open an [`Elm327Bus`].
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Elm327Config {
    /// How to reach the adapter.
    pub adapter: Adapter,
    /// The bitrate, in bit/s.
    pub bitrate: u32,
    /// Whether to stay silent, without even acknowledging.
    pub listen_only: bool,
    /// Whether to receive the frames this bus sends.
    pub receive_own_messages: bool,
}

impl Elm327Config {
    /// A bus at 500 kbit/s.
    pub fn new(address: impl Into<String>) -> Self {
        Self {
            adapter: Adapter::new(address),
            bitrate: BASE_BITRATE,
            listen_only: false,
            receive_own_messages: false,
        }
    }

    /// Opens the bus.
    ///
    /// # Errors
    ///
    /// - [`ErrorKind::InvalidInput`] for a bitrate that these adapters don't have.
    /// - [`ErrorKind::Initialization`] if the port can't be opened, no adapter answers, or it
    ///   doesn't have the bitrate.
    pub fn open(&self) -> Result<Elm327Bus> {
        self.divisor()?;
        self.start(Elm::open(NAME, &self.adapter)?)
    }

    /// Opens the bus over a connection that isn't built in. The address is only for messages.
    ///
    /// # Errors
    ///
    /// Those of [`Elm327Config::open`].
    pub fn open_on(&self, transport: Box<dyn super::Transport>) -> Result<Elm327Bus> {
        self.divisor()?;
        self.start(Elm::set_up(NAME, &self.adapter, transport, &[])?)
    }

    fn divisor(&self) -> Result<u32> {
        let divisor = BASE_BITRATE.checked_div(self.bitrate).unwrap_or(0);
        // Some are given in whole bits, such as 83333.
        let exact = (1..=MAX_DIVISOR).contains(&divisor)
            && (BASE_BITRATE / divisor).abs_diff(self.bitrate) <= 1;
        exact.then_some(divisor).ok_or_else(|| {
            Error::new(
                ErrorKind::InvalidInput,
                format!(
                    "{NAME}: the bitrate has to be 500 kbit/s divided by 1 to {MAX_DIVISOR}, not {}",
                    self.bitrate
                ),
            )
        })
    }

    fn start(&self, mut elm: Elm) -> Result<Elm327Bus> {
        // The data as it is, and how long it should be, to notice lines that are cut off.
        elm.set("ATCAF0")?;
        elm.try_set("ATD1")?;
        // Any number of data bytes, and responses to what is sent.
        elm.try_set("ATV1")?;
        elm.try_set("ATR1")?;
        elm.try_set(if self.listen_only { "ATCSM1" } else { "ATCSM0" })?;
        if !elm.stn {
            for command in ["ATCF 000", "ATCM 000", "ATCF 00000000", "ATCM 00000000"] {
                elm.try_set(command)?;
            }
        }
        let info = BusInfo::new(NAME, &*self.adapter.address, Protocol::Classic)
            .with_bitrate(self.bitrate)
            .with_capabilities(Capabilities::OWN_MESSAGES | Capabilities::ERROR_FRAMES)
            .with_device(elm.device.clone());
        let mut driver = CanDriver {
            elm,
            divisor: self.divisor()?,
            listen_only: self.listen_only,
            protocol_b: true,
            extended: false,
            header: Vec::new(),
            stpx: None,
        };
        driver.select(false).map_err(|e| {
            Error::new(ErrorKind::Initialization, e.message().to_owned()).with_source(e)
        })?;
        Ok(Elm327Bus {
            worker: Worker::start(
                NAME,
                &self.adapter.address,
                self.receive_own_messages,
                driver,
            )?,
            info,
            listen_only: self.listen_only,
            filters: SoftwareFilters::new(),
        })
    }
}

impl TryFrom<&BusConfig> for Elm327Config {
    type Error = Error;

    fn try_from(config: &BusConfig) -> Result<Self> {
        super::check_plain(NAME, config)?;
        let mut options = Options::new(config);
        let mut this = Self::new(&config.channel);
        this.adapter = Adapter::from_options(config, &mut options)?;
        this.listen_only = options.bool("listen_only")?.unwrap_or(false);
        options.finish();
        this.bitrate = config.bitrate.unwrap_or(BASE_BITRATE);
        this.receive_own_messages = config.receive_own_messages;
        Ok(this)
    }
}

/// The adapters that say what they are. Others can't be told from any serial port.
pub(crate) fn detect(_: &DetectOptions) -> Result<Vec<Detected>> {
    #[allow(unused_mut)]
    let mut detected = detect_ports()?;
    #[cfg(all(
        feature = "ble",
        any(target_os = "linux", target_os = "macos", windows)
    ))]
    detected.extend(super::ble::detect(NAME));
    Ok(detected)
}

fn detect_ports() -> Result<Vec<Detected>> {
    crate::serial::detect_ports(NAME, |usb| {
        let product = usb.and_then(|usb| usb.product.as_deref());
        product.is_some_and(|p| {
            let p = p.to_ascii_uppercase();
            p.contains("OBD") || p.contains("ELM327")
        })
    })
}

/// The registry's entry point.
pub(crate) fn open(config: &BusConfig) -> Result<Box<dyn Bus>> {
    Ok(Box::new(Elm327Config::try_from(config)?.open()?))
}

/// The CAN bus of a vehicle, through an ELM327 or OBDLink adapter.
#[derive(Debug)]
pub struct Elm327Bus {
    worker: Worker<Frame, Frame>,
    info: BusInfo,
    listen_only: bool,
    filters: SoftwareFilters,
}

impl Bus for Elm327Bus {
    fn info(&self) -> &BusInfo {
        &self.info
    }

    /// The timeout is only for waiting until the adapter is free, and at least 0.1 s.
    fn send(&self, frame: &Frame, timeout: Option<Duration>) -> Result<()> {
        self.info.check_send(frame)?;
        if self.listen_only {
            return Err(Error::new(
                ErrorKind::Operation,
                "a bus in listen-only mode can't send",
            ));
        }
        if !matches!(frame, Frame::Data(f) if !f.data().is_empty()) {
            return Err(Error::new(
                ErrorKind::Unsupported,
                "ELM327 adapters only send data frames, with at least one byte",
            ));
        }
        self.worker.send(frame.clone(), timeout)
    }

    fn recv(&self, timeout: Option<Duration>) -> Result<Option<Message>> {
        self.filters.recv(timeout, |t| self.worker.recv(t))
    }

    fn recv_batch(
        &self,
        messages: &mut Vec<Message>,
        max: usize,
        timeout: Option<Duration>,
    ) -> Result<usize> {
        self.filters
            .recv_batch(messages, max, timeout, |m, max, t| {
                self.worker.recv_batch(m, max, t)
            })
    }

    fn stats(&self) -> Result<BusStats> {
        Ok(self.worker.stats())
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

struct CanDriver {
    elm: Elm,
    divisor: u32,
    listen_only: bool,
    /// Whether the adapter has the protocol that can be set up freely.
    protocol_b: bool,
    /// The kind of identifier it is set up to send.
    extended: bool,
    /// The commands that set the identifier it sends with.
    header: Vec<String>,
    /// Whether STPX works, once that is known.
    stpx: Option<bool>,
}

impl CanDriver {
    fn select(&mut self, extended: bool) -> Result<()> {
        if self.protocol_b {
            let flags = RECEIVE_BOTH | ANY_LENGTH | if extended { 0 } else { SEND_STANDARD };
            let command = format!("ATPB {flags:02X} {:02X}", self.divisor);
            self.protocol_b = self.elm.try_set(&command)?;
        }
        let protocol = match (self.protocol_b, self.divisor, extended) {
            (true, ..) => 'B',
            (_, 1, false) => '6',
            (_, 1, true) => '7',
            (_, 2, false) => '8',
            (_, 2, true) => '9',
            _ => {
                let what = "this adapter only has 500 and 250 kbit/s";
                return Err(self.elm.initialization(what));
            }
        };
        self.elm.set(&format!("ATSP {protocol}"))?;
        if self.elm.stn {
            // STM shows raw frames, unlike ATMA, but only those that a filter passes.
            self.elm.set("STFAC")?;
            self.elm.set("STFPA 000,000")?;
            let mode = u8::from(!self.listen_only);
            self.elm.set(&format!("STCMM {mode}"))?;
        }
        self.extended = extended;
        self.header.clear();
        Ok(())
    }

    fn set_header(&mut self, id: Id) -> Result<()> {
        let raw = id.as_raw();
        let commands = if id.is_extended() {
            vec![
                format!("ATCP {:02X}", raw >> 24),
                format!("ATSH {:06X}", raw & 0xFF_FFFF),
            ]
        } else {
            vec![format!("ATSH {raw:03X}")]
        };
        for command in &commands {
            if !self.header.contains(command) {
                self.elm.set(command)?;
            }
        }
        self.header = commands;
        Ok(())
    }

    /// Sends with the one command that OBDLink adapters have for it. Whether it knew that.
    fn stpx(&mut self, id: Id, data: &str, out: &Sink<Frame>) -> Result<bool> {
        let id = if id.is_extended() {
            format!("{:08X}", id.as_raw())
        } else {
            format!("{:03X}", id.as_raw())
        };
        self.elm.begin_sending(&format!("STPX H:{id},D:{data}"))?;
        if self.stpx.is_none() {
            let end = Instant::now() + Duration::from_millis(50);
            let mut known = true;
            while !self.elm.is_idle() && Instant::now() < end {
                if let Some(Output::Line(line)) = self.elm.next(LISTEN)? {
                    if line == "?" {
                        known = false;
                    } else {
                        take(&line, out);
                    }
                }
            }
            self.stpx = Some(known);
        }
        Ok(self.stpx == Some(true))
    }
}

impl Driver for CanDriver {
    type Request = Frame;
    type Event = Frame;

    fn transmit(&mut self, frame: &Frame, out: &Sink<Frame>) -> Result<()> {
        let Some(id) = frame.id() else {
            return Ok(()); // only data frames get here
        };
        self.elm.interrupt(|line| take(&line, out))?;
        if id.is_extended() != self.extended {
            self.select(id.is_extended())?;
        }
        let data = hex(frame.data());
        let tried = self.elm.stn && self.stpx != Some(false);
        if !(tried && self.stpx(id, &data, out)?) {
            self.elm.interrupt(|line| take(&line, out))?;
            self.set_header(id)?;
            self.elm.begin_sending(&data)?;
        }
        out.sent(|| frame.clone());
        Ok(())
    }

    fn listen(&mut self, out: &Sink<Frame>) -> Result<()> {
        if self.elm.is_idle() {
            self.elm.begin(if self.elm.stn { "STM" } else { "ATMA" })?;
        }
        if let Some(Output::Line(line)) = self.elm.next(LISTEN)? {
            take(&line, out);
        }
        Ok(())
    }

    fn close(&mut self) {
        self.elm.close();
    }
}

fn take(line: &str, out: &Sink<Frame>) {
    match parse(line) {
        Some(frame) => out.received(frame, Timestamp::now()),
        None => log::debug!("{NAME}: {line}"),
    }
}

/// What a line says, unless it is nothing of interest.
///
/// A frame is `7E8 8 06 41 00 BE 3F A8 13 00` or `18 DA F1 10 2 01 00`. The number of bytes is
/// missing if the adapter can't show it.
fn parse(line: &str) -> Option<Frame> {
    let error = |class| Some(ErrorFrame::new(class).into());
    if line.contains("BUFFER FULL") {
        return error(ErrorClass::RX_OVERFLOW);
    }
    if line.contains('<') || is_failure(line) {
        return error(ErrorClass::BUS_ERROR);
    }
    let tokens: Vec<&str> = line.split_whitespace().collect();
    let first = *tokens.first()?;
    let raw = |text: &str| {
        let digits = text.bytes().all(|b| b.is_ascii_hexdigit());
        digits.then(|| u32::from_str_radix(text, 16).ok())?
    };
    let (id, rest) = match first.len() {
        3 => (
            id::standard(u16::try_from(raw(first)?).ok()?).ok()?,
            &tokens[1..],
        ),
        8 => (id::extended(raw(first)?).ok()?, &tokens[1..]),
        2 => {
            let bytes = hex_bytes(tokens.get(..4)?.iter().copied())?;
            let raw = bytes.iter().fold(0, |id, b| id << 8 | u32::from(*b));
            (id::extended(raw).ok()?, &tokens[4..])
        }
        _ => return None,
    };
    let (len, rest) = match rest.first() {
        Some(len) if len.len() == 1 => (Some(raw(len)?), &rest[1..]),
        _ => (None, rest),
    };
    if rest == ["RTR"] {
        let dlc = u8::try_from(len.unwrap_or(0)).ok()?.min(8);
        return Some(RemoteFrame::new(id, dlc).ok()?.into());
    }
    let data = hex_bytes(rest.iter().copied())?;
    // A DLC above 8 also means 8 bytes.
    let complete = len.is_none_or(|len| len.min(8) as usize == data.len());
    if !complete {
        return None;
    }
    Some(DataFrame::new(id, &data).ok()?.into())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lines() {
        let std = |raw| id::standard(raw).unwrap();
        let ext = |raw| id::extended(raw).unwrap();
        let data = |id, data: &[u8]| Some(Frame::from(DataFrame::new(id, data).unwrap()));
        assert_eq!(parse("7E8 2 06 41"), data(std(0x7E8), &[6, 0x41]));
        assert_eq!(parse("7E8 0"), data(std(0x7E8), &[]));
        assert_eq!(parse("7E8 06 41"), data(std(0x7E8), &[6, 0x41]));
        let extended = data(ext(0x18DA_F110), &[3]);
        assert_eq!(parse("18 DA F1 10 1 03"), extended);
        assert_eq!(parse("18DAF110 1 03"), extended);
        assert_eq!(
            parse("123 4 RTR"),
            Some(RemoteFrame::new(std(0x123), 4).unwrap().into())
        );
        let error = |class| Some(ErrorFrame::new(class).into());
        assert_eq!(parse("BUFFER FULL"), error(ErrorClass::RX_OVERFLOW));
        assert_eq!(parse("CAN ERROR"), error(ErrorClass::BUS_ERROR));
        let bad = "7E8 8 06 41 00 BE 3F A8 13 00 <RX ERROR";
        assert_eq!(parse(bad), error(ErrorClass::BUS_ERROR));
        for nothing in [
            "",
            "NO DATA",
            "STOPPED",
            "OK",
            "SEARCHING...",
            "7E8 8 06 41", // cut off
            "FFF 0",
            "FF DA F1 10 1 03",
            "7E8 9 00 00 00 00 00 00 00 00 00",
            "+E8 1 00",
        ] {
            assert_eq!(parse(nothing), None, "{nothing}");
        }
    }

    #[test]
    fn bitrates() {
        let divisor = |bitrate| {
            let mut config = Elm327Config::new("x");
            config.bitrate = bitrate;
            config.divisor().ok()
        };
        assert_eq!(divisor(500_000), Some(1));
        assert_eq!(divisor(83_333), Some(6));
        assert_eq!(divisor(33_333), Some(15));
        for bad in [0, 1_000_000, 400_000, 5_000] {
            assert_eq!(divisor(bad), None, "{bad}");
        }
    }
}
