//! Adapters that speak the protocol of Linux's `gs_usb` driver: candleLight, `CANable` with
//! its firmware, `CANtact`, `CANnectivity` and others.
//!
//! The interface name is `gs_usb`. The channel says which adapter: its place in the list from
//! 0, or its serial number. For adapters with several channels, `@` and the channel's number
//! can follow: `0@1`. `cantact` is the same for the first adapter only, and there the channel
//! is the number of the adapter's channel, as in python-can. These options are read from
//! [`BusConfig::extra`]:
//!
//! | Option | Default | |
//! | --- | --- | --- |
//! | `index` | | the adapter's place in the list, instead of the channel |
//! | `bus`, `address` | | the adapter's USB bus and address, instead of the channel |
//! | `listen_only` | false | only listen, and don't acknowledge frames; `monitor` for `cantact` |
//! | `loopback` | false | receive what is sent, without a bus |
//! | `detach_kernel_driver` | false | take the adapter from Linux's driver, until it is closed |
//!
//! - **Bitrates** default to 500 kbit/s, and the data bitrate to the nominal one. An exact bit
//!   timing must be for the adapter's clock, or one that can be converted.
//! - **CAN FD** works if the adapter has it.
//! - **Sending** waits while ten frames are on their way. They are only done when another node
//!   acknowledges them, so without one, sending times out.
//! - **Bus-off:** setting [`BusState::Active`] restarts the controller, if the adapter
//!   doesn't by itself.

use std::io;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Condvar, Mutex};
use std::time::{Duration, Instant};

use super::device::{self, Device, Found, Request, Selector};
use super::{
    Driver, Line, Lines, Port, READ_TIMEOUT, Shared, UsbBus, already_open, make_id, setup_error,
    u32_at, write_frame,
};
use crate::clock::DeviceClock;
use crate::detect::{DetectOptions, Detected};
use crate::frame::{dlc_to_len, len_to_dlc};
use crate::wire::{lock, wait_until};
use crate::{
    Bus, BusConfig, BusInfo, BusState, Capabilities, ControllerState, DataFrame, Error, ErrorFrame,
    ErrorKind, FdFrame, Frame, IdExt as _, Options, Protocol, RemoteFrame, Result, Segments,
    Timestamp, Timing,
};

/// The ones that Linux's driver knows.
const IDS: [(u16, u16); 6] = [
    (0x1D50, 0x606F),
    (0x1209, 0x2323),
    (0x1CD2, 0x606F),
    (0x16D0, 0x10B8),
    (0x16D0, 0x0F30),
    (0x1209, 0xCA01),
];

const HOST_FORMAT: u8 = 0;
const BIT_TIMING: u8 = 1;
const MODE: u8 = 2;
const LIMITS: u8 = 4;
const DEVICE_CONFIG: u8 = 5;
const DATA_BIT_TIMING: u8 = 10;
const LIMITS_EXTENDED: u8 = 11;
/// What the first firmware of the `CANtact` Pro has instead of [`DATA_BIT_TIMING`].
const CANTACT_PRO_DATA_BIT_TIMING: u8 = 8;

/// Tells that numbers are little-endian. Most adapters don't look at it.
const BYTE_ORDER: u32 = 0x0000_BEEF;

// The same bits say what an adapter can do, and which of it to turn on.
const LISTEN_ONLY: u32 = 1 << 0;
const LOOP_BACK: u32 = 1 << 1;
const HARDWARE_TIMESTAMP: u32 = 1 << 4;
const FD: u32 = 1 << 8;
/// An erratum of the chip needs another byte after each frame.
const EXTRA_BYTE: u32 = 1 << 9;
const HAS_LIMITS_EXTENDED: u32 = 1 << 10;

const FLAG_OVERFLOW: u8 = 1 << 0;
const FLAG_FD: u8 = 1 << 1;
const FLAG_BRS: u8 = 1 << 2;
const FLAG_ESI: u8 = 1 << 3;

const ID_EXTENDED: u32 = 0x8000_0000;
const ID_REMOTE: u32 = 0x4000_0000;
const ID_ERROR: u32 = 0x2000_0000;
const ID_MASK: u32 = 0x1FFF_FFFF;

/// Instead of the number of a sent frame, for one that was received.
const RECEIVED: u32 = 0xFFFF_FFFF;
const HEADER: usize = 12;
/// The largest frame, with its time and an extra byte.
const MAX_FRAME: usize = HEADER + 64 + 4 + 1;
/// Frames on their way at a time, as in Linux's driver.
const SLOTS: usize = 10;

const DEFAULT_BITRATE: u32 = 500_000;
/// Where bits are sampled, as `CiA` recommends.
const SAMPLE_POINT: f64 = 0.875;
const FD_SAMPLE_POINT: f64 = 0.8;

/// How to open a [`UsbBus`] with this protocol.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
#[allow(clippy::struct_excessive_bools)] // independent options
pub struct GsUsbConfig {
    selector: Selector,
    /// Which channel of the adapter, from 0.
    pub channel: u8,
    /// Whether to open it for CAN FD.
    pub fd: bool,
    /// The nominal bitrate.
    pub bitrate: u32,
    /// The data bitrate; the nominal one if `None`.
    pub data_bitrate: Option<u32>,
    /// An exact bit timing instead of the bitrates.
    pub timing: Option<Timing>,
    /// Whether to only listen.
    pub listen_only: bool,
    /// Whether to receive what is sent, without a bus.
    pub loopback: bool,
    /// Whether to take the adapter from Linux's driver.
    pub detach_kernel_driver: bool,
    /// Whether to receive the frames this bus sends.
    pub receive_own_messages: bool,
    interface: &'static str,
}

impl GsUsbConfig {
    /// The first channel of an adapter at 500 kbit/s. `adapter` is its place in the list or
    /// its serial number, or empty for the first one.
    pub fn new(adapter: &str) -> Self {
        Self {
            selector: Selector::from_text(adapter),
            channel: 0,
            fd: false,
            bitrate: DEFAULT_BITRATE,
            data_bitrate: None,
            timing: None,
            listen_only: false,
            loopback: false,
            detach_kernel_driver: false,
            receive_own_messages: false,
            interface: "gs_usb",
        }
    }

    /// Opens the bus.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Initialization`] if there is no such adapter, it is in use, or it can't
    /// do what was asked, and [`ErrorKind::InvalidInput`] for a bitrate it doesn't have.
    pub fn open(&self) -> Result<UsbBus> {
        let mut found = self
            .selector
            .select(self.interface, device::list(self.interface, &IDS)?)?;
        found.detach = self.detach_kernel_driver;
        self.open_device(&found)
    }

    fn open_device(&self, found: &Found) -> Result<UsbBus> {
        static OPEN: Shared<Channel> = Shared::new();
        OPEN.open(
            self.interface,
            found,
            |device| {
                let order = Request {
                    value: 1,
                    ..to_channel(HOST_FORMAT, 0)
                };
                // Adapters without this may refuse it.
                if let Err(e) = device.control_out(order, &BYTE_ORDER.to_le_bytes()) {
                    log::debug!("{}: setting the byte order failed: {e}", self.interface);
                }
                Ok(Receiver)
            },
            |device, lines, _| self.start(found, device, lines),
        )
    }

    fn start(
        &self,
        found: &Found,
        device: &dyn Device,
        lines: &Lines<Channel>,
    ) -> Result<(u8, Arc<Channel>, BusInfo)> {
        let name = self.interface;
        let refuse = |what: &str| Error::new(ErrorKind::Initialization, format!("{name}: {what}"));
        let config = device
            .control_in(
                Request {
                    value: 1,
                    ..to_channel(DEVICE_CONFIG, 0)
                },
                12,
            )
            .map_err(|e| setup_error(name, "asking what the adapter is", e))?;
        let count = config
            .get(3)
            .ok_or_else(|| refuse("the adapter's answer is too short"))?;
        if self.channel > *count {
            let count = u16::from(*count) + 1;
            return Err(refuse(&format!(
                "there is no channel {}, as the adapter has {count} (from 0)",
                self.channel
            )));
        }
        let version = u32_at(&config, 4).unwrap_or_default();
        let mut limits = Limits::read(device, name, self.channel)?;
        let mut data_timing_request = DATA_BIT_TIMING;
        if found.product == "CANtact Pro" && version <= 2 {
            limits.features |= EXTRA_BYTE;
            data_timing_request = CANTACT_PRO_DATA_BIT_TIMING;
        }

        let mut flags = limits.features & HARDWARE_TIMESTAMP;
        for (on, flag, what) in [
            (self.listen_only, LISTEN_ONLY, "listen-only mode"),
            (self.loopback, LOOP_BACK, "loopback mode"),
            (self.fd, FD, "CAN FD"),
        ] {
            if on && limits.features & flag == 0 {
                return Err(refuse(&format!("the adapter has no {what}")));
            }
            flags |= if on { flag } else { 0 };
        }
        let (nominal, data) = self.timings(&limits)?;

        let channel = Arc::new(Channel {
            port: Port::new(
                name,
                match self.channel {
                    0 => found.channel(),
                    n => format!("{}@{n}", found.channel()),
                },
                self.receive_own_messages,
            ),
            number: self.channel,
            features: limits.features,
            flags: Mutex::new(flags),
            slots: Mutex::default(),
            free: Condvar::new(),
            clock: Mutex::new(DeviceClock::new(1_000, 1 << 32)),
            controller: Mutex::new(ControllerState::Active),
            full: AtomicBool::new(false),
        });
        if lock(lines).contains_key(&self.channel) {
            return Err(already_open(name, &self.channel.to_string()));
        }

        // It may still be on the bus since a program that crashed.
        channel.stop(device);
        let failed = |doing| move |e| setup_error(name, doing, e);
        let to = |request| to_channel(request, self.channel);
        device
            .control_out(to(BIT_TIMING), &timing_bytes(nominal))
            .map_err(failed("setting the bitrate"))?;
        if let Some(data) = data {
            device
                .control_out(to(data_timing_request), &timing_bytes(data))
                .map_err(failed("setting the data bitrate"))?;
        }
        lock(lines).insert(self.channel, Arc::clone(&channel));
        channel
            .set_mode(device, flags)
            .map_err(failed("starting the channel"))?;

        let mut capabilities =
            Capabilities::OWN_MESSAGES | Capabilities::ERROR_FRAMES | Capabilities::CONFIGURE;
        capabilities.set(Capabilities::FD, self.fd);
        capabilities.set(
            Capabilities::LISTEN_ONLY,
            limits.features & LISTEN_ONLY != 0,
        );
        capabilities.set(
            Capabilities::HARDWARE_TIMESTAMPS,
            flags & HARDWARE_TIMESTAMP != 0,
        );
        let protocol = if self.fd {
            Protocol::Fd
        } else {
            Protocol::Classic
        };
        let mut info = BusInfo::new(name, channel.port.channel.to_string(), protocol)
            .with_bitrate(bitrate(limits.clock, nominal))
            .with_capabilities(capabilities)
            .with_device(found.describe("gs_usb adapter"))
            .with_firmware(version.to_string());
        info.data_bitrate = data.map(|data| bitrate(limits.clock, data));
        Ok((self.channel, channel, info))
    }

    fn timings(&self, limits: &Limits) -> Result<(Segments, Option<Segments>)> {
        let name = self.interface;
        let invalid = |what: String| Error::new(ErrorKind::InvalidInput, format!("{name}: {what}"));
        let clock = limits.clock;
        let no_clock =
            |e| invalid(format!("the timing doesn't work at {clock} Hz: {e}")).with_source(e);
        let check = |segments: Segments, range: &Range| {
            if range.contains(segments) {
                return Ok(segments);
            }
            Err(invalid("the adapter can't do this timing".into()))
        };
        match &self.timing {
            Some(Timing::Classic(t)) => {
                let t = if t.f_clock() == clock {
                    *t
                } else {
                    t.recreate_with_f_clock(clock).map_err(no_clock)?
                };
                let segments = Segments {
                    brp: t.brp(),
                    tseg1: t.tseg1(),
                    tseg2: t.tseg2(),
                    sjw: t.sjw(),
                };
                return Ok((check(segments, &limits.nominal)?, None));
            }
            Some(Timing::Fd(t)) => {
                let t = if t.f_clock() == clock {
                    *t
                } else {
                    t.recreate_with_f_clock(clock).map_err(no_clock)?
                };
                let nominal = check(t.nominal(), &limits.nominal)?;
                return Ok((nominal, Some(check(t.data(), &limits.data)?)));
            }
            None => {}
        }
        let find = |bitrate, range: &Range, sample_point| {
            range
                .find(clock, bitrate, sample_point)
                .ok_or_else(|| invalid(format!("the adapter can't do {bitrate} bit/s")))
        };
        if !self.fd {
            return Ok((find(self.bitrate, &limits.nominal, SAMPLE_POINT)?, None));
        }
        let data = self.data_bitrate.unwrap_or(self.bitrate);
        Ok((
            find(self.bitrate, &limits.nominal, FD_SAMPLE_POINT)?,
            Some(find(data, &limits.data, FD_SAMPLE_POINT)?),
        ))
    }

    fn from_config(interface: &'static str, config: &BusConfig) -> Result<Self> {
        let invalid =
            |what: String| Error::new(ErrorKind::InvalidInput, format!("{interface}: {what}"));
        if config.fd.is_some() && matches!(config.timing, Some(Timing::Classic(_))) {
            return Err(invalid("CAN FD needs a bit timing for CAN FD".into()));
        }
        let mut options = Options::new(config);
        let number = |text: &str| {
            text.trim()
                .parse::<u8>()
                .map_err(|_| invalid(format!("`{text}` is not the number of a channel")))
        };
        let (selector, channel, listen_only) = if interface == "cantact" {
            let text = config.channel.trim();
            let text = text.strip_prefix("ch:").unwrap_or(text);
            let channel = if text.is_empty() { 0 } else { number(text)? };
            let selector = Selector::from_options(&mut options, "")?;
            (selector, channel, options.bool("monitor")?)
        } else {
            let (adapter, channel) = match config.channel.rsplit_once('@') {
                Some((adapter, channel)) => (adapter, number(channel)?),
                None => (config.channel.as_str(), 0),
            };
            let selector = Selector::from_options(&mut options, adapter)?;
            (selector, channel, None)
        };
        let this = Self {
            selector,
            channel,
            fd: config.is_fd(),
            bitrate: config.nominal_bitrate().unwrap_or(DEFAULT_BITRATE),
            data_bitrate: config.data_bitrate(),
            timing: config.timing,
            listen_only: options
                .bool("listen_only")?
                .or(listen_only)
                .unwrap_or(false),
            loopback: options.bool("loopback")?.unwrap_or(false),
            detach_kernel_driver: options.bool("detach_kernel_driver")?.unwrap_or(false),
            receive_own_messages: config.receive_own_messages,
            interface,
        };
        options.finish();
        Ok(this)
    }
}

impl TryFrom<&BusConfig> for GsUsbConfig {
    type Error = Error;

    fn try_from(config: &BusConfig) -> Result<Self> {
        Self::from_config("gs_usb", config)
    }
}

/// The registry's entry points.
#[cfg(feature = "gs_usb")]
pub(crate) fn open(config: &BusConfig) -> Result<Box<dyn Bus>> {
    Ok(Box::new(
        GsUsbConfig::from_config("gs_usb", config)?.open()?,
    ))
}

#[cfg(feature = "cantact")]
pub(crate) fn open_cantact(config: &BusConfig) -> Result<Box<dyn Bus>> {
    Ok(Box::new(
        GsUsbConfig::from_config("cantact", config)?.open()?,
    ))
}

impl Found {
    /// What to call it in messages: its serial number, if it has one.
    fn channel(&self) -> String {
        if self.serial.is_empty() {
            self.key.clone()
        } else {
            self.serial.clone()
        }
    }
}

const fn to_channel(request: u8, channel: u8) -> Request {
    Request {
        to_interface: true,
        request,
        value: channel as u16,
        index: 0,
    }
}

fn bitrate(clock: u32, s: Segments) -> u32 {
    clock / (s.brp * (1 + s.tseg1 + s.tseg2))
}

fn timing_bytes(s: Segments) -> Vec<u8> {
    // The propagation segment is separate, but only the sum matters.
    let values = [1, s.tseg1 - 1, s.tseg2, s.sjw, s.brp];
    values.iter().flat_map(|v| v.to_le_bytes()).collect()
}

/// The bit timings that a controller can do.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Range {
    tseg1: (u32, u32),
    tseg2: (u32, u32),
    sjw: u32,
    /// The least, the most, and the step.
    brp: (u32, u32, u32),
}

impl Range {
    fn parse(bytes: &[u8], at: usize) -> Option<Self> {
        let get = |n: usize| u32_at(bytes, at + 4 * n);
        let this = Self {
            // One quantum of it is the propagation segment.
            tseg1: (get(0)?.max(2), get(1)?.min(4096)),
            tseg2: (get(2)?.max(1), get(3)?.min(4096)),
            sjw: get(4)?.max(1),
            brp: (get(5)?.max(1), get(6)?.min(65_536), get(7)?.max(1)),
        };
        let valid = this.tseg1.0 <= this.tseg1.1
            && this.tseg2.0 <= this.tseg2.1
            && this.brp.0 <= this.brp.1;
        valid.then_some(this)
    }

    fn contains(&self, s: Segments) -> bool {
        let within = |value, (least, most)| least <= value && value <= most;
        let (least, most, step) = self.brp;
        within(s.tseg1, self.tseg1)
            && within(s.tseg2, self.tseg2)
            && (1..=self.sjw).contains(&s.sjw)
            && within(s.brp, (least, most))
            && (s.brp - least) % step == 0
    }

    /// The timing closest to a bitrate, then to a sample point, then the finest.
    fn find(&self, clock: u32, bitrate: u32, sample_point: f64) -> Option<Segments> {
        /// In millionths. Some bitrates are rounded in their names, such as 83333.
        const TOLERANCE: u64 = 5_000;

        let wanted = u64::from(bitrate);
        let mut best: Option<((u64, u64), Segments)> = None;
        for brp in (self.brp.0..=self.brp.1).step_by(self.brp.2 as usize) {
            let quanta = (f64::from(clock) / (f64::from(brp) * f64::from(bitrate))).round();
            if quanta < f64::from(1 + self.tseg1.0 + self.tseg2.0) {
                // Larger ones have even fewer.
                break;
            }
            if quanta > f64::from(1 + self.tseg1.1 + self.tseg2.1) {
                continue;
            }
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)] // at most 8193
            let quanta = quanta as u32;
            let real = u64::from(brp) * u64::from(quanta) * wanted;
            let error = real.abs_diff(clock.into()) * 1_000_000 / u64::from(clock);
            if error > TOLERANCE {
                continue;
            }
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)] // less than quanta
            let tseg2 = (f64::from(quanta) * (1.0 - sample_point)).round() as u32;
            // As far as the other segment allows.
            let least = self.tseg2.0.max((quanta - 1).saturating_sub(self.tseg1.1));
            let most = self.tseg2.1.min(quanta - 1 - self.tseg1.0);
            if least > most {
                continue;
            }
            let tseg2 = tseg2.clamp(least, most);
            let reached = 1.0 - f64::from(tseg2) / f64::from(quanta);
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)] // at most 1000
            let off = ((reached - sample_point).abs() * 1000.0).round() as u64;
            if best.is_none_or(|(least, _)| (error, off) < least) {
                let segments = Segments {
                    brp,
                    tseg1: quanta - 1 - tseg2,
                    tseg2,
                    sjw: (tseg2 / 2).clamp(1, self.sjw),
                };
                best = Some(((error, off), segments));
            }
        }
        best.map(|(_, segments)| segments)
    }
}

/// What a channel can do.
#[derive(Debug, PartialEq, Eq)]
struct Limits {
    features: u32,
    clock: u32,
    nominal: Range,
    data: Range,
}

impl Limits {
    fn read(device: &dyn Device, name: &str, channel: u8) -> Result<Self> {
        let failed = |e| setup_error(name, "asking what the adapter can do", e);
        let bytes = device
            .control_in(to_channel(LIMITS, channel), 40)
            .map_err(failed)?;
        let extended = u32_at(&bytes, 0).is_some_and(|f| f & HAS_LIMITS_EXTENDED != 0);
        let bytes = if extended {
            device
                .control_in(to_channel(LIMITS_EXTENDED, channel), 72)
                .map_err(failed)?
        } else {
            bytes
        };
        Self::parse(&bytes).ok_or_else(|| {
            let message = format!("{name}: the adapter says nothing sensible about its bitrates");
            Error::new(ErrorKind::Initialization, message)
        })
    }

    fn parse(bytes: &[u8]) -> Option<Self> {
        let nominal = Range::parse(bytes, 8)?;
        Some(Self {
            features: u32_at(bytes, 0)?,
            clock: u32_at(bytes, 4).filter(|clock| *clock > 0)?,
            nominal,
            data: Range::parse(bytes, 40).unwrap_or(nominal),
        })
    }
}

/// An open channel.
struct Channel {
    port: Port,
    number: u8,
    features: u32,
    flags: Mutex<u32>,
    /// The frames on their way, by the number that the adapter sends back when they are done.
    slots: Mutex<[Option<Frame>; SLOTS]>,
    free: Condvar,
    clock: Mutex<DeviceClock>,
    controller: Mutex<ControllerState>,
    /// Whether a lost message was reported since the last one that was not.
    full: AtomicBool,
}

impl Channel {
    fn set_mode(&self, device: &dyn Device, flags: u32) -> io::Result<()> {
        const START: u32 = 1;
        let mut mode = START.to_le_bytes().to_vec();
        mode.extend(flags.to_le_bytes());
        device.control_out(to_channel(MODE, self.number), &mode)
    }

    fn release(&self, slot: usize) -> Option<Frame> {
        let frame = lock(&self.slots).get_mut(slot)?.take();
        self.free.notify_one();
        frame
    }

    fn encode(&self, slot: usize, frame: &Frame) -> Vec<u8> {
        let mut id = frame.id().map_or(0, |id| {
            id.as_raw() | if id.is_extended() { ID_EXTENDED } else { 0 }
        });
        let mut flags = 0;
        let dlc = match frame {
            Frame::Remote(f) => {
                id |= ID_REMOTE;
                f.dlc()
            }
            Frame::Fd(f) => {
                flags = FLAG_FD;
                flags |= if f.brs() { FLAG_BRS } else { 0 };
                flags |= if f.esi() { FLAG_ESI } else { 0 };
                f.dlc()
            }
            _ => len_to_dlc(frame.len()).unwrap_or_default(),
        };
        #[allow(clippy::cast_possible_truncation)] // less than SLOTS
        let mut bytes = (slot as u32).to_le_bytes().to_vec();
        bytes.extend(id.to_le_bytes());
        bytes.extend([dlc, self.number, flags, 0]);
        bytes.extend(frame.data());
        // The size is the same for all, also for classic frames with CAN FD.
        let data = if *lock(&self.flags) & FD == 0 { 8 } else { 64 };
        let extra = usize::from(self.features & EXTRA_BYTE != 0);
        bytes.resize(HEADER + data + extra, 0);
        bytes
    }

    fn take(&self, received: Received, now: Timestamp) {
        let time = match received.micros {
            Some(micros) if *lock(&self.flags) & HARDWARE_TIMESTAMP != 0 => {
                lock(&self.clock).time(micros.into(), now)
            }
            _ => now,
        };
        if received.echo != RECEIVED {
            let slot = usize::try_from(received.echo).unwrap_or(usize::MAX);
            match self.release(slot) {
                Some(frame) => self.port.sent(frame, time),
                None => log::debug!("gs_usb: the adapter sent a frame nobody asked for"),
            }
        } else if let Some(frame) = received.frame {
            if let Frame::Error(error) = &frame {
                if let Some(state) = error.controller_state {
                    *lock(&self.controller) = state;
                }
            }
            self.port.received(frame, time);
        }
        if !received.overflow {
            self.full.store(false, Ordering::Relaxed);
        } else if !self.full.swap(true, Ordering::Relaxed) {
            self.port.queue.push_error(Error::new(
                ErrorKind::Operation,
                "messages were lost, as the adapter's receive queue was full",
            ));
        }
    }
}

impl Line for Channel {
    fn port(&self) -> &Port {
        &self.port
    }

    fn state(&self) -> Option<BusState> {
        if *lock(&self.flags) & LISTEN_ONLY != 0 {
            return Some(BusState::ListenOnly);
        }
        Some((*lock(&self.controller)).into())
    }

    fn send(&self, device: &dyn Device, frame: &Frame, timeout: Option<Duration>) -> Result<()> {
        let deadline = timeout.and_then(|t| Instant::now().checked_add(t));
        let mut slots = lock(&self.slots);
        let slot = loop {
            if let Some(slot) = slots.iter().position(Option::is_none) {
                break slot;
            }
            self.port.queue.check_open()?;
            // Looks now and then whether the adapter is still there.
            let soon = Instant::now() + READ_TIMEOUT;
            let until = deadline.map_or(soon, |d| d.min(soon));
            slots = wait_until(&self.free, slots, Some(until)).0;
            if deadline.is_some_and(|d| Instant::now() >= d) && slots.iter().all(Option::is_some) {
                return Err(Error::new(
                    ErrorKind::Timeout,
                    "the frames before it are not sent yet; does another node acknowledge them?",
                ));
            }
        };
        slots[slot] = Some(frame.clone());
        drop(slots);
        let left = deadline.map(|d| d.saturating_duration_since(Instant::now()));
        write_frame(device, &self.port, None, &self.encode(slot, frame), left)
            .inspect_err(|_| drop(self.release(slot)))
    }

    fn set_state(&self, device: &dyn Device, state: BusState) -> Result<()> {
        let mut flags = lock(&self.flags);
        let new = match state {
            BusState::Active => *flags & !LISTEN_ONLY,
            BusState::ListenOnly if self.features & LISTEN_ONLY != 0 => *flags | LISTEN_ONLY,
            _ => {
                let message = format!("the adapter can't change its state to {state:?}");
                return Err(Error::new(ErrorKind::Unsupported, message));
            }
        };
        // The frames on their way are dropped with this.
        self.stop(device);
        *lock(&self.slots) = Default::default();
        self.free.notify_all();
        self.set_mode(device, new).map_err(|e| {
            let message = format!("restarting the channel failed: {e}");
            Error::new(ErrorKind::Operation, message).with_source(e)
        })?;
        *flags = new;
        *lock(&self.controller) = ControllerState::Active;
        Ok(())
    }

    fn stop(&self, device: &dyn Device) {
        if let Err(e) = device.control_out(to_channel(MODE, self.number), &[0; 8]) {
            log::debug!("gs_usb: stopping the channel failed: {e}");
        }
    }
}

/// A frame as the adapter sends it.
#[derive(Debug, PartialEq)]
struct Received {
    echo: u32,
    channel: u8,
    overflow: bool,
    /// `None` if it makes no sense.
    frame: Option<Frame>,
    micros: Option<u32>,
}

fn decode(bytes: &[u8]) -> Option<Received> {
    let (header, rest) = bytes.split_first_chunk::<HEADER>()?;
    let (echo, id) = (u32_at(header, 0)?, u32_at(header, 4)?);
    let [dlc, channel, flags, _] = [header[8], header[9], header[10], header[11]];
    let fd = flags & FLAG_FD != 0;
    let size = if fd { 64 } else { 8 };
    Some(Received {
        echo,
        channel,
        overflow: flags & FLAG_OVERFLOW != 0,
        frame: decode_frame(id, dlc, flags, rest),
        micros: u32_at(rest, size),
    })
}

fn decode_frame(raw: u32, dlc: u8, flags: u8, rest: &[u8]) -> Option<Frame> {
    if raw & ID_ERROR != 0 {
        let data = *rest.first_chunk()?;
        return Some(ErrorFrame::from_linux(raw & ID_MASK, data).into());
    }
    let id = make_id(raw & ID_MASK, raw & ID_EXTENDED != 0)?;
    if flags & FLAG_FD != 0 {
        let frame = FdFrame::new(id, rest.get(..dlc_to_len(dlc)?)?).ok()?;
        let frame = frame.with_brs(flags & FLAG_BRS != 0);
        return Some(frame.with_esi(flags & FLAG_ESI != 0).into());
    }
    // A classic frame may say 9 to 15, which means 8.
    let dlc = dlc.min(8);
    if raw & ID_REMOTE != 0 {
        return Some(RemoteFrame::new(id, dlc).ok()?.into());
    }
    Some(DataFrame::new(id, rest.get(..dlc.into())?).ok()?.into())
}

struct Receiver;

impl Driver<Channel> for Receiver {
    fn receive(&mut self, device: &dyn Device, lines: &Lines<Channel>) -> io::Result<()> {
        // Each transfer is one frame.
        let bytes = device.read(None, MAX_FRAME, READ_TIMEOUT)?;
        let now = Timestamp::now();
        let Some(received) = decode(&bytes) else {
            log::debug!("gs_usb: skipped {} bytes that make no sense", bytes.len());
            return Ok(());
        };
        let line = lock(lines).get(&received.channel).cloned();
        if let Some(line) = line {
            line.take(received, now);
        }
        Ok(())
    }
}

#[cfg(feature = "gs_usb")]
pub(crate) fn detect_gs_usb(_: &DetectOptions) -> Result<Vec<Detected>> {
    detect("gs_usb")
}

#[cfg(feature = "cantact")]
pub(crate) fn detect_cantact(_: &DetectOptions) -> Result<Vec<Detected>> {
    detect("cantact")
}

/// The adapters that are connected. How many channels one has is only known once it is open.
fn detect(interface: &'static str) -> Result<Vec<Detected>> {
    let found = device::list(interface, &IDS)?;
    let found = found.iter().enumerate().map(|(index, found)| {
        let mut config = BusConfig::new(interface, "0");
        if interface == "cantact" {
            config = config.with_extra("index", i64::try_from(index).unwrap_or_default());
        } else if found.serial.is_empty() {
            config.channel = index.to_string();
        } else {
            config.channel.clone_from(&found.serial);
        }
        let mut detected = Detected::new(config, found.describe("gs_usb adapter"));
        detected.hint = found
            .network
            .as_ref()
            .map(|name| format!("Linux made a network interface of it: use socketcan with {name}"));
        detected
    });
    Ok(found.collect())
}

#[cfg(test)]
mod tests;
