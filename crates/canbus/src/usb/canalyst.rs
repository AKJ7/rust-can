//! The `CANalyst-II` by Chuangxin, also sold under other names.
//!
//! The interface name is `canalystii`. The channel is 0 (the default) or 1. These options are
//! read from [`BusConfig::extra`]:
//!
//! | Option | Default | |
//! | --- | --- | --- |
//! | `device` | 0 | which adapter, if there are several |
//!
//! - **The bitrate** is needed, or a bit timing for a clock of 8 MHz. It is one of 5k, 10k,
//!   20k, 33.33k, 40k, 50k, 66.66k, 80k, 83.33k, 100k, 125k, 200k, 250k, 400k, 500k, 666k,
//!   800k and 1M.
//! - **Both channels** can be open at a time, each as a bus of its own.
//! - **Sending** succeeds when the adapter has the frame. Whether it got on the bus is not
//!   known, and own messages are reported by the computer when they are sent.
//! - **Receiving** asks the adapter for messages all the time, as it doesn't send them by
//!   itself.
//!
//! The protocol is known from the Python package `canalystii`.

use std::io;
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

use super::device::{self, Device, Found, Selector};
use super::{
    Driver, Line, Lines, Port, READ_TIMEOUT, Shared, UsbBus, already_open, make_id, setup_error,
    u32_at, write_frame,
};
use crate::clock::DeviceClock;
use crate::detect::{DetectOptions, Detected};
use crate::wire::{is_timeout, lock};
use crate::{
    Bus, BusConfig, BusInfo, Capabilities, DataFrame, Error, ErrorKind, Frame, IdExt as _, Options,
    Protocol, RemoteFrame, Result, Timestamp, Timing,
};

const NAME: &str = "canalystii";
const IDS: [(u16, u16); 1] = [(0x04D8, 0x0053)];
const CHANNELS: u8 = 2;
/// The clock that BTR0 and BTR1 are meant for.
const CLOCK: u32 = 8_000_000;
/// Each with BTR0 and BTR1.
const BITRATES: [(u32, [u8; 2]); 18] = [
    (5_000, [0xBF, 0xFF]),
    (10_000, [0x31, 0x1C]),
    (20_000, [0x18, 0x1C]),
    (33_330, [0x09, 0x6F]),
    (40_000, [0x87, 0xFF]),
    (50_000, [0x09, 0x1C]),
    (66_660, [0x04, 0x6F]),
    (80_000, [0x83, 0xFF]),
    (83_330, [0x03, 0x6F]),
    (100_000, [0x04, 0x1C]),
    (125_000, [0x03, 0x1C]),
    (200_000, [0x81, 0xFA]),
    (250_000, [0x01, 0x1C]),
    (400_000, [0x80, 0xFA]),
    (500_000, [0x00, 0x1C]),
    (666_000, [0x80, 0xB6]),
    (800_000, [0x00, 0x16]),
    (1_000_000, [0x00, 0x14]),
];

const INIT: u32 = 0x01;
const START: u32 = 0x02;
const STOP: u32 = 0x03;
const STATUS: u32 = 0x0A;
/// Of commands, answers, and buffers with up to [`PER_BUFFER`] messages.
const PACKET: usize = 64;
const PER_BUFFER: u32 = 3;
const MESSAGE: usize = 21;
/// How long to wait when no messages are there. The adapter has room for many.
const PAUSE: Duration = Duration::from_millis(2);
const ANSWER: Duration = Duration::from_secs(1);

/// The endpoints of a channel, for commands and for messages. Those to read from have the
/// highest bit set too.
const fn endpoints(channel: u8) -> (u8, u8) {
    if channel == 0 { (2, 1) } else { (4, 3) }
}

/// How to open a [`UsbBus`] with this protocol.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct CanalystConfig {
    /// Which adapter, from 0.
    pub device: usize,
    /// Which of its channels, 0 or 1.
    pub channel: u8,
    /// The registers BTR0 and BTR1.
    pub registers: [u8; 2],
    /// Whether to receive the frames this bus sends.
    pub receive_own_messages: bool,
}

impl CanalystConfig {
    /// A channel of the first adapter.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::InvalidInput`] if the adapter has no such bitrate.
    pub fn new(channel: u8, bitrate: u32) -> Result<Self> {
        let known = BITRATES.iter().find(|(rate, _)| *rate == bitrate);
        let (_, registers) = known.ok_or_else(|| {
            let rates: Vec<String> = BITRATES.iter().map(|(rate, _)| rate.to_string()).collect();
            invalid(&format!("the bitrate must be one of {}", rates.join(", ")))
        })?;
        Ok(Self {
            device: 0,
            channel,
            registers: *registers,
            receive_own_messages: false,
        })
    }

    /// Opens the bus.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Initialization`] if there is no such adapter, or it is in use.
    pub fn open(&self) -> Result<UsbBus> {
        let found = device::list(NAME, &IDS)?;
        self.open_device(&Selector::Index(self.device).select(NAME, found)?)
    }

    fn open_device(&self, found: &Found) -> Result<UsbBus> {
        static OPEN: Shared<Channel> = Shared::new();
        if self.channel >= CHANNELS {
            return Err(invalid("it has the channels 0 and 1"));
        }
        OPEN.open(
            NAME,
            found,
            |_| Ok(Receiver),
            |device, lines, _| {
                if lock(lines).contains_key(&self.channel) {
                    return Err(already_open(NAME, &self.channel.to_string()));
                }
                let [btr0, btr1] = self.registers.map(u32::from);
                // What the numbers besides the registers mean is not known.
                let init = command(&[INIT, 1, 0xFFFF_FFFF, 0, 1, 0, btr0, btr1, 0, 1]);
                let (endpoint, _) = endpoints(self.channel);
                for command in [init, command(&[START])] {
                    device
                        .write(Some(endpoint), &command, ANSWER)
                        .map_err(|e| setup_error(NAME, "starting the channel", e))?;
                }
                let own = self.receive_own_messages;
                let line = Arc::new(Channel {
                    number: self.channel,
                    port: Port::new(NAME, u32::from(self.channel), own),
                    clock: Mutex::new(DeviceClock::new(100_000, 1 << 32)),
                    order: Mutex::default(),
                });
                lock(lines).insert(self.channel, Arc::clone(&line));
                let info = BusInfo::new(NAME, self.channel.to_string(), Protocol::Classic)
                    .with_capabilities(
                        Capabilities::OWN_MESSAGES
                            | Capabilities::CONFIGURE
                            | Capabilities::HARDWARE_TIMESTAMPS,
                    )
                    .with_device(found.describe("CANalyst-II"));
                let known = BITRATES.iter().find(|(_, r)| *r == self.registers);
                let info = match known {
                    Some((bitrate, _)) => info.with_bitrate(*bitrate),
                    None => info,
                };
                Ok((self.channel, line, info))
            },
        )
    }
}

fn invalid(what: &str) -> Error {
    Error::new(ErrorKind::InvalidInput, format!("{NAME}: {what}"))
}

impl TryFrom<&BusConfig> for CanalystConfig {
    type Error = Error;

    fn try_from(config: &BusConfig) -> Result<Self> {
        if config.is_fd() {
            let message = format!("{NAME}: this adapter only does classic CAN");
            return Err(Error::new(ErrorKind::Unsupported, message));
        }
        let channel = match config.channel.trim() {
            "" | "0" => 0,
            "1" => 1,
            "0,1" | "0, 1" => {
                return Err(invalid(
                    "open a bus for each channel, instead of one for both",
                ));
            }
            other => {
                return Err(invalid(&format!(
                    "the channel must be 0 or 1, not `{other}`"
                )));
            }
        };
        let mut this = match (&config.timing, config.nominal_bitrate()) {
            (Some(Timing::Classic(timing)), _) => {
                let timing = timing.recreate_with_f_clock(CLOCK)?;
                Self {
                    device: 0,
                    channel,
                    registers: [timing.btr0(), timing.btr1()],
                    receive_own_messages: false,
                }
            }
            (_, Some(bitrate)) => Self::new(channel, bitrate)?,
            (_, None) => return Err(invalid("a bitrate is needed")),
        };
        let mut options = Options::new(config);
        this.device = options.int("device")?.unwrap_or(0);
        options.finish();
        this.receive_own_messages = config.receive_own_messages;
        Ok(this)
    }
}

/// The registry's entry point.
pub(crate) fn open(config: &BusConfig) -> Result<Box<dyn Bus>> {
    Ok(Box::new(CanalystConfig::try_from(config)?.open()?))
}

pub(crate) fn detect(_: &DetectOptions) -> Result<Vec<Detected>> {
    let mut all = Vec::new();
    for (index, found) in device::list(NAME, &IDS)?.iter().enumerate() {
        for channel in 0..CHANNELS {
            let mut config = BusConfig::new(NAME, channel.to_string());
            if index > 0 {
                config = config.with_extra("device", i64::try_from(index).unwrap_or_default());
            }
            let description = format!("{} (channel {channel})", found.describe("CANalyst-II"));
            all.push(Detected::new(config, description));
        }
    }
    Ok(all)
}

fn command(values: &[u32]) -> Vec<u8> {
    let mut bytes: Vec<u8> = values.iter().flat_map(|v| v.to_le_bytes()).collect();
    bytes.resize(PACKET, 0);
    bytes
}

/// A buffer with one message.
fn encode(frame: &Frame) -> Vec<u8> {
    let (id, extended) = frame
        .id()
        .map_or((0, false), |id| (id.as_raw(), id.is_extended()));
    let (remote, dlc) = match frame {
        Frame::Remote(f) => (true, f.dlc()),
        _ => (false, u8::try_from(frame.len()).unwrap_or(8)),
    };
    let mut bytes = vec![1];
    bytes.extend(id.to_le_bytes());
    // The time, whether there is one, and to send it until it is acknowledged.
    bytes.extend([0, 0, 0, 0, 1, 0]);
    bytes.extend([remote.into(), extended.into(), dlc]);
    bytes.extend(frame.data());
    bytes.resize(PACKET, 0);
    bytes
}

/// The messages of a buffer, each with its time. Those that make no sense are left out.
fn decode(buffer: &[u8]) -> impl Iterator<Item = (Frame, u32)> + '_ {
    let count = buffer.first().map_or(0, |n| usize::from(*n));
    let messages = buffer.get(1..).unwrap_or_default().chunks_exact(MESSAGE);
    messages.take(count).filter_map(|message| {
        let (id, ticks) = (u32_at(message, 0)?, u32_at(message, 4)?);
        let [remote, extended] = [message[10] != 0, message[11] != 0];
        let (len, id) = (message[12].min(8), make_id(id, extended)?);
        let frame = if remote {
            RemoteFrame::new(id, len).ok()?.into()
        } else {
            DataFrame::new(id, &message[13..13 + usize::from(len)])
                .ok()?
                .into()
        };
        Some((frame, ticks))
    })
}

/// An open channel.
struct Channel {
    number: u8,
    port: Port,
    clock: Mutex<DeviceClock>,
    /// Held while sending, so that own messages are in the order they were sent.
    order: Mutex<()>,
}

impl Line for Channel {
    fn port(&self) -> &Port {
        &self.port
    }

    fn send(&self, device: &dyn Device, frame: &Frame, timeout: Option<Duration>) -> Result<()> {
        let _order = lock(&self.order);
        let (_, endpoint) = endpoints(self.number);
        let bytes = encode(frame);
        write_frame(device, &self.port, Some(endpoint), &bytes, timeout)?;
        self.port.sent(frame.clone(), Timestamp::now());
        Ok(())
    }

    fn stop(&self, device: &dyn Device) {
        let (endpoint, _) = endpoints(self.number);
        if let Err(e) = device.write(Some(endpoint), &command(&[STOP]), ANSWER) {
            log::debug!("{NAME}: stopping the channel failed: {e}");
        }
    }
}

impl Channel {
    /// Fetches what is there. Returns whether there was something.
    fn poll(&self, device: &dyn Device) -> io::Result<bool> {
        let (commands, messages) = endpoints(self.number);
        device.write(Some(commands), &command(&[STATUS]), ANSWER)?;
        let answer = device.read(Some(commands | 0x80), PACKET, ANSWER);
        let answer = answer.map_err(|e| {
            if is_timeout(&e) {
                // An answer that comes later would be taken for that to another question.
                return io::Error::new(io::ErrorKind::BrokenPipe, "the adapter doesn't answer");
            }
            e
        })?;
        let mut waiting = u32_at(&answer, 4).unwrap_or_default();
        if waiting == 0 {
            return Ok(false);
        }
        // The adapter doesn't always fill its buffers, so there can be more of them.
        let mut left = waiting.div_ceil(PER_BUFFER) + 1;
        while waiting > 0 && left > 0 {
            let buffer = match device.read(Some(messages | 0x80), PACKET, READ_TIMEOUT) {
                Err(e) if is_timeout(&e) => break,
                buffer => buffer?,
            };
            let now = Timestamp::now();
            for (frame, ticks) in buffer.chunks(PACKET).flat_map(decode) {
                let time = lock(&self.clock).time(ticks.into(), now);
                self.port.received(frame, time);
                waiting = waiting.saturating_sub(1);
            }
            left -= 1;
        }
        Ok(true)
    }
}

struct Receiver;

impl Driver<Channel> for Receiver {
    fn receive(&mut self, device: &dyn Device, lines: &Lines<Channel>) -> io::Result<()> {
        let lines: Vec<Arc<Channel>> = lock(lines).values().cloned().collect();
        let mut any = false;
        for line in &lines {
            any |= line.poll(device)?;
        }
        if !any {
            thread::sleep(PAUSE);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests;
