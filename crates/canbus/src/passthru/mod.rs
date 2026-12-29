//! Vehicle diagnostic adapters, through one of the two standard pass-thru APIs that their
//! drivers implement: SAE J2534 ([`j2534`], for cars) and TMC RP1210 ([`rp1210`], for trucks,
//! buses and off-highway machines).
//!
//! Both carry classic CAN data frames only: no CAN FD, no remote or error frames, and no
//! listen-only mode.
//!
//! # 32-bit drivers
//!
//! Most of these drivers are 32-bit DLLs, which a 64-bit program can't load. They run in a
//! [`bridge`] instead: a 32-bit program, `rust-can-bridge32.exe`, that is started when a bus
//! opens. It is looked for in the `bridge` option, the environment variable
//! `RUST_CAN_BRIDGE`, and the directory of the running program.

pub mod bridge;
#[cfg(feature = "j2534")]
pub mod j2534;
#[cfg(feature = "rp1210")]
pub mod rp1210;

use std::collections::VecDeque;
use std::path::PathBuf;
use std::sync::Mutex;
use std::time::Duration;

use crate::clock::DeviceClock;
use crate::vendor::{Reading, Receiver, lock, messages_lost, nothing_yet};
use crate::{
    BusConfig, DataFrame, Direction, Error, ErrorKind, Frame, IdExt as _, Message, Options, Result,
    Timestamp, id,
};

/// What a driver had to give when it was asked.
#[derive(Debug, Default)]
struct Batch {
    messages: Vec<Raw>,
    /// Whether messages before these were lost.
    lost: bool,
}

/// A received frame, as both APIs have it.
#[derive(Debug, PartialEq, Eq)]
struct Raw {
    id: u32,
    extended: bool,
    data: Vec<u8>,
    /// By the adapter's clock, in its ticks.
    ticks: u32,
    own: bool,
}

/// The received messages of a bus whose driver gives them only when asked.
#[derive(Debug)]
struct Inbox {
    receiver: Receiver,
    waiting: Mutex<VecDeque<Message>>,
    clock: Mutex<DeviceClock>,
    channel: String,
}

impl Inbox {
    fn new(channel: &str, nanos_per_tick: u64) -> Self {
        Self {
            receiver: Receiver::default(),
            waiting: Mutex::default(),
            clock: Mutex::new(DeviceClock::new(nanos_per_tick, 1 << 32)),
            channel: channel.to_owned(),
        }
    }

    /// Receives the next message. `read` returns what there is without waiting.
    fn recv(
        &self,
        timeout: Option<Duration>,
        mut read: impl FnMut() -> Result<Batch>,
    ) -> Result<Option<Message>> {
        self.receiver
            .recv(timeout, |wait| self.next(wait, &mut read))
    }

    /// The same for `Bus::recv_batch`.
    fn recv_batch(
        &self,
        messages: &mut Vec<Message>,
        max: usize,
        timeout: Option<Duration>,
        mut read: impl FnMut() -> Result<Batch>,
    ) -> Result<usize> {
        self.receiver
            .recv_batch(messages, max, timeout, |wait| self.next(wait, &mut read))
    }

    fn next(&self, wait: Duration, read: &mut impl FnMut() -> Result<Batch>) -> Result<Reading> {
        if let Some(msg) = lock(&self.waiting).pop_front() {
            return Ok(Reading::Message(msg));
        }
        let batch = read()?;
        let now = Timestamp::now();
        let mut waiting = lock(&self.waiting);
        for raw in batch.messages {
            waiting.push_back(self.message(&raw, now)?);
        }
        match (waiting.pop_front(), batch.lost) {
            (Some(msg), true) => Ok(Reading::AfterLoss(msg)),
            (Some(msg), false) => Ok(Reading::Message(msg)),
            (None, true) => Ok(Reading::Lost(messages_lost())),
            (None, false) => {
                drop(waiting);
                Ok(nothing_yet(wait))
            }
        }
    }

    fn message(&self, raw: &Raw, now: Timestamp) -> Result<Message> {
        let id = if raw.extended {
            id::extended(raw.id & 0x1FFF_FFFF)?
        } else {
            #[allow(clippy::cast_possible_truncation)] // masked
            id::standard((raw.id & 0x7FF) as u16)?
        };
        let time = lock(&self.clock).time(raw.ticks.into(), now);
        let direction = if raw.own {
            Direction::Tx
        } else {
            Direction::Rx
        };
        Ok(Message::new(DataFrame::new(id, &raw.data)?.into(), time)
            .with_channel(self.channel.as_str())
            .with_direction(direction))
    }

    /// Adds a sent frame, for adapters that don't report them.
    fn echo(&self, frame: &Frame) {
        let msg = Message::now(frame.clone())
            .with_channel(self.channel.as_str())
            .with_direction(Direction::Tx);
        lock(&self.waiting).push_back(msg);
    }
}

/// The identifier, whether it is an extended one, and the data of a frame to send.
fn parts(frame: &Frame) -> Result<(u32, bool, &[u8])> {
    match (frame, frame.id()) {
        (Frame::Data(f), Some(id)) => Ok((id.as_raw(), id.is_extended(), f.data())),
        _ => Err(Error::new(
            ErrorKind::InvalidInput,
            "pass-thru adapters send classic data frames only",
        )),
    }
}

/// The options that both have: whether to use a bridge, and which. Refuses what neither can.
fn common_options(config: &BusConfig, options: &mut Options<'_>) -> Result<Option<PathBuf>> {
    let refuse = |what: &str| {
        let message = format!("pass-thru adapters have no {what}");
        Err(Error::new(ErrorKind::InvalidInput, message))
    };
    if config.is_fd() {
        return refuse("CAN FD");
    }
    if config.timing.is_some() {
        return refuse("bit timing setting; give a bitrate");
    }
    if options.bool("listen_only")?.unwrap_or(false) {
        return refuse("listen-only mode");
    }
    Ok(options.string("bridge").map(PathBuf::from))
}
