//! TP 2.0: the transport protocol of the VW group on CAN, in vehicles of about 2000 to 2011.
//!
//! Before a tester can ask a module, it opens a channel to it by the module's address, such as
//! `01` for the engine. The module says which identifiers the channel has. Then both send
//! messages of up to 65535 bytes, which the other side confirms, usually
//! [KWP2000](crate::kwp).
//!
//! - [`Tp20`] runs a channel on a bus, for a [`KwpClient`](crate::kwp::KwpClient) or anything
//!   else that takes a [`Transport`](crate::Transport).
//! - [`Channel`] is the protocol alone, without a bus, a clock or threads.
//! - `Tp20Decoder` reads what others send, with the feature `decode`.
//!
//! # Sources
//!
//! There is no public specification. This follows the description at <https://jazdw.net/tp20>,
//! which its author worked out from recorded traffic, and `CANExplorer`, which was written from
//! it. The description doesn't say these things, so they are guesses:
//!
//! - what `D6` to `D8` mean, with which a module refuses a channel,
//! - how long a channel stays open without a message: it is tested after a second,
//! - what happens when a packet is lost: the message is given up, unless the module repeats
//!   the last packet, which is confirmed again.
//!
//! None of it has been tried on a real vehicle.

mod channel;
#[cfg(feature = "decode")]
mod decode;
mod packet;
#[cfg(feature = "std")]
mod socket;

use alloc::format;
use core::fmt;
use core::time::Duration;

use canbus_core::{Error, ErrorKind};

pub use channel::{Channel, Event};
#[cfg(feature = "decode")]
pub use decode::Tp20Decoder;
#[cfg(feature = "std")]
pub use socket::Tp20;

use crate::error::UdsError;

/// The identifier that testers ask for channels on. Modules answer on this plus their address.
pub const SETUP_ID: u16 = 0x200;
const SETUP: u8 = 0xC0;
const ACCEPTED: u8 = 0xD0;
const REFUSED: core::ops::RangeInclusive<u8> = 0xD6..=0xD8;

/// Settings of a channel.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Config {
    /// The identifier that the module is asked to send on: `300` by default. Several testers on
    /// a bus need different ones.
    pub receive_id: u16,
    /// What the channel is for: `01` by default, which is KWP2000.
    pub application: u8,
    /// How many packets the other side may send before a confirmation: 15 by default.
    pub block_size: u8,
    /// How long this side may take for a confirmation (T1): 100 ms by default.
    pub t1: Duration,
    /// The pause between two packets (T3): 5 ms by default. The other side can ask for a longer
    /// one.
    pub t3: Duration,
    /// How long to wait for the other side: 1 s by default.
    pub timeout: Duration,
    /// After how much silence to test the channel, so that it stays open: 1 s by default. Zero
    /// turns that off.
    pub keep_alive: Duration,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            receive_id: 0x300,
            application: 1,
            block_size: 15,
            t1: Duration::from_millis(100),
            t3: Duration::from_millis(5),
            timeout: Duration::from_secs(1),
            keep_alive: Duration::from_secs(1),
        }
    }
}

impl Config {
    /// With [`Config::receive_id`].
    #[must_use]
    pub const fn with_receive_id(mut self, id: u16) -> Self {
        self.receive_id = id;
        self
    }

    /// With [`Config::application`].
    #[must_use]
    pub const fn with_application(mut self, application: u8) -> Self {
        self.application = application;
        self
    }

    /// With [`Config::block_size`].
    #[must_use]
    pub const fn with_block_size(mut self, packets: u8) -> Self {
        self.block_size = packets;
        self
    }

    /// With [`Config::t1`] and [`Config::t3`].
    #[must_use]
    pub const fn with_times(mut self, t1: Duration, t3: Duration) -> Self {
        self.t1 = t1;
        self.t3 = t3;
        self
    }

    /// With [`Config::timeout`].
    #[must_use]
    pub const fn with_timeout(mut self, timeout: Duration) -> Self {
        self.timeout = timeout;
        self
    }

    /// With [`Config::keep_alive`].
    #[must_use]
    pub const fn with_keep_alive(mut self, keep_alive: Duration) -> Self {
        self.keep_alive = keep_alive;
        self
    }
}

/// What can go wrong with a channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Tp20Error {
    /// No module has this address.
    NoAnswer(u8),
    /// The module refused the channel. What the code means is not known.
    Refused(u8),
    /// The module's answer has no usable identifiers.
    NoIdentifiers,
    /// The other side closed the channel.
    Disconnected,
    /// The other side is gone.
    Lost,
    /// A message wasn't confirmed in time.
    NotConfirmed,
    /// A packet of a received message is missing.
    PacketLost,
    /// Messages have 1 to 65535 bytes.
    Length(usize),
    /// Another message is still being sent.
    Busy,
    /// The configuration has an identifier with more than 11 bits, or a block size of 0.
    Config,
}

impl fmt::Display for Tp20Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NoAnswer(module) => write!(f, "no module {module:02X} answered"),
            Self::Refused(code) => write!(f, "the module refused the channel: {code:02X}"),
            Self::NoIdentifiers => f.write_str("the module gave no usable identifiers"),
            Self::Disconnected => f.write_str("the other side closed the channel"),
            Self::Lost => f.write_str("the other side stopped answering"),
            Self::NotConfirmed => f.write_str("the message wasn't confirmed in time"),
            Self::PacketLost => f.write_str("a part of a message was lost"),
            Self::Length(len) => write!(f, "a message has 1 to 65535 bytes, not {len}"),
            Self::Busy => f.write_str("another message is still being sent"),
            Self::Config => f.write_str("the identifier or the block size is invalid"),
        }
    }
}

impl core::error::Error for Tp20Error {}

impl From<Tp20Error> for Error {
    fn from(e: Tp20Error) -> Self {
        let kind = match e {
            Tp20Error::NoAnswer(_) | Tp20Error::NotConfirmed => ErrorKind::Timeout,
            Tp20Error::Disconnected | Tp20Error::Lost => ErrorKind::Closed,
            Tp20Error::Length(_) | Tp20Error::Config => ErrorKind::InvalidInput,
            _ => ErrorKind::Operation,
        };
        Self::new(kind, format!("TP 2.0: {e}")).with_source(e)
    }
}

impl From<Tp20Error> for UdsError {
    fn from(e: Tp20Error) -> Self {
        Self::Transport(e.into())
    }
}

/// A time as a byte: its upper two bits are a unit, the others how many.
fn encode_time(time: Duration) -> u8 {
    for (index, unit) in (0..).zip([100_u128, 1_000, 10_000, 100_000]) {
        // Rounded up, so that a pause is never too short.
        let count = time.as_micros().div_ceil(unit);
        if let Ok(count @ 0..=0x3F) = u8::try_from(count) {
            return index << 6 | count;
        }
    }
    // The longest: 6.3 s.
    0xFF
}

fn decode_time(byte: u8) -> Duration {
    let unit = [100, 1_000, 10_000, 100_000][usize::from(byte >> 6)];
    Duration::from_micros(unit * u64::from(byte & 0x3F))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn times() {
        let ms = Duration::from_millis;
        // Those of the description.
        assert_eq!((decode_time(0x8A), decode_time(0x32)), (ms(100), ms(5)));
        for byte in 0..=u8::MAX {
            let time = decode_time(byte);
            assert_eq!(decode_time(encode_time(time)), time);
        }
        assert_eq!(decode_time(encode_time(Duration::from_micros(6350))), ms(7));
        assert_eq!(encode_time(ms(60_000)), 0xFF);
    }
}
