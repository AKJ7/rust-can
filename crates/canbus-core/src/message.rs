//! Messages: a frame together with what was observed about it.

use alloc::string::String;
use alloc::sync::Arc;
use core::fmt;
use core::time::Duration;

use crate::frame::Frame;

const NANOS_PER_SEC: u64 = 1_000_000_000;

/// Where a timestamp came from, which says how far it can be trusted.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Default)]
pub enum TimestampSource {
    /// Not known, for example when read from a log file.
    #[default]
    Unknown,
    /// Taken by this program when it received the frame from the driver.
    Software,
    /// Taken by the driver or operating system.
    Driver,
    /// Taken by the adapter's hardware.
    Hardware,
}

/// When a frame was seen, in nanoseconds since the Unix epoch.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Default)]
pub struct Timestamp {
    nanos: u64,
    source: TimestampSource,
}

impl Timestamp {
    /// The Unix epoch, from an unknown source.
    pub const ZERO: Self = Self::from_nanos(0, TimestampSource::Unknown);

    /// A timestamp from nanoseconds since the Unix epoch.
    pub const fn from_nanos(nanos: u64, source: TimestampSource) -> Self {
        Self { nanos, source }
    }

    /// A timestamp from seconds since the Unix epoch, as python-can and many log
    /// formats store them. Negative and non-finite values become 0.
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        clippy::cast_precision_loss
    )]
    pub fn from_secs_f64(secs: f64, source: TimestampSource) -> Self {
        // `as` saturates: negative and NaN become 0, too large becomes u64::MAX.
        let whole = secs as u64;
        let frac = ((secs - whole as f64) * 1e9 + 0.5) as u64;
        Self::from_nanos(
            whole.saturating_mul(NANOS_PER_SEC).saturating_add(frac),
            source,
        )
    }

    /// The current time, from the system clock.
    #[cfg(feature = "std")]
    pub fn now() -> Self {
        Self::from(std::time::SystemTime::now())
    }

    /// Nanoseconds since the Unix epoch.
    pub const fn as_nanos(&self) -> u64 {
        self.nanos
    }

    /// Seconds since the Unix epoch.
    #[allow(clippy::cast_precision_loss)]
    pub fn as_secs_f64(&self) -> f64 {
        (self.nanos / NANOS_PER_SEC) as f64 + (self.nanos % NANOS_PER_SEC) as f64 / 1e9
    }

    /// Where the timestamp came from.
    pub const fn source(&self) -> TimestampSource {
        self.source
    }

    /// The time from `earlier` to this timestamp, if `earlier` is not later.
    pub const fn duration_since(&self, earlier: Timestamp) -> Option<Duration> {
        match self.nanos.checked_sub(earlier.nanos) {
            Some(n) => Some(Duration::from_nanos(n)),
            None => None,
        }
    }
}

#[cfg(feature = "std")]
impl From<std::time::SystemTime> for Timestamp {
    /// A software timestamp. Times before the epoch become 0.
    fn from(t: std::time::SystemTime) -> Self {
        let nanos = t
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0, |d| u64::try_from(d.as_nanos()).unwrap_or(u64::MAX));
        Self::from_nanos(nanos, TimestampSource::Software)
    }
}

/// Which channel of an adapter a message belongs to.
///
/// This is how a received message names where it came from. It is not the channel
/// argument used to open a bus, which is backend-specific.
#[derive(Debug, Clone, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Channel {
    /// A numbered channel.
    Index(u32),
    /// A named channel, such as `can0`.
    Name(Arc<str>),
}

impl From<u32> for Channel {
    fn from(i: u32) -> Self {
        Self::Index(i)
    }
}

impl From<&str> for Channel {
    fn from(s: &str) -> Self {
        Self::Name(s.into())
    }
}

impl From<String> for Channel {
    fn from(s: String) -> Self {
        Self::Name(s.into())
    }
}

impl fmt::Display for Channel {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Index(i) => write!(f, "{i}"),
            Self::Name(s) => f.write_str(s),
        }
    }
}

/// Whether a message was received from another node or is this bus's own frame
/// echoed back.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum Direction {
    /// Sent by another node.
    #[default]
    Rx,
    /// Sent by this bus, and reported back because own messages were asked for.
    Tx,
}

/// A frame and what was observed about it.
///
/// Generic over the frame type, so other buses (LIN, K-Line) can use the same
/// envelope. For CAN it is [`Frame`].
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub struct Message<F = Frame> {
    /// The frame.
    pub frame: F,
    /// When it was seen.
    pub timestamp: Timestamp,
    /// Which channel it was seen on, when the bus has several or reports it.
    pub channel: Option<Channel>,
    /// Received from another node, or this bus's own frame.
    pub direction: Direction,
}

impl<F> Message<F> {
    /// A received message without a channel.
    pub fn new(frame: F, timestamp: Timestamp) -> Self {
        Self {
            frame,
            timestamp,
            channel: None,
            direction: Direction::Rx,
        }
    }

    /// A received message timestamped now.
    #[cfg(feature = "std")]
    pub fn now(frame: F) -> Self {
        Self::new(frame, Timestamp::now())
    }

    /// With the channel.
    #[must_use]
    pub fn with_channel(mut self, channel: impl Into<Channel>) -> Self {
        self.channel = Some(channel.into());
        self
    }

    /// With the direction.
    #[must_use]
    pub fn with_direction(mut self, direction: Direction) -> Self {
        self.direction = direction;
        self
    }

    /// The same message with its frame converted.
    pub fn map<G>(self, f: impl FnOnce(F) -> G) -> Message<G> {
        Message {
            frame: f(self.frame),
            timestamp: self.timestamp,
            channel: self.channel,
            direction: self.direction,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn seconds_round_trip() {
        let t = Timestamp::from_secs_f64(1_436_509_052.249_713, TimestampSource::Driver);
        // An f64 of this size resolves about 0.24 µs, as in python-can.
        assert!(t.as_nanos().abs_diff(1_436_509_052_249_713_000) < 1_000);
        assert!((t.as_secs_f64() - 1_436_509_052.249_713).abs() < 1e-6);
        assert_eq!(
            Timestamp::from_secs_f64(-1.0, TimestampSource::Unknown).as_nanos(),
            0
        );
        assert_eq!(
            Timestamp::from_secs_f64(f64::NAN, TimestampSource::Unknown).as_nanos(),
            0
        );
    }

    #[test]
    fn durations() {
        let a = Timestamp::from_nanos(1_000, TimestampSource::Hardware);
        let b = Timestamp::from_nanos(4_000, TimestampSource::Hardware);
        assert_eq!(b.duration_since(a), Some(Duration::from_nanos(3_000)));
        assert_eq!(a.duration_since(b), None);
    }

    #[cfg(feature = "std")]
    #[test]
    fn now_is_software() {
        let t = Timestamp::now();
        assert_eq!(t.source(), TimestampSource::Software);
        assert!(t.as_nanos() > 1_700_000_000 * NANOS_PER_SEC);
    }
}
