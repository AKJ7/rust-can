//! [`TimeOfDay`]: how CANopen counts time.

use core::time::Duration;

const MILLIS_PER_DAY: u32 = 86_400_000;
/// From 1970 to 1984.
const EPOCH_DAYS: u64 = 5113;

/// A time as the TIME message has it, in milliseconds.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Default)]
pub struct TimeOfDay {
    /// Days since 1984-01-01.
    pub days: u16,
    /// Milliseconds since midnight.
    pub millis: u32,
}

impl TimeOfDay {
    /// From the time since 1970, as a `SystemTime` has it. `None` before 1984 and after 2163.
    #[allow(clippy::cast_possible_truncation)] // less than a day
    pub fn from_unix(time: Duration) -> Option<Self> {
        let days = (time.as_secs() / 86_400).checked_sub(EPOCH_DAYS)?;
        Some(Self {
            days: u16::try_from(days).ok()?,
            millis: (time.as_millis() % u128::from(MILLIS_PER_DAY)) as u32,
        })
    }

    /// The time since 1970.
    pub fn to_unix(self) -> Duration {
        let days = u64::from(self.days) + EPOCH_DAYS;
        Duration::from_secs(days * 86_400) + Duration::from_millis(self.millis.into())
    }

    pub(crate) fn from_bytes(data: &[u8]) -> Option<Self> {
        let (millis, days) = data.split_first_chunk()?;
        Some(Self {
            // The upper four bits are reserved.
            millis: u32::from_le_bytes(*millis) & 0x0FFF_FFFF,
            days: u16::from_le_bytes(days.try_into().ok()?),
        })
    }

    pub(crate) fn to_bytes(self) -> [u8; 6] {
        let mut data = [0; 6];
        data[..4].copy_from_slice(&(self.millis & 0x0FFF_FFFF).to_le_bytes());
        data[4..].copy_from_slice(&self.days.to_le_bytes());
        data
    }
}
