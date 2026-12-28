//! [`DeviceClock`]: turns an adapter's own times into those of the computer.

use crate::{Timestamp, TimestampSource};

/// Up to here, a difference to the computer's clock is taken for delays on the way. The
/// adapter's clock is followed until it is off by more, as when the adapter restarts.
const MAX_OFFSET: i128 = 1_000_000_000;

/// A counter of an adapter, which starts at any time and starts again when it is full.
#[derive(Debug, Clone)]
pub(super) struct DeviceClock {
    nanos_per_tick: u64,
    /// How long until it starts again, in nanoseconds.
    wraps_after: i128,
    /// The computer's time and the adapter's when they were last put together.
    start: Option<(u64, i128)>,
    last: u64,
}

impl DeviceClock {
    pub(super) fn new(nanos_per_tick: u64, ticks: u64) -> Self {
        Self {
            nanos_per_tick,
            wraps_after: i128::from(nanos_per_tick) * i128::from(ticks),
            start: None,
            last: 0,
        }
    }

    /// The time of a message that arrived `now`. Never earlier than the one before.
    pub(super) fn time(&mut self, ticks: u64, now: Timestamp) -> Timestamp {
        let now = now.as_nanos();
        let device = i128::from(ticks) * i128::from(self.nanos_per_tick);
        let (start, device_start) = *self.start.get_or_insert((now, device));
        // How far off it is, given that it started again an unknown number of times.
        let passed = i128::from(now) - i128::from(start);
        let half = self.wraps_after / 2;
        let off = (device - device_start - passed + half).rem_euclid(self.wraps_after) - half;
        let nanos = if off.abs() > MAX_OFFSET.min(half) {
            self.start = Some((now, device));
            now
        } else {
            u64::try_from(i128::from(now) + off).unwrap_or(now)
        };
        self.last = self.last.max(nanos);
        Timestamp::from_nanos(self.last, TimestampSource::Hardware)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MS: u64 = 1_000_000;
    const START: u64 = 1_700_000_000_000 * MS;

    fn at(ms: u64) -> Timestamp {
        Timestamp::from_nanos(START + ms * MS, TimestampSource::Software)
    }

    #[test]
    fn follows_the_device() {
        // Milliseconds, which start again after a minute.
        let mut clock = DeviceClock::new(MS, 60_000);
        let mut time = |ticks, now| (clock.time(ticks, at(now)).as_nanos() - START) / MS;
        assert_eq!(time(59_000, 0), 0);
        // Delays on the way don't show.
        assert_eq!(time(59_100, 130), 100);
        assert_eq!(time(59_200, 201), 200);
        // It started again, once or often.
        assert_eq!(time(500, 1_510), 1_500);
        assert_eq!(time(501, 601_500), 601_501);
        // The adapter was restarted.
        assert_eq!(time(30_000, 602_000), 602_000);
        assert_eq!(time(30_010, 602_020), 602_010);
        // Never backwards.
        assert_eq!(time(30_000, 602_020), 602_010);
    }
}
