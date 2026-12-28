//! [`Pacer`]: when to send each message of a log, to replay it.

use std::time::{Duration, Instant};

use canbus_core::Timestamp;

/// Works out when each message of a log is due, to replay it as it was recorded or faster
/// or slower. python-can's `MessageSync` does the same.
///
/// ```no_run
/// # let bus = canbus::open(canbus::BusConfig::virtual_("replay"))?;
/// let mut pacer = canbus_io::Pacer::new().speed(2.0);
/// for msg in canbus_io::read("drive.blf")? {
///     let msg = msg?;
///     let due = pacer.due(msg.timestamp);
///     std::thread::sleep(due.saturating_duration_since(std::time::Instant::now()));
///     bus.send(&msg.frame, None)?;
/// }
/// # Ok::<(), canbus_core::Error>(())
/// ```
#[derive(Debug, Clone)]
pub struct Pacer {
    speed: f64,
    max_wait: Option<Duration>,
    fixed: Option<Duration>,
    /// When the last message was due, and its time in the log.
    last: Option<(Instant, Timestamp)>,
}

impl Default for Pacer {
    fn default() -> Self {
        Self::new()
    }
}

impl Pacer {
    /// Replays with the recorded times.
    pub fn new() -> Self {
        Self {
            speed: 1.0,
            max_wait: None,
            fixed: None,
            last: None,
        }
    }

    /// How many times faster than recorded. Below 1 is slower. Values that make no sense,
    /// such as 0, count as 1.
    #[must_use]
    pub fn speed(mut self, factor: f64) -> Self {
        let valid = factor.is_finite() && factor > 0.0;
        self.speed = if valid { factor } else { 1.0 };
        self
    }

    /// Shortens longer pauses to this.
    #[must_use]
    pub fn max_wait(mut self, wait: Duration) -> Self {
        self.max_wait = Some(wait);
        self
    }

    /// Ignores the recorded times, and waits this long between messages.
    #[must_use]
    pub fn fixed_gap(mut self, gap: Duration) -> Self {
        self.fixed = Some(gap);
        self
    }

    /// When the next message is due, given its time in the log. The first one is due now.
    /// One that is recorded as earlier than the one before is due with it.
    ///
    /// If sending falls behind, the due times don't wait for it, so it catches up.
    pub fn due(&mut self, time: Timestamp) -> Instant {
        let Some((last, last_time)) = self.last else {
            let now = Instant::now();
            self.last = Some((now, time));
            return now;
        };
        let wait = self.fixed.unwrap_or_else(|| {
            let recorded = time.duration_since(last_time).unwrap_or_default();
            // Too long to represent is as good as forever.
            let wait = Duration::try_from_secs_f64(recorded.as_secs_f64() / self.speed)
                .unwrap_or(Duration::MAX);
            self.max_wait.map_or(wait, |max| wait.min(max))
        });
        let due = last
            .checked_add(wait)
            .unwrap_or_else(|| last + Duration::from_secs(86_400 * 365));
        self.last = Some((due, time.max(last_time)));
        due
    }
}

#[cfg(test)]
mod tests {
    use canbus_core::TimestampSource;

    use super::*;

    /// The time between messages, in milliseconds.
    fn waits(mut pacer: Pacer, times: &[u64]) -> Vec<u128> {
        let due: Vec<Instant> = times
            .iter()
            .map(|ms| {
                pacer.due(Timestamp::from_nanos(
                    ms * 1_000_000,
                    TimestampSource::Unknown,
                ))
            })
            .collect();
        due.windows(2)
            .map(|pair| (pair[1] - pair[0]).as_millis())
            .collect()
    }

    #[test]
    fn times_are_kept() {
        let times = [5000, 5010, 5010, 5000, 5030, 9_000_000];
        let new = Pacer::new;
        assert_eq!(waits(new(), &times), [10, 0, 0, 20, 8_994_970]);
        assert_eq!(waits(new().speed(2.0), &times), [5, 0, 0, 10, 4_497_485]);
        assert_eq!(waits(new().speed(0.5), &times[..2]), [20]);
        assert_eq!(waits(new().speed(0.0), &times[..2]), [10]);
        let second = Duration::from_secs(1);
        assert_eq!(waits(new().max_wait(second), &times), [10, 0, 0, 20, 1000]);
        let gap = Duration::from_millis(3);
        assert_eq!(waits(new().fixed_gap(gap), &times), [3; 5]);
        // Nothing overflows.
        assert_eq!(
            waits(new().speed(1e-300), &[0, u64::MAX / 1_000_000]).len(),
            1
        );
    }
}
