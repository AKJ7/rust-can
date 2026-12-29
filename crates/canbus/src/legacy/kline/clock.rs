//! The time that the drivers go by. Tests have one of their own, as the computer they run on
//! may be too busy to keep the times of a K-Line.

use std::time::{Duration, Instant};

pub(super) use source::{now, sleep};

pub(super) fn since(time: Instant) -> Duration {
    now().saturating_duration_since(time)
}

#[cfg(not(test))]
mod source {
    pub(crate) use std::thread::sleep;
    use std::time::Instant;

    pub(crate) fn now() -> Instant {
        Instant::now()
    }
}

/// Each thread has its own time, which stands still unless it sleeps. So whatever else it
/// does takes no time.
#[cfg(test)]
mod source {
    use std::cell::Cell;
    use std::time::{Duration, Instant};

    thread_local! {
        static NOW: Cell<Instant> = Cell::new(Instant::now());
    }

    pub(crate) fn now() -> Instant {
        NOW.get()
    }

    pub(crate) fn sleep(time: Duration) {
        NOW.set(NOW.get() + time);
    }
}
