//! [`SharedBus`]: a bus that a Python object, its periodic tasks and protocols use together,
//! and that can be closed while they do.

use std::sync::{Arc, Mutex, PoisonError};
use std::thread;
use std::time::{Duration, Instant};

use canbus::{
    Bus, BusInfo, BusState, BusStats, CyclicTask, Error, ErrorKind, Filter, Frame, Message, Result,
};

/// How long to wait at a time, before looking whether Ctrl-C was pressed or the bus was
/// closed.
pub(crate) const SLICE: Duration = Duration::from_millis(100);

/// An open bus. The box is in an `Arc`, as that can be taken apart again to close it.
type OpenBus = Arc<Box<dyn Bus>>;

/// A bus that can be closed while others have it. They get [`ErrorKind::Closed`] then.
#[derive(Clone)]
pub(crate) struct SharedBus {
    /// `None` once it is closed.
    open: Arc<Mutex<Option<OpenBus>>>,
    info: BusInfo,
}

impl SharedBus {
    pub(crate) fn new(bus: Box<dyn Bus>) -> Self {
        Self {
            info: bus.info().clone(),
            open: Arc::new(Mutex::new(Some(Arc::new(bus)))),
        }
    }

    /// The bus itself. It isn't closed as long as this is kept.
    pub(crate) fn get(&self) -> Result<OpenBus> {
        let bus = self.open.lock().unwrap_or_else(PoisonError::into_inner);
        bus.clone()
            .ok_or_else(|| Error::new(ErrorKind::Closed, "the bus is closed"))
    }

    /// Closes the bus, once other threads are done with it. Doing it again does nothing.
    pub(crate) fn close(&self) -> Result<()> {
        let bus = self
            .open
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .take();
        let Some(mut bus) = bus else {
            return Ok(());
        };
        // Threads that receive notice within a slice. One that sends may take longer, and
        // then closes the bus itself.
        let end = Instant::now() + 5 * SLICE;
        loop {
            match Arc::try_unwrap(bus) {
                Ok(bus) => return bus.close(),
                Err(_) if Instant::now() >= end => return Ok(()),
                Err(shared) => bus = shared,
            }
            thread::sleep(Duration::from_millis(1));
        }
    }

    /// Waits in slices, so that the bus can be closed meanwhile. `take` gets something from
    /// it, or `None` if there was nothing in time.
    fn wait<T>(
        &self,
        timeout: Option<Duration>,
        mut take: impl FnMut(&dyn Bus, Duration) -> Result<Option<T>>,
    ) -> Result<Option<T>> {
        let end = timeout.and_then(|timeout| Instant::now().checked_add(timeout));
        loop {
            let left = end.map(|end| end.saturating_duration_since(Instant::now()));
            let slice = left.map_or(SLICE, |left| left.min(SLICE));
            let bus = self.get()?;
            if let Some(found) = take(&**bus, slice)? {
                return Ok(Some(found));
            }
            if left.is_some_and(|left| left <= SLICE) {
                return Ok(None);
            }
        }
    }
}

impl Bus for SharedBus {
    fn info(&self) -> &BusInfo {
        &self.info
    }

    fn send(&self, frame: &Frame, timeout: Option<Duration>) -> Result<()> {
        self.get()?.send(frame, timeout)
    }

    fn recv(&self, timeout: Option<Duration>) -> Result<Option<Message>> {
        self.wait(timeout, |bus, slice| bus.recv(Some(slice)))
    }

    fn recv_batch(
        &self,
        messages: &mut Vec<Message>,
        max: usize,
        timeout: Option<Duration>,
    ) -> Result<usize> {
        if max == 0 {
            return Ok(0);
        }
        let count = self.wait(timeout, |bus, slice| {
            let count = bus.recv_batch(messages, max, Some(slice))?;
            Ok((count > 0).then_some(count))
        })?;
        Ok(count.unwrap_or(0))
    }

    fn stats(&self) -> Result<BusStats> {
        self.get()?.stats()
    }

    fn set_filters(&self, filters: &[Filter]) -> Result<()> {
        self.get()?.set_filters(filters)
    }

    fn state(&self) -> Result<BusState> {
        self.get()?.state()
    }

    fn set_state(&self, state: BusState) -> Result<()> {
        self.get()?.set_state(state)
    }

    fn flush_tx(&self) -> Result<()> {
        self.get()?.flush_tx()
    }

    fn send_periodic(
        &self,
        frames: &[Frame],
        period: Duration,
        duration: Option<Duration>,
    ) -> Result<Option<Box<dyn CyclicTask>>> {
        self.get()?.send_periodic(frames, period, duration)
    }
}
