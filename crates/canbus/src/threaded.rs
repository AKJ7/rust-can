//! [`Threaded`]: any blocking [`Bus`] as an [`AsyncBus`].

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use tokio::sync::mpsc;
use tokio::task::spawn_blocking;

use crate::{
    AsyncBus, Bus, BusConfig, BusInfo, BusState, BusStats, CyclicTask, DynAsyncBus, Error,
    ErrorKind, Filter, Frame, Message, Result, SoftwareFilters,
};

/// How long a blocking call lasts before it looks whether it is still wanted.
const POLL: Duration = Duration::from_millis(50);
/// Messages read ahead of the program. When full, they wait in the driver.
const READ_AHEAD: usize = 1024;
/// How long closing waits for a cancelled send to let go of the bus.
const CLOSE_TIMEOUT: Duration = Duration::from_secs(2);

/// Makes any blocking bus async: a thread receives, and each send runs on tokio's
/// blocking thread pool.
///
/// Sends that are awaited one after another keep their order; sends in flight at the
/// same time may not. An error from receiving is returned once and receiving goes on,
/// as with the blocking bus, unless it is [`ErrorKind::Closed`].
///
/// Sending and closing need a tokio runtime. Dropping this without
/// [`AsyncBus::close`] closes the bus a moment later, once the thread has noticed.
#[derive(Debug)]
pub struct Threaded<B> {
    bus: Arc<B>,
    /// Applied again to what was read ahead before the filters changed.
    filters: SoftwareFilters,
    messages: tokio::sync::Mutex<mpsc::Receiver<Result<Message>>>,
    stop: Arc<AtomicBool>,
    /// Taken by `close`.
    thread: Mutex<Option<JoinHandle<()>>>,
}

impl<B: Bus + 'static> Threaded<B> {
    /// Wraps a bus and starts receiving from it.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Initialization`] if the thread can't be started.
    pub fn new(bus: B) -> Result<Self> {
        let bus = Arc::new(bus);
        let stop = Arc::new(AtomicBool::new(false));
        let (tx, rx) = mpsc::channel(READ_AHEAD);
        let thread = thread::Builder::new()
            .name(format!("canbus-{}", bus.info().interface))
            .spawn({
                let (bus, stop) = (Arc::clone(&bus), Arc::clone(&stop));
                move || receive(&*bus, &stop, &tx)
            })
            .map_err(|e| {
                Error::new(
                    ErrorKind::Initialization,
                    "can't start the receiving thread",
                )
                .with_source(e)
            })?;
        Ok(Self {
            bus,
            filters: SoftwareFilters::new(),
            messages: tokio::sync::Mutex::new(rx),
            stop,
            thread: Mutex::new(Some(thread)),
        })
    }
}

fn receive(bus: &impl Bus, stop: &AtomicBool, messages: &mpsc::Sender<Result<Message>>) {
    while !stop.load(Ordering::Relaxed) {
        let item = match bus.recv(Some(POLL)) {
            Ok(None) => continue,
            Ok(Some(msg)) => Ok(msg),
            Err(e) => Err(e),
        };
        let error = item.as_ref().err().map(Error::kind);
        if messages.blocking_send(item).is_err() || error == Some(ErrorKind::Closed) {
            return;
        }
        if error.is_some() {
            // Don't spin on a driver that keeps failing.
            thread::sleep(POLL);
        }
    }
}

impl<B> Drop for Threaded<B> {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

/// Sets a flag when dropped, to tell a blocking task that nobody waits for it.
struct CancelOnDrop(Arc<AtomicBool>);

impl Drop for CancelOnDrop {
    fn drop(&mut self) {
        self.0.store(true, Ordering::Relaxed);
    }
}

/// Runs blocking code, passing on its panics.
pub(crate) async fn blocking<T: Send + 'static>(
    f: impl FnOnce() -> Result<T> + Send + 'static,
) -> Result<T> {
    match spawn_blocking(f).await {
        Ok(result) => result,
        Err(e) if e.is_panic() => std::panic::resume_unwind(e.into_panic()),
        Err(e) => Err(
            Error::new(ErrorKind::Operation, "the tokio runtime is shutting down").with_source(e),
        ),
    }
}

impl<B: Bus + 'static> AsyncBus for Threaded<B> {
    fn info(&self) -> &BusInfo {
        self.bus.info()
    }

    async fn send(&self, frame: &Frame) -> Result<()> {
        let (bus, frame) = (Arc::clone(&self.bus), frame.clone());
        let cancelled = Arc::new(AtomicBool::new(false));
        let _guard = CancelOnDrop(Arc::clone(&cancelled));
        blocking(move || {
            loop {
                match bus.send(&frame, Some(POLL)) {
                    // Still no room in the queue.
                    Err(e)
                        if e.kind() == ErrorKind::Timeout && !cancelled.load(Ordering::Relaxed) => {
                    }
                    result => return result,
                }
            }
        })
        .await
    }

    async fn recv(&self) -> Result<Message> {
        // Both waits can be cancelled without losing a message.
        let mut messages = self.messages.lock().await;
        loop {
            match messages.recv().await {
                Some(Ok(msg)) if !self.filters.matches(&msg.frame) => {}
                Some(item) => return item,
                None => return Err(Error::new(ErrorKind::Closed, "the bus has closed")),
            }
        }
    }

    fn stats(&self) -> Result<BusStats> {
        self.bus.stats()
    }

    fn set_filters(&self, filters: &[Filter]) -> Result<()> {
        self.bus.set_filters(filters)?;
        self.filters.set(filters, false);
        Ok(())
    }

    fn state(&self) -> Result<BusState> {
        self.bus.state()
    }

    fn set_state(&self, state: BusState) -> Result<()> {
        self.bus.set_state(state)
    }

    fn flush_tx(&self) -> Result<()> {
        self.bus.flush_tx()
    }

    fn send_periodic(
        &self,
        frames: &[Frame],
        period: Duration,
        duration: Option<Duration>,
    ) -> Result<Option<Box<dyn CyclicTask>>> {
        self.bus.send_periodic(frames, period, duration)
    }

    async fn close(self) -> Result<()> {
        let mut bus = Arc::clone(&self.bus);
        let thread = self
            .thread
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .take();
        // Stops the thread, also if it waits for room in the channel.
        drop(self);
        blocking(move || {
            if thread.is_some_and(|t| t.join().is_err()) {
                log::error!("the receiving thread panicked");
            }
            // A cancelled send may hold the bus for one more poll.
            let deadline = Instant::now() + CLOSE_TIMEOUT;
            loop {
                match Arc::try_unwrap(bus) {
                    Ok(bus) => return Box::new(bus).close(),
                    Err(shared) => bus = shared,
                }
                if Instant::now() >= deadline {
                    return Err(Error::new(
                        ErrorKind::Operation,
                        "a send is still using the bus; it closes when that returns",
                    ));
                }
                thread::sleep(Duration::from_millis(5));
            }
        })
        .await
    }
}

/// Opens a bus for async use. Must be called in a tokio runtime with I/O and time enabled.
///
/// `SocketCAN` uses the runtime directly; the other backends go through [`Threaded`].
///
/// ```
/// use canbus::{AsyncBus, BusConfig, DataFrame, id};
///
/// # #[cfg(feature = "virtual")]
/// # tokio::runtime::Runtime::new().unwrap().block_on(async {
/// let a = canbus::open_async(BusConfig::virtual_("async-example")).await?;
/// let b = canbus::open_async(BusConfig::virtual_("async-example")).await?;
/// let frame = DataFrame::new(id::standard(0x123)?, &[1, 2])?.into();
/// a.send(&frame).await?;
/// assert_eq!(b.recv().await?.frame, frame);
/// # Ok::<(), canbus::Error>(())
/// # }).unwrap();
/// ```
///
/// # Errors
///
/// Those of [`open`](crate::open).
pub async fn open_async(config: BusConfig) -> Result<Box<dyn DynAsyncBus>> {
    blocking(move || {
        if let Some(bus) = crate::registry::open_native_async(&config) {
            return bus;
        }
        Ok(Box::new(Threaded::new(config.open()?)?) as Box<dyn DynAsyncBus>)
    })
    .await
}
