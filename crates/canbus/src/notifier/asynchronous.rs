//! The notifier for async buses.

use std::fmt;
use std::sync::Arc;

use tokio::task::JoinHandle;

use super::{BATCH, CHECK_LOSSES, Dispatcher, Listeners, Losses, POLL, Worker, finish};
use crate::threaded::blocking;
use crate::{DynAsyncBus, Listener, Result};

/// Receives from async buses, with a task for each, and passes every message to
/// listeners. The async counterpart of [`Notifier`](crate::Notifier), with the same rules.
///
/// ```
/// use canbus::{AsyncBus, AsyncNotifier, BufferedReader, BusConfig, DataFrame, id};
///
/// # #[cfg(feature = "virtual")]
/// # tokio::runtime::Runtime::new().unwrap().block_on(async {
/// let bus = canbus::open_async(BusConfig::virtual_("async-notifier")).await?;
/// let other = canbus::open_async(BusConfig::virtual_("async-notifier")).await?;
///
/// let reader = BufferedReader::new();
/// let notifier = AsyncNotifier::new([bus]).with_inline(reader.clone()).start()?;
///
/// let frame = DataFrame::new(id::standard(0x123)?, &[1, 2])?.into();
/// other.send(&frame).await?;
/// assert_eq!(reader.recv_async().await.unwrap().frame, frame);
/// notifier.stop().await?;
/// # Ok::<(), canbus::Error>(())
/// # }).unwrap();
/// ```
pub struct AsyncNotifier {
    buses: Vec<Arc<dyn DynAsyncBus>>,
    listeners: Listeners,
}

impl fmt::Debug for AsyncNotifier {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("AsyncNotifier")
            .field("buses", &self.buses.len())
            .field("listeners", &self.listeners.list.len())
            .finish()
    }
}

impl AsyncNotifier {
    /// A notifier for some buses: `Arc<dyn DynAsyncBus>`, to keep sending on them, or the
    /// boxes that [`open_async`](crate::open_async) returns.
    pub fn new<B: Into<Arc<dyn DynAsyncBus>>>(buses: impl IntoIterator<Item = B>) -> Self {
        Self {
            buses: buses.into_iter().map(Into::into).collect(),
            listeners: Listeners::new(),
        }
    }

    /// Adds a listener that runs on a thread of its own, so it may be slow or block. See
    /// [`Notifier::with`](crate::Notifier::with).
    #[must_use]
    pub fn with(mut self, listener: impl Listener + 'static) -> Self {
        self.listeners.add(listener, false);
        self
    }

    /// Adds a listener that the tasks call directly, so it must not block. See
    /// [`Notifier::with_inline`](crate::Notifier::with_inline).
    #[must_use]
    pub fn with_inline(mut self, listener: impl Listener + 'static) -> Self {
        self.listeners.add(listener, true);
        self
    }

    /// How many messages may wait for each listener added by [`AsyncNotifier::with`]:
    /// 16384 unless set, and at least 1.
    #[must_use]
    pub fn queue_size(mut self, messages: usize) -> Self {
        self.listeners.queue_size = messages.max(1);
        self
    }

    /// Starts receiving. Must be called in a tokio runtime with time enabled.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Initialization`](crate::ErrorKind::Initialization) if a listener's
    /// thread can't be started.
    pub fn start(self) -> Result<RunningAsyncNotifier> {
        let infos = self.buses.iter().map(|b| b.dyn_info().clone()).collect();
        let (dispatcher, workers) = self.listeners.start(infos)?;
        let dispatcher = Arc::new(dispatcher);
        let start = |(index, bus): (usize, Arc<dyn DynAsyncBus>)| {
            let losses = Losses::new(bus.dyn_stats());
            tokio::spawn(receive(bus, index, Arc::clone(&dispatcher), losses))
        };
        Ok(RunningAsyncNotifier {
            tasks: self.buses.into_iter().enumerate().map(start).collect(),
            dispatcher: Some(dispatcher),
            workers,
        })
    }
}

async fn receive(
    bus: Arc<dyn DynAsyncBus>,
    index: usize,
    dispatcher: Arc<Dispatcher>,
    mut losses: Losses,
) {
    let mut failing = false;
    let mut messages = Vec::new();
    loop {
        // Stopping cancels the task in one of the two awaits, and receiving waits for nothing
        // once it has a message, so none is lost.
        let received = tokio::time::timeout(CHECK_LOSSES, bus.dyn_recv_batch(&mut messages, BATCH));
        let result = received.await;
        for msg in messages.drain(..) {
            failing = false;
            dispatcher.message(index, msg);
        }
        if let Ok(Err(e)) = result {
            if dispatcher.error(index, e, &mut failing) {
                return;
            }
            tokio::time::sleep(POLL).await;
        }
        if losses.due() {
            losses.report(index, bus.dyn_stats(), &dispatcher);
        }
    }
}

/// A started [`AsyncNotifier`]. Dropping it stops it too, but doesn't wait for the
/// listeners that have their own thread, and only logs errors.
#[derive(Debug)]
#[must_use = "dropping it stops the notifier"]
pub struct RunningAsyncNotifier {
    tasks: Vec<JoinHandle<()>>,
    /// `None` once stopped.
    dispatcher: Option<Arc<Dispatcher>>,
    workers: Vec<Worker>,
}

impl RunningAsyncNotifier {
    /// How many buses are still open: those that did not report
    /// [`ErrorKind::Closed`](crate::ErrorKind::Closed).
    pub fn open_buses(&self) -> usize {
        self.dispatcher.as_ref().map_or(0, |d| d.open_buses())
    }

    /// How many messages listeners missed because they were too slow, in total.
    pub fn missed(&self) -> u64 {
        self.dispatcher.as_ref().map_or(0, |d| d.missed())
    }

    /// Stops receiving, waits until the listeners have handled what was received, and
    /// calls [`Listener::stop`] on each.
    ///
    /// # Errors
    ///
    /// Those of [`RunningNotifier::stop`](crate::RunningNotifier::stop).
    pub async fn stop(mut self) -> Result<()> {
        for task in &self.tasks {
            task.abort();
        }
        for task in &mut self.tasks {
            if task.await.is_err_and(|e| e.is_panic()) {
                log::error!("a receiving task panicked");
            }
        }
        // The tasks held the other references, so this ends the listeners' queues.
        let inline = self.dispatcher.take().map(|d| d.stop_inline());
        let workers = std::mem::take(&mut self.workers);
        blocking(move || finish(inline.unwrap_or_default(), workers)).await
    }
}

impl Drop for RunningAsyncNotifier {
    fn drop(&mut self) {
        for task in &self.tasks {
            task.abort();
        }
        if let Some(dispatcher) = self.dispatcher.take() {
            for result in dispatcher.stop_inline() {
                if let Err(e) = result {
                    log::error!("stopping a listener: {e}");
                }
            }
        }
    }
}
