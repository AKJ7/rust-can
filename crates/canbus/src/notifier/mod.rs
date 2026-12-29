//! [`Notifier`]: receives from buses and passes every message to several [`Listener`]s.

mod reader;
mod redirect;

#[cfg(feature = "tokio")]
mod asynchronous;

use std::any::Any;
use std::fmt;
use std::panic::{self, AssertUnwindSafe};
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::mpsc::{self, Receiver, SyncSender, TrySendError};
use std::sync::{Arc, Mutex, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

#[cfg(feature = "tokio")]
pub use asynchronous::{AsyncNotifier, RunningAsyncNotifier};
pub use reader::BufferedReader;
pub use redirect::Redirect;

use crate::{Bus, BusInfo, BusStats, Channel, Error, ErrorKind, Listener, Message, Result, Source};

/// How long a receiving thread waits before it looks whether to stop.
const POLL: Duration = Duration::from_millis(50);
/// The most messages that are received at a time.
const BATCH: usize = 256;
/// How often to look whether the bus lost messages.
const CHECK_LOSSES: Duration = Duration::from_millis(200);
/// How many messages wait for a slow listener.
const DEFAULT_QUEUE_SIZE: usize = 16_384;

/// Receives from buses, with a thread for each, and passes every message to listeners.
///
/// ```
/// use std::sync::Arc;
/// use canbus::{Bus, BufferedReader, BusConfig, DataFrame, Message, Notifier, id};
///
/// # #[cfg(feature = "virtual")] {
/// let bus: Arc<dyn Bus> = canbus::open(BusConfig::virtual_("notifier-example"))?.into();
/// let other = canbus::open(BusConfig::virtual_("notifier-example"))?;
///
/// let reader = BufferedReader::new();
/// let notifier = Notifier::new([Arc::clone(&bus)])
///     .with_inline(reader.clone())
///     .with(|msg: &Message| println!("{:?}", msg.frame))
///     .start()?;
///
/// let frame = DataFrame::new(id::standard(0x123)?, &[1, 2])?.into();
/// other.send(&frame, None)?;
/// assert_eq!(reader.recv(None).unwrap().frame, frame);
/// notifier.stop()?;
/// # }
/// # Ok::<(), canbus::Error>(())
/// ```
///
/// - **Order:** each listener gets the messages of one bus in the order they arrived.
/// - **Which bus:** a message without a channel gets the one its bus was opened with, and
///   [`Listener::on_message_from`] is told the bus itself.
/// - **Errors** from receiving go to [`Listener::on_error_from`]. Receiving goes on after
///   them, unless the bus is [`ErrorKind::Closed`], which leaves the other buses running.
/// - **Lost messages:** if [`Bus::stats`] says that the system dropped some, because the
///   computer or an inline listener was too slow, [`Listener::on_error_from`] tells how many.
/// - **A listener that panics** isn't called again. The others are not affected, and
///   [`RunningNotifier::stop`] returns an error.
///
/// Don't also call [`Bus::recv`] on these buses: a message goes to only one caller.
pub struct Notifier {
    buses: Vec<Arc<dyn Bus>>,
    listeners: Listeners,
}

impl fmt::Debug for Notifier {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Notifier")
            .field("buses", &self.buses.len())
            .field("listeners", &self.listeners.list.len())
            .finish()
    }
}

impl Notifier {
    /// A notifier for some buses: `Arc<dyn Bus>`, to keep sending on them, or the boxes
    /// that [`open`](crate::open) returns.
    pub fn new<B: Into<Arc<dyn Bus>>>(buses: impl IntoIterator<Item = B>) -> Self {
        Self {
            buses: buses.into_iter().map(Into::into).collect(),
            listeners: Listeners::new(),
        }
    }

    /// Adds a listener that runs on a thread of its own, so it may be slow.
    ///
    /// Up to [`Notifier::queue_size`] messages wait for it. When they are too many, it
    /// misses the new ones, and [`Listener::on_error`] tells it how many.
    #[must_use]
    pub fn with(mut self, listener: impl Listener + 'static) -> Self {
        self.listeners.add(listener, false);
        self
    }

    /// Adds a listener that the receiving threads call directly.
    ///
    /// This saves a thread, but while it runs nothing is received. It suits listeners
    /// that only store the message, such as [`BufferedReader`].
    #[must_use]
    pub fn with_inline(mut self, listener: impl Listener + 'static) -> Self {
        self.listeners.add(listener, true);
        self
    }

    /// How many messages may wait for each listener added by [`Notifier::with`]: 16384
    /// unless set, and at least 1.
    #[must_use]
    pub fn queue_size(mut self, messages: usize) -> Self {
        self.listeners.queue_size = messages.max(1);
        self
    }

    /// Starts receiving.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Initialization`] if a thread can't be started.
    pub fn start(self) -> Result<RunningNotifier> {
        let infos = self.buses.iter().map(|b| b.info().clone()).collect();
        let (dispatcher, workers) = self.listeners.start(infos)?;
        // From here on, dropping it cleans up.
        let mut running = RunningNotifier {
            stop: Arc::new(AtomicBool::new(false)),
            threads: Vec::new(),
            dispatcher: Some(Arc::new(dispatcher)),
            workers,
        };
        for (index, bus) in self.buses.into_iter().enumerate() {
            let Some(dispatcher) = running.dispatcher.clone() else {
                break;
            };
            let stop = Arc::clone(&running.stop);
            let losses = Losses::new(bus.stats());
            running.threads.push(spawn("canbus-notifier", move || {
                receive(&*bus, index, &dispatcher, losses, &stop);
            })?);
        }
        Ok(running)
    }
}

fn receive(
    bus: &dyn Bus,
    index: usize,
    dispatcher: &Dispatcher,
    mut losses: Losses,
    stop: &AtomicBool,
) {
    let mut failing = false;
    let mut messages = Vec::new();
    while !stop.load(Ordering::Relaxed) {
        let result = bus.recv_batch(&mut messages, BATCH, Some(POLL));
        for msg in messages.drain(..) {
            failing = false;
            dispatcher.message(index, msg);
        }
        if let Err(e) = result {
            if dispatcher.error(index, e, &mut failing) {
                return;
            }
            // Don't spin on a driver that keeps failing.
            thread::sleep(POLL);
        }
        if losses.due() {
            losses.report(index, bus.stats(), dispatcher);
        }
    }
    losses.report(index, bus.stats(), dispatcher);
}

/// Tells listeners about messages that a bus lost and only counted.
struct Losses {
    checked: Instant,
    dropped: u64,
    reported: bool,
}

impl Losses {
    /// What was lost before the notifier started doesn't count.
    fn new(stats: Result<BusStats>) -> Self {
        Self {
            checked: Instant::now(),
            dropped: stats.ok().and_then(|s| s.rx_dropped).unwrap_or(0),
            reported: false,
        }
    }

    fn due(&self) -> bool {
        self.checked.elapsed() >= CHECK_LOSSES
    }

    fn report(&mut self, index: usize, stats: Result<BusStats>, dispatcher: &Dispatcher) {
        self.checked = Instant::now();
        // Overruns are errors of receiving, so listeners know about them.
        let Some(dropped) = stats.ok().and_then(|s| s.rx_dropped) else {
            return;
        };
        let new = dropped.saturating_sub(self.dropped);
        if new > 0 {
            self.dropped = dropped;
            let message =
                format!("{new} received messages were lost, as this program was too slow");
            let error = Error::new(ErrorKind::Operation, message);
            dispatcher.error(index, error, &mut self.reported);
        }
    }
}

/// A started [`Notifier`]. Dropping it stops it as [`RunningNotifier::stop`] does, but
/// only logs errors.
#[derive(Debug)]
#[must_use = "dropping it stops the notifier"]
pub struct RunningNotifier {
    stop: Arc<AtomicBool>,
    threads: Vec<JoinHandle<()>>,
    /// `None` once stopped.
    dispatcher: Option<Arc<Dispatcher>>,
    workers: Vec<Worker>,
}

impl RunningNotifier {
    /// How many buses are still open: those that did not report [`ErrorKind::Closed`].
    pub fn open_buses(&self) -> usize {
        self.dispatcher.as_ref().map_or(0, |d| d.open_buses())
    }

    /// How many messages listeners missed because they were too slow, in total.
    pub fn missed(&self) -> u64 {
        self.dispatcher.as_ref().map_or(0, |d| d.missed())
    }

    /// Stops receiving, waits until the listeners have handled what was received, and
    /// calls [`Listener::stop`] on each. The buses stay open if the program holds them.
    ///
    /// # Errors
    ///
    /// The first error of a listener, or [`ErrorKind::Operation`] if one panicked. All of
    /// them are stopped either way.
    pub fn stop(mut self) -> Result<()> {
        self.shut_down()
    }

    fn shut_down(&mut self) -> Result<()> {
        self.stop.store(true, Ordering::Relaxed);
        for thread in self.threads.drain(..) {
            if thread.join().is_err() {
                log::error!("a receiving thread panicked");
            }
        }
        // The threads held the other references, so this ends the listeners' queues.
        let inline = self.dispatcher.take().map(|d| d.stop_inline());
        finish(inline.unwrap_or_default(), self.workers.drain(..))
    }
}

impl Drop for RunningNotifier {
    fn drop(&mut self) {
        if self.dispatcher.is_some() {
            if let Err(e) = self.shut_down() {
                log::error!("stopping a notifier: {e}");
            }
        }
    }
}

/// Listeners before they are started.
struct Listeners {
    /// And whether each is to be called directly.
    list: Vec<(Box<dyn Listener>, bool)>,
    queue_size: usize,
}

impl Listeners {
    fn new() -> Self {
        Self {
            list: Vec::new(),
            queue_size: DEFAULT_QUEUE_SIZE,
        }
    }

    fn add(&mut self, listener: impl Listener + 'static, inline: bool) {
        self.list.push((Box::new(listener), inline));
    }

    fn start(self, infos: Vec<BusInfo>) -> Result<(Dispatcher, Vec<Worker>)> {
        let infos: Arc<[BusInfo]> = infos.into();
        let mut dispatcher = Dispatcher {
            channels: infos.iter().map(|i| i.channel.as_str().into()).collect(),
            open: AtomicUsize::new(infos.len()),
            infos: Arc::clone(&infos),
            slots: Vec::new(),
        };
        let mut workers = Vec::new();
        for (listener, inline) in self.list {
            let guarded = Guarded(Some(listener));
            dispatcher.slots.push(if inline {
                Slot::Inline(Mutex::new(guarded))
            } else {
                let (sender, items) = mpsc::sync_channel(self.queue_size);
                let missed = Arc::<Missed>::default();
                workers.push(spawn("canbus-listener", {
                    let (infos, missed) = (Arc::clone(&infos), Arc::clone(&missed));
                    move || work(guarded, &items, &infos, &missed)
                })?);
                Slot::Queued { sender, missed }
            });
        }
        Ok((dispatcher, workers))
    }
}

/// A listener's thread, which returns how stopping it went.
type Worker = JoinHandle<Result<()>>;

/// What waits for a listener that has its own thread.
enum Item {
    Message(usize, Arc<Message>),
    Error(usize, Arc<Error>),
}

/// How many messages a listener missed.
#[derive(Debug, Default)]
struct Missed {
    total: AtomicU64,
    /// Those it was not told about yet.
    unreported: AtomicU64,
}

fn work(
    mut listener: Guarded,
    items: &Receiver<Item>,
    infos: &[BusInfo],
    missed: &Missed,
) -> Result<()> {
    let report_missed = |listener: &mut Guarded| {
        let count = missed.unreported.swap(0, Ordering::Relaxed);
        if count > 0 {
            let error = Error::new(
                ErrorKind::Operation,
                format!("a listener was too slow and missed {count} messages"),
            );
            log::warn!("{error}");
            listener.call(|l| l.on_error(&error));
        }
    };
    // Ends when the dispatcher is gone.
    for item in items {
        report_missed(&mut listener);
        match item {
            Item::Message(index, msg) => {
                let source = Source::new(index, &infos[index]);
                listener.call(|l| l.on_message_from(source, &msg));
            }
            Item::Error(index, error) => {
                let source = Source::new(index, &infos[index]);
                listener.call(|l| l.on_error_from(source, &error));
            }
        }
        if listener.0.is_none() {
            break;
        }
    }
    report_missed(&mut listener);
    listener.stop()
}

/// A listener that is not called again once it panicked.
struct Guarded(Option<Box<dyn Listener>>);

impl Guarded {
    fn call(&mut self, f: impl FnOnce(&mut dyn Listener)) {
        let Some(mut listener) = self.0.take() else {
            return;
        };
        match panic::catch_unwind(AssertUnwindSafe(|| f(&mut *listener))) {
            Ok(()) => self.0 = Some(listener),
            Err(payload) => {
                log::error!("a listener panicked: {}", panic_message(&*payload));
                // It may be in any state, so dropping it could panic too.
                let _ = panic::catch_unwind(AssertUnwindSafe(|| drop(listener)));
            }
        }
    }

    fn stop(&mut self) -> Result<()> {
        let mut result = Ok(());
        self.call(|l| result = l.stop());
        if self.0.take().is_none() {
            return Err(Error::new(ErrorKind::Operation, "a listener panicked"));
        }
        result
    }
}

pub(crate) fn panic_message(payload: &(dyn Any + Send)) -> &str {
    let text = payload.downcast_ref::<&str>().copied();
    text.or_else(|| payload.downcast_ref::<String>().map(String::as_str))
        .unwrap_or("no message")
}

enum Slot {
    Inline(Mutex<Guarded>),
    Queued {
        sender: SyncSender<Item>,
        missed: Arc<Missed>,
    },
}

impl Slot {
    fn inline(&self) -> Option<std::sync::MutexGuard<'_, Guarded>> {
        match self {
            Self::Inline(listener) => Some(listener.lock().unwrap_or_else(PoisonError::into_inner)),
            Self::Queued { .. } => None,
        }
    }
}

/// Passes messages to all listeners. Shared by the receiving threads.
struct Dispatcher {
    infos: Arc<[BusInfo]>,
    /// The channel of each bus as messages carry it.
    channels: Vec<Channel>,
    open: AtomicUsize,
    slots: Vec<Slot>,
}

impl fmt::Debug for Dispatcher {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Dispatcher")
            .field("buses", &self.infos)
            .field("listeners", &self.slots.len())
            .finish_non_exhaustive()
    }
}

impl Dispatcher {
    fn message(&self, index: usize, mut msg: Message) {
        msg.channel
            .get_or_insert_with(|| self.channels[index].clone());
        let msg = Arc::new(msg);
        for slot in &self.slots {
            if let Slot::Queued { sender, missed } = slot {
                let item = Item::Message(index, Arc::clone(&msg));
                // Disconnected means that the listener panicked, which was logged.
                if let Err(TrySendError::Full(_)) = sender.try_send(item) {
                    missed.total.fetch_add(1, Ordering::Relaxed);
                    missed.unreported.fetch_add(1, Ordering::Relaxed);
                }
            } else if let Some(mut listener) = slot.inline() {
                let source = Source::new(index, &self.infos[index]);
                listener.call(|l| l.on_message_from(source, &msg));
            }
        }
    }

    /// Reports an error, and logs it unless it follows another. Returns whether the bus
    /// is closed.
    fn error(&self, index: usize, error: Error, failing: &mut bool) -> bool {
        let info = &self.infos[index];
        if !std::mem::replace(failing, true) {
            log::warn!("{} {}: {error}", info.interface, info.channel);
        }
        let closed = error.kind() == ErrorKind::Closed;
        if closed {
            self.open.fetch_sub(1, Ordering::Relaxed);
        }
        let error = Arc::new(error);
        for slot in &self.slots {
            if let Slot::Queued { sender, .. } = slot {
                if sender
                    .try_send(Item::Error(index, Arc::clone(&error)))
                    .is_err()
                {
                    log::debug!("a listener was too slow and missed an error");
                }
            } else if let Some(mut listener) = slot.inline() {
                listener.call(|l| l.on_error_from(Source::new(index, info), &error));
            }
        }
        closed
    }

    fn open_buses(&self) -> usize {
        self.open.load(Ordering::Relaxed)
    }

    fn missed(&self) -> u64 {
        let of = |slot: &Slot| match slot {
            Slot::Queued { missed, .. } => missed.total.load(Ordering::Relaxed),
            Slot::Inline(_) => 0,
        };
        self.slots.iter().map(of).sum()
    }

    /// Stops the listeners that have no thread.
    fn stop_inline(&self) -> Vec<Result<()>> {
        let inline = self.slots.iter().filter_map(Slot::inline);
        inline.map(|mut listener| listener.stop()).collect()
    }
}

/// Waits for the listeners' threads, and returns the first error.
fn finish(inline: Vec<Result<()>>, workers: impl IntoIterator<Item = Worker>) -> Result<()> {
    let join = |worker: Worker| {
        let panicked = |_| Err(Error::new(ErrorKind::Operation, "a listener panicked"));
        worker.join().unwrap_or_else(panicked)
    };
    let mut result = Ok(());
    for stopped in inline.into_iter().chain(workers.into_iter().map(join)) {
        match stopped {
            Err(e) if result.is_err() => log::error!("stopping a listener: {e}"),
            Err(e) => result = Err(e),
            Ok(()) => {}
        }
    }
    result
}

fn spawn<T: Send + 'static>(
    name: &str,
    f: impl FnOnce() -> T + Send + 'static,
) -> Result<JoinHandle<T>> {
    thread::Builder::new()
        .name(name.to_owned())
        .spawn(f)
        .map_err(|e| {
            Error::new(
                ErrorKind::Initialization,
                format!("can't start a thread: {e}"),
            )
            .with_source(e)
        })
}
