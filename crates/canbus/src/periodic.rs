//! [`Periodic`]: sending frames at a fixed period.
//!
//! The tasks of one bus share one thread, or one tokio task for an async bus, which
//! starts with the first and ends with the last. Both run the same [`Scheduler`].

use std::cmp::Reverse;
use std::collections::BinaryHeap;
use std::fmt;
use std::panic::{self, AssertUnwindSafe};
use std::sync::{Arc, Condvar, Mutex, MutexGuard, PoisonError, Weak};
use std::thread;
use std::time::{Duration, Instant};

#[cfg(feature = "tokio")]
use crate::DynAsyncBus;
use crate::notifier::panic_message;
use crate::{Bus, BusInfo, CyclicTask, Error, ErrorKind, Frame, Result};

/// How long an async send may wait for room in the transmit queue. All of a bus's tasks
/// wait with it.
#[cfg(feature = "tokio")]
const ASYNC_SEND_TIMEOUT: Duration = Duration::from_millis(100);

type Modifier = Box<dyn FnMut(&mut Frame) + Send>;

fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(PoisonError::into_inner)
}

/// Sends frames at a fixed period.
///
/// ```
/// use std::sync::Arc;
/// use std::time::Duration;
/// use canbus::{Bus, BusConfig, DataFrame, Periodic, id};
///
/// # #[cfg(feature = "virtual")] {
/// let bus: Arc<dyn Bus> = canbus::open(BusConfig::virtual_("periodic-example"))?.into();
/// let other = canbus::open(BusConfig::virtual_("periodic-example"))?;
///
/// let id = id::standard(0x123)?;
/// let frame = |data: &[u8]| DataFrame::new(id, data).map(Into::into);
/// let task = Periodic::start(&bus, &[frame(&[0])?], Duration::from_millis(10)).spawn()?;
/// assert_eq!(other.recv(None)?.unwrap().frame, frame(&[0])?);
/// task.update(&[frame(&[1])?])?; // without disturbing the period
/// task.stop()?;
/// # }
/// # Ok::<(), canbus::Error>(())
/// ```
///
/// - **Several frames** are sent in turn, one each period, starting with the first at
///   once.
/// - **On the adapter:** if the bus can send periodically by itself
///   ([`Capabilities::PERIODIC`](crate::Capabilities::PERIODIC)), it does, unless there is
///   a [`Periodic::modifier`]. Otherwise a thread sends, one for all tasks of a bus.
/// - **Delays:** a frame that is late is sent as soon as possible. If it is late by more
///   than a period, the period starts over from there, without a burst to catch up.
/// - **Failures** to send, such as a full transmit queue, are counted in
///   [`PeriodicStats`], and the task goes on.
/// - **Closing the bus** ends its tasks. They don't keep it open.
#[must_use = "nothing is sent before `spawn`"]
pub struct Periodic {
    bus: Target,
    frames: Vec<Frame>,
    period: Duration,
    duration: Option<Duration>,
    modifier: Option<Modifier>,
}

impl fmt::Debug for Periodic {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Periodic")
            .field("frames", &self.frames)
            .field("period", &self.period)
            .field("duration", &self.duration)
            .field("modifier", &self.modifier.is_some())
            .finish_non_exhaustive()
    }
}

impl Periodic {
    /// Prepares to send one of the frames every `period`.
    pub fn start(bus: &Arc<dyn Bus>, frames: &[Frame], period: Duration) -> Self {
        Self::new(Target::Blocking(Arc::clone(bus)), frames, period)
    }

    /// The same for an async bus. A tokio task sends, so the period is only as precise as
    /// tokio's timers, which count in milliseconds.
    #[cfg(feature = "tokio")]
    pub fn start_async(bus: &Arc<dyn DynAsyncBus>, frames: &[Frame], period: Duration) -> Self {
        Self::new(Target::Async(Arc::clone(bus)), frames, period)
    }

    fn new(bus: Target, frames: &[Frame], period: Duration) -> Self {
        Self {
            bus,
            frames: frames.to_vec(),
            period,
            duration: None,
            modifier: None,
        }
    }

    /// Stops by itself after this time. The first frame is sent in any case.
    pub fn duration(mut self, duration: Duration) -> Self {
        self.duration = Some(duration);
        self
    }

    /// Calls a function on each frame before it is sent, for example to count in its
    /// data. It gets the frame as it left it the last time, or as
    /// [`PeriodicTask::update`] set it since. If it panics, the task ends.
    pub fn modifier(mut self, modifier: impl FnMut(&mut Frame) + Send + 'static) -> Self {
        self.modifier = Some(Box::new(modifier));
        self
    }

    /// Starts sending. For an async bus, this must be called in a tokio runtime with time
    /// enabled, and the task ends with that runtime.
    ///
    /// # Errors
    ///
    /// - [`ErrorKind::InvalidInput`] if there are no frames, the period is zero, or the bus
    ///   can't carry one of the frames.
    /// - [`ErrorKind::Operation`] if the driver fails or a thread can't be started.
    pub fn spawn(self) -> Result<PeriodicTask> {
        let invalid = |why| Err(Error::new(ErrorKind::InvalidInput, why));
        if self.frames.is_empty() {
            return invalid("there are no frames to send periodically");
        }
        if self.period.is_zero() {
            return invalid("the period must not be zero");
        }
        let info = self.bus.info().clone();
        for frame in &self.frames {
            info.check_send(frame)?;
        }
        let shape = self.frames.iter().map(Frame::protocol).collect();
        let task = |kind| PeriodicTask { info, shape, kind };

        if self.modifier.is_none() {
            let cyclic = self
                .bus
                .send_periodic(&self.frames, self.period, self.duration)?;
            if let Some(cyclic) = cyclic {
                return Ok(task(Kind::Adapter(Mutex::new(cyclic))));
            }
        }

        let now = Instant::now();
        let state = Arc::new(Task {
            state: Mutex::new(TaskState {
                frames: self.frames,
                next: 0,
                modifier: self.modifier,
                running: true,
                stats: PeriodicStats::default(),
            }),
        });
        let entry = Entry {
            due: now,
            period: self.period,
            // One too far away to represent is the same as none.
            end: self.duration.and_then(|d| now.checked_add(d)),
            task: Arc::clone(&state),
        };
        let scheduler = schedule(&self.bus, entry)?;
        Ok(task(Kind::Software {
            task: state,
            scheduler: Arc::downgrade(&scheduler),
        }))
    }
}

/// The bus to send on.
enum Target {
    Blocking(Arc<dyn Bus>),
    #[cfg(feature = "tokio")]
    Async(Arc<dyn DynAsyncBus>),
}

impl Target {
    fn info(&self) -> &BusInfo {
        match self {
            Self::Blocking(bus) => bus.info(),
            #[cfg(feature = "tokio")]
            Self::Async(bus) => bus.dyn_info(),
        }
    }

    fn send_periodic(
        &self,
        frames: &[Frame],
        period: Duration,
        duration: Option<Duration>,
    ) -> Result<Option<Box<dyn CyclicTask>>> {
        match self {
            Self::Blocking(bus) => bus.send_periodic(frames, period, duration),
            #[cfg(feature = "tokio")]
            Self::Async(bus) => bus.dyn_send_periodic(frames, period, duration),
        }
    }

    /// The address of the bus. It is not used again while a scheduler has a weak
    /// reference to the bus.
    fn address(&self) -> usize {
        match self {
            Self::Blocking(bus) => Arc::as_ptr(bus).cast::<()>() as usize,
            #[cfg(feature = "tokio")]
            Self::Async(bus) => Arc::as_ptr(bus).cast::<()>() as usize,
        }
    }
}

/// How a periodic task has done so far.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub struct PeriodicStats {
    /// How many frames were sent.
    pub sent: u64,
    /// How many could not be sent.
    pub failed: u64,
    /// How late the latest frame was, compared to when it was due.
    pub max_lateness: Duration,
}

/// A started [`Periodic`]. Dropping it stops it.
#[must_use = "dropping it stops the task"]
pub struct PeriodicTask {
    info: BusInfo,
    /// The protocol of each frame, which updates have to keep.
    shape: Vec<crate::Protocol>,
    kind: Kind,
}

enum Kind {
    Adapter(Mutex<Box<dyn CyclicTask>>),
    Software {
        task: Arc<Task>,
        scheduler: Weak<Scheduler>,
    },
}

impl fmt::Debug for PeriodicTask {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("PeriodicTask")
            .field("bus", &self.info)
            .field("on_adapter", &self.is_on_adapter())
            .field("stats", &self.stats())
            .finish_non_exhaustive()
    }
}

impl PeriodicTask {
    /// Replaces the frames without disturbing the period. There must be as many as
    /// before, and each needs the same [`Protocol`](crate::Protocol) as the one it
    /// replaces.
    ///
    /// # Errors
    ///
    /// - [`ErrorKind::InvalidInput`] if the frames don't match the present ones.
    /// - [`ErrorKind::Closed`] if the task has ended.
    /// - [`ErrorKind::Operation`] if the driver refuses.
    pub fn update(&self, frames: &[Frame]) -> Result<()> {
        for frame in frames {
            self.info.check_send(frame)?;
        }
        if !frames
            .iter()
            .map(Frame::protocol)
            .eq(self.shape.iter().copied())
        {
            return Err(Error::new(
                ErrorKind::InvalidInput,
                "an update needs as many frames as before, of the same protocols",
            ));
        }
        match &self.kind {
            Kind::Adapter(task) => lock(task).update(frames),
            Kind::Software { task, .. } => {
                let mut state = lock(&task.state);
                if !state.running {
                    return Err(Error::new(ErrorKind::Closed, "the periodic task has ended"));
                }
                state.frames = frames.to_vec();
                Ok(())
            }
        }
    }

    /// Stops sending. Once this returns, no more frames are sent, except that an async bus
    /// may finish the one it is sending.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Operation`] if the driver fails.
    pub fn stop(self) -> Result<()> {
        self.end()
    }

    fn end(&self) -> Result<()> {
        match &self.kind {
            Kind::Adapter(task) => lock(task).stop(),
            Kind::Software { task, scheduler } => {
                lock(&task.state).running = false;
                if let Some(scheduler) = scheduler.upgrade() {
                    scheduler.remove(task);
                }
                Ok(())
            }
        }
    }

    /// Whether the task is still sending: it was not closed with its bus, and its duration
    /// is not over.
    pub fn is_running(&self) -> bool {
        match &self.kind {
            Kind::Adapter(task) => lock(task).is_running(),
            Kind::Software { task, .. } => lock(&task.state).running,
        }
    }

    /// Whether the adapter or its driver sends, rather than this program.
    pub fn is_on_adapter(&self) -> bool {
        matches!(self.kind, Kind::Adapter(_))
    }

    /// How the task has done so far. `None` if it runs on the adapter, which doesn't tell.
    pub fn stats(&self) -> Option<PeriodicStats> {
        match &self.kind {
            Kind::Adapter(_) => None,
            Kind::Software { task, .. } => Some(lock(&task.state).stats),
        }
    }
}

impl Drop for PeriodicTask {
    fn drop(&mut self) {
        if let Err(e) = self.end() {
            log::error!("stopping a periodic task: {e}");
        }
    }
}

/// A task that is sent by this program.
struct Task {
    state: Mutex<TaskState>,
}

struct TaskState {
    frames: Vec<Frame>,
    /// Which of them is next.
    next: usize,
    modifier: Option<Modifier>,
    running: bool,
    stats: PeriodicStats,
}

impl TaskState {
    /// The frame to send now, unless the task has ended.
    fn frame(&mut self, due: &Due) -> Option<Frame> {
        if !self.running {
            return None;
        }
        self.running = !due.last;
        self.stats.max_lateness = self.stats.max_lateness.max(due.lateness);
        let index = self.next;
        self.next = (index + 1) % self.frames.len();
        let frame = &mut self.frames[index];
        if let Some(modifier) = &mut self.modifier {
            if let Err(payload) = panic::catch_unwind(AssertUnwindSafe(|| modifier(frame))) {
                log::error!(
                    "a periodic task ends, as its modifier panicked: {}",
                    panic_message(&*payload)
                );
                self.running = false;
                return None;
            }
        }
        Some(frame.clone())
    }

    /// Counts a frame. Returns whether the bus is closed.
    fn count(&mut self, result: Result<()>) -> bool {
        let Err(e) = result else {
            self.stats.sent += 1;
            return false;
        };
        if self.stats.failed == 0 {
            log::warn!("a periodic task can't send: {e}");
        }
        self.stats.failed += 1;
        e.kind() == ErrorKind::Closed
    }
}

/// A task in the schedule.
struct Entry {
    due: Instant,
    period: Duration,
    end: Option<Instant>,
    task: Arc<Task>,
}

/// By when they are due. Which of two that are due at once comes first doesn't matter.
impl Ord for Entry {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        self.due.cmp(&other.due)
    }
}

impl PartialOrd for Entry {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

impl PartialEq for Entry {
    fn eq(&self, other: &Self) -> bool {
        self.due == other.due
    }
}

impl Eq for Entry {}

/// When a task that was due at `due` and is sent at `now` is due next: on the grid, unless
/// it is too late for that.
fn next_due(due: Instant, period: Duration, now: Instant) -> Option<Instant> {
    let next = due.checked_add(period)?;
    if next > now {
        Some(next)
    } else {
        now.checked_add(period)
    }
}

/// A task that is to send now.
struct Due {
    task: Arc<Task>,
    lateness: Duration,
    /// Whether its duration ends before the next time.
    last: bool,
}

enum Step {
    Send(Due),
    /// Nothing to do before this time, or until the schedule changes.
    Wait(#[cfg_attr(not(feature = "tokio"), allow(dead_code))] Instant),
    /// No tasks are left, and none will be added.
    Done,
}

/// When which task of a bus is due.
#[derive(Default)]
struct Scheduler {
    queue: Mutex<Queue>,
    changed: Condvar,
    #[cfg(feature = "tokio")]
    changed_async: tokio::sync::Notify,
}

#[derive(Default)]
struct Queue {
    entries: BinaryHeap<Reverse<Entry>>,
    /// Whether nobody runs this scheduler any more.
    done: bool,
}

impl Scheduler {
    fn step(&self, now: Instant) -> Step {
        let mut queue = lock(&self.queue);
        match queue.entries.peek() {
            None => {
                queue.done = true;
                return Step::Done;
            }
            Some(Reverse(entry)) if entry.due > now => return Step::Wait(entry.due),
            Some(_) => {}
        }
        let Some(Reverse(mut entry)) = queue.entries.pop() else {
            return Step::Done;
        };
        let lateness = now.saturating_duration_since(entry.due);
        let task = Arc::clone(&entry.task);
        let next = next_due(entry.due, entry.period, now)
            .filter(|&next| entry.end.is_none_or(|end| next < end));
        if let Some(next) = next {
            entry.due = next;
            queue.entries.push(Reverse(entry));
        }
        Step::Send(Due {
            task,
            lateness,
            last: next.is_none(),
        })
    }

    /// Adds a task, unless this scheduler is done.
    fn add(&self, entry: Entry) -> Result<(), Entry> {
        let mut queue = lock(&self.queue);
        if queue.done {
            return Err(entry);
        }
        queue.entries.push(Reverse(entry));
        drop(queue);
        self.wake();
        Ok(())
    }

    fn remove(&self, task: &Arc<Task>) {
        let mut queue = lock(&self.queue);
        queue
            .entries
            .retain(|Reverse(entry)| !Arc::ptr_eq(&entry.task, task));
        drop(queue);
        self.wake();
    }

    fn wake(&self) {
        self.changed.notify_one();
        #[cfg(feature = "tokio")]
        self.changed_async.notify_one();
    }

    /// Ends every task.
    fn end(&self) {
        let entries = {
            let mut queue = lock(&self.queue);
            queue.done = true;
            std::mem::take(&mut queue.entries)
        };
        for Reverse(entry) in entries {
            lock(&entry.task.state).running = false;
        }
    }

    /// Waits until the first task is due or the schedule changes, or a little less.
    fn wait(&self) {
        let queue = lock(&self.queue);
        let Some(Reverse(entry)) = queue.entries.peek() else {
            return;
        };
        let remaining = entry.due.saturating_duration_since(Instant::now());
        match pause(remaining, cfg!(windows)) {
            Pause::Interruptible(time) => {
                drop(self.changed.wait_timeout(queue, time));
            }
            Pause::Precise(time) => {
                drop(queue);
                thread::sleep(time);
            }
        }
    }
}

#[derive(Debug, PartialEq, Eq)]
enum Pause {
    /// On the condition variable.
    Interruptible(Duration),
    /// With `thread::sleep`.
    Precise(Duration),
}

/// How to wait for some time.
///
/// Condition variables time out as precisely as anything else, except on Windows, where
/// it takes up to 15.6 ms longer. There, `thread::sleep` uses a high-resolution timer, but
/// can't be interrupted. So the last part of a wait is slept, in steps short enough to
/// notice changes.
fn pause(remaining: Duration, coarse: bool) -> Pause {
    const COARSE: Duration = Duration::from_millis(20);
    const STEP: Duration = Duration::from_millis(1);
    if !coarse {
        return Pause::Interruptible(remaining);
    }
    match remaining.checked_sub(COARSE) {
        Some(early) if !early.is_zero() => Pause::Interruptible(early),
        _ => Pause::Precise(remaining.min(STEP)),
    }
}

/// Ends the tasks when their thread or tokio task ends, for whatever reason.
struct Running(Arc<Scheduler>);

impl Drop for Running {
    fn drop(&mut self) {
        self.0.end();
    }
}

/// The schedulers in use, by the address of their bus.
static SCHEDULERS: Mutex<Vec<(usize, Weak<Scheduler>)>> = Mutex::new(Vec::new());

/// Adds a task to its bus's scheduler, and starts one if there is none.
fn schedule(bus: &Target, entry: Entry) -> Result<Arc<Scheduler>> {
    let mut schedulers = lock(&SCHEDULERS);
    schedulers.retain(|(_, scheduler)| scheduler.strong_count() > 0);
    let address = bus.address();
    let mut entry = entry;
    for (_, scheduler) in schedulers.iter().filter(|(a, _)| *a == address) {
        if let Some(scheduler) = scheduler.upgrade() {
            match scheduler.add(entry) {
                Ok(()) => return Ok(scheduler),
                Err(refused) => entry = refused,
            }
        }
    }

    let scheduler = Arc::<Scheduler>::default();
    lock(&scheduler.queue).entries.push(Reverse(entry));
    let running = Running(Arc::clone(&scheduler));
    match bus {
        Target::Blocking(bus) => {
            let bus = Arc::downgrade(bus);
            thread::Builder::new()
                .name("canbus-periodic".to_owned())
                .spawn(move || run(&bus, &running))
                .map_err(|e| {
                    Error::new(ErrorKind::Operation, format!("can't start a thread: {e}"))
                        .with_source(e)
                })?;
        }
        #[cfg(feature = "tokio")]
        Target::Async(bus) => {
            let bus = Arc::downgrade(bus);
            tokio::spawn(run_async(bus, running));
        }
    }
    schedulers.push((address, Arc::downgrade(&scheduler)));
    Ok(scheduler)
}

fn run(bus: &Weak<dyn Bus>, Running(scheduler): &Running) {
    loop {
        let due = match scheduler.step(Instant::now()) {
            Step::Send(due) => due,
            Step::Wait(_) => {
                scheduler.wait();
                continue;
            }
            Step::Done => return,
        };
        let Some(bus) = bus.upgrade() else {
            lock(&due.task.state).running = false;
            return;
        };
        // Locked while sending, so that nothing is sent once `stop` returns, and nothing
        // old once `update` does.
        let mut state = lock(&due.task.state);
        if let Some(frame) = state.frame(&due) {
            // One full queue must not delay the other tasks.
            if state.count(bus.send(&frame, Some(Duration::ZERO))) {
                state.running = false;
                return;
            }
        } else {
            drop(state);
            // It was stopped just now, or its modifier panicked.
            scheduler.remove(&due.task);
        }
    }
}

#[cfg(feature = "tokio")]
async fn run_async(bus: Weak<dyn DynAsyncBus>, running: Running) {
    use tokio::time::{timeout, timeout_at};

    let scheduler = &running.0;
    loop {
        let due = match scheduler.step(Instant::now()) {
            Step::Send(due) => due,
            Step::Wait(until) => {
                let _ = timeout_at(until.into(), scheduler.changed_async.notified()).await;
                continue;
            }
            Step::Done => return,
        };
        let Some(bus) = bus.upgrade() else {
            lock(&due.task.state).running = false;
            return;
        };
        let frame = lock(&due.task.state).frame(&due);
        let Some(frame) = frame else {
            // It was stopped just now, or its modifier panicked.
            scheduler.remove(&due.task);
            continue;
        };
        let result = timeout(ASYNC_SEND_TIMEOUT, bus.dyn_send(&frame)).await;
        let result = result.unwrap_or_else(|_| {
            Err(Error::new(
                ErrorKind::Timeout,
                "the transmit queue stayed full",
            ))
        });
        let mut state = lock(&due.task.state);
        if state.count(result) {
            state.running = false;
            return;
        }
    }
}
