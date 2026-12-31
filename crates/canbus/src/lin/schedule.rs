//! [`Schedule`]: a master's plan of which header to send when.

use std::collections::VecDeque;
use std::fmt;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex, PoisonError, Weak};
use std::thread;
use std::time::{Duration, Instant};

use super::{LIN_MAX_LEN, LinBus, LinFrame, LinId, LinInfo, LinMessage, LinMode};
use crate::vendor::lock;
use crate::{Error, ErrorKind, Result};

/// What a slot sends.
#[derive(Debug, Clone, PartialEq, Eq)]
enum Action {
    Header(LinId, Option<u8>),
    Publish(LinFrame),
    /// The first frame with a change that wasn't sent yet, if there is one.
    Sporadic(Vec<(LinFrame, bool)>),
}

impl Action {
    /// What to send now, if anything.
    fn take(&mut self) -> Option<Self> {
        match self {
            Self::Sporadic(frames) => {
                let (frame, changed) = frames.iter_mut().find(|(_, changed)| *changed)?;
                *changed = false;
                Some(Self::Publish(*frame))
            }
            other => Some(other.clone()),
        }
    }

    fn send(&self, bus: &dyn LinBus) -> Result<()> {
        match self {
            Self::Header(id, len) => bus.send_header(*id, *len),
            Self::Publish(frame) => bus.publish(frame),
            Self::Sporadic(_) => Ok(()), // never what `take` returns
        }
    }
}

/// The headers that a master sends in turn, each with the time until the next.
///
/// A thread sends them. The time must be enough for the frame: at 19200 bit/s, one with 8
/// bytes takes up to 9 ms. Otherwise, the adapter queues them, or refuses some.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
#[must_use = "nothing is sent before `run`"]
pub struct Schedule {
    slots: Vec<(Action, Duration)>,
}

impl Schedule {
    /// A schedule without slots.
    pub fn new() -> Self {
        Self::default()
    }

    /// Adds a header for a slave to answer: see [`LinBus::send_header`].
    pub fn header(mut self, id: LinId, len: Option<u8>, delay: Duration) -> Self {
        self.slots.push((Action::Header(id, len), delay));
        self
    }

    /// Adds a header and its response: see [`LinBus::publish`].
    pub fn publish(mut self, frame: LinFrame, delay: Duration) -> Self {
        self.slots.push((Action::Publish(frame), delay));
        self
    }

    /// Adds a slot for frames that are only sent after a change: the first of these that
    /// [`ScheduleTask::update`] changed since it was last sent. If there is none, the bus is
    /// silent for this time. Without frames, it always is.
    pub fn sporadic(mut self, frames: impl IntoIterator<Item = LinFrame>, delay: Duration) -> Self {
        let frames = frames.into_iter().map(|frame| (frame, false)).collect();
        self.slots.push((Action::Sporadic(frames), delay));
        self
    }

    /// How many slots it has.
    pub fn len(&self) -> usize {
        self.slots.len()
    }

    /// Whether it has none.
    pub fn is_empty(&self) -> bool {
        self.slots.is_empty()
    }

    /// Runs it, over and over, until the task is stopped or dropped or the bus is closed.
    ///
    /// Slots that are late are sent as soon as possible. After a delay of more than a slot,
    /// the schedule goes on from there, without a burst to catch up.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Unsupported`] if the bus isn't a master, [`ErrorKind::InvalidInput`]
    /// without slots or with one that takes no time, and [`ErrorKind::Operation`] if there
    /// can't be another thread.
    pub fn run(self, bus: &Arc<dyn LinBus>) -> Result<ScheduleTask> {
        if bus.info().mode != LinMode::Master {
            let what = "only the master runs a schedule, and this bus is a slave";
            return Err(Error::new(ErrorKind::Unsupported, what));
        }
        if self.slots.is_empty() || self.slots.iter().any(|(_, delay)| delay.is_zero()) {
            let what = "a schedule needs slots, and each of them some time";
            return Err(Error::new(ErrorKind::InvalidInput, what));
        }
        let shared = Arc::new(Shared {
            state: Mutex::new(State {
                slots: self.slots,
                between: VecDeque::new(),
                stopped: false,
            }),
            wake: Condvar::new(),
            done: Condvar::new(),
            sent: AtomicU64::new(0),
            failed: AtomicU64::new(0),
        });
        let (for_thread, weak) = (Arc::clone(&shared), Arc::downgrade(bus));
        let thread = thread::Builder::new()
            .name("canbus-lin-schedule".into())
            .spawn(move || {
                run(&weak, &for_thread);
                // Whoever waits for a slot in between waits in vain.
                lock(&for_thread.state).stopped = true;
                for_thread.done.notify_all();
            })
            .map_err(|e| Error::new(ErrorKind::Operation, "can't start a thread").with_source(e))?;
        Ok(ScheduleTask {
            bus: Arc::downgrade(bus),
            info: bus.info().clone(),
            shared,
            thread: Some(thread),
        })
    }
}

#[derive(Debug)]
struct State {
    slots: Vec<(Action, Duration)>,
    /// What is sent once, after the next slots.
    between: VecDeque<Inserted>,
    stopped: bool,
}

#[derive(Debug)]
struct Inserted {
    action: Action,
    delay: Duration,
    outcome: Outcome,
}

/// What became of a slot in between, for whoever waits.
type Outcome = Arc<Mutex<Option<Result<()>>>>;

#[derive(Debug)]
struct Shared {
    state: Mutex<State>,
    wake: Condvar,
    /// Signalled when something in `between` is over.
    done: Condvar,
    sent: AtomicU64,
    failed: AtomicU64,
}

fn run(bus: &Weak<dyn LinBus>, shared: &Shared) {
    let mut next = Instant::now();
    let mut slot = 0;
    // Slots of the schedule and those in between take turns.
    let mut was_between = true;
    loop {
        let (action, delay, waiting) = {
            let mut state = lock(&shared.state);
            loop {
                if state.stopped {
                    return;
                }
                let left = next.saturating_duration_since(Instant::now());
                if left.is_zero() {
                    break;
                }
                state = shared
                    .wake
                    .wait_timeout(state, left)
                    .unwrap_or_else(PoisonError::into_inner)
                    .0;
            }
            let inserted = if was_between {
                None
            } else {
                state.between.pop_front()
            };
            was_between = inserted.is_some();
            if let Some(inserted) = inserted {
                (
                    Some(inserted.action),
                    inserted.delay,
                    Some(inserted.outcome),
                )
            } else {
                let count = state.slots.len();
                let (action, delay) = &mut state.slots[slot % count];
                slot += 1;
                (action.take(), *delay, None)
            }
        };
        let Some(bus) = bus.upgrade() else {
            return;
        };
        let result = action.map(|action| action.send(&*bus));
        drop(bus);
        let mut closed = false;
        match &result {
            None => {}
            Some(Ok(())) => {
                shared.sent.fetch_add(1, Ordering::Relaxed);
            }
            Some(Err(e)) => {
                if shared.failed.fetch_add(1, Ordering::Relaxed) == 0 {
                    log::warn!("a LIN schedule can't send: {e}");
                }
                closed = e.kind() == ErrorKind::Closed;
            }
        }
        if let Some(waiting) = waiting {
            // With the lock, so that nobody misses it.
            let _state = lock(&shared.state);
            *lock(&waiting) = Some(result.unwrap_or(Ok(())));
            shared.done.notify_all();
        }
        if closed {
            return;
        }
        next += delay;
        let now = Instant::now();
        if now.saturating_duration_since(next) > delay {
            next = now;
        }
    }
}

/// A running [`Schedule`]. Dropping it stops it.
pub struct ScheduleTask {
    bus: Weak<dyn LinBus>,
    info: LinInfo,
    shared: Arc<Shared>,
    thread: Option<thread::JoinHandle<()>>,
}

impl fmt::Debug for ScheduleTask {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("ScheduleTask")
            .field("bus", &self.info)
            .field("sent", &self.sent())
            .field("failed", &self.failed())
            .finish_non_exhaustive()
    }
}

impl ScheduleTask {
    /// The bus, for sending frames and headers between the slots of the schedule, such as those
    /// for diagnostics.
    ///
    /// Each gets a slot of its own after the next one of the schedule, which goes on later
    /// by that time.
    pub fn between(&self) -> Between {
        Between {
            bus: Weak::clone(&self.bus),
            info: self.info.clone(),
            shared: Arc::clone(&self.shared),
        }
    }

    /// Replaces the response of every slot that publishes this frame's identifier, from the
    /// next time on. One in a slot for sporadic frames is sent once.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::InvalidInput`] if there is no such slot.
    pub fn update(&self, frame: &LinFrame) -> Result<()> {
        let mut found = false;
        for (action, _) in &mut lock(&self.shared.state).slots {
            match action {
                Action::Publish(old) if old.id() == frame.id() => {
                    *old = *frame;
                    found = true;
                }
                Action::Sporadic(frames) => {
                    for (old, changed) in frames {
                        if old.id() == frame.id() {
                            (*old, *changed) = (*frame, true);
                            found = true;
                        }
                    }
                }
                _ => {}
            }
        }
        if found {
            return Ok(());
        }
        Err(Error::new(
            ErrorKind::InvalidInput,
            format!(
                "the schedule doesn't publish the identifier {:#X}",
                frame.id().as_raw()
            ),
        ))
    }

    /// How many headers were sent.
    pub fn sent(&self) -> u64 {
        self.shared.sent.load(Ordering::Relaxed)
    }

    /// How many could not be sent.
    pub fn failed(&self) -> u64 {
        self.shared.failed.load(Ordering::Relaxed)
    }

    /// Whether it still runs.
    pub fn is_running(&self) -> bool {
        self.thread.as_ref().is_some_and(|t| !t.is_finished())
    }

    /// Stops it. When this returns, nothing more is sent.
    pub fn stop(self) {
        drop(self);
    }
}

impl Drop for ScheduleTask {
    fn drop(&mut self) {
        lock(&self.shared.state).stopped = true;
        self.shared.wake.notify_all();
        if let Some(thread) = self.thread.take() {
            // It doesn't panic, and if it did, it would have stopped too.
            let _ = thread.join();
        }
    }
}

/// How long a frame with `len` bytes may take, and a bit more: LIN allows 1.4 times the
/// shortest time.
fn slot_time(baudrate: u32, len: usize) -> Duration {
    let bits = 34 + 10 * (len as u64 + 1);
    let micros = bits * 1_400_000 / u64::from(baudrate.max(1));
    Duration::from_micros(micros) + Duration::from_millis(1)
}

/// A bus with a running [`Schedule`], whose frames and headers go between its slots: see
/// [`ScheduleTask::between`].
///
/// [`LinBus::publish`] and [`LinBus::send_header`] return when it was their turn, with
/// [`ErrorKind::Closed`] if the schedule stops before. Everything else is that of the bus.
/// Others who receive from the bus take messages away from this.
#[derive(Clone)]
pub struct Between {
    bus: Weak<dyn LinBus>,
    info: LinInfo,
    shared: Arc<Shared>,
}

impl fmt::Debug for Between {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_tuple("Between").field(&self.info).finish()
    }
}

impl Between {
    fn insert(&self, action: Action, len: usize) -> Result<()> {
        let outcome = Outcome::default();
        let mut state = lock(&self.shared.state);
        state.between.push_back(Inserted {
            action,
            delay: slot_time(self.info.baudrate, len),
            outcome: Arc::clone(&outcome),
        });
        loop {
            if let Some(result) = lock(&outcome).take() {
                return result;
            }
            if state.stopped {
                let what = "the LIN schedule was stopped";
                return Err(Error::new(ErrorKind::Closed, what));
            }
            state = self
                .shared
                .done
                .wait(state)
                .unwrap_or_else(PoisonError::into_inner);
        }
    }

    fn bus(&self) -> Result<Arc<dyn LinBus>> {
        let bus = self.bus.upgrade();
        bus.ok_or_else(|| Error::new(ErrorKind::Closed, "the LIN bus was closed"))
    }
}

impl LinBus for Between {
    fn info(&self) -> &LinInfo {
        &self.info
    }

    fn publish(&self, frame: &LinFrame) -> Result<()> {
        self.insert(Action::Publish(*frame), frame.data().len())
    }

    fn send_header(&self, id: LinId, len: Option<u8>) -> Result<()> {
        let action = Action::Header(id, len);
        self.insert(action, len.map_or(LIN_MAX_LEN, usize::from))
    }

    fn set_response(&self, frame: &LinFrame) -> Result<()> {
        self.bus()?.set_response(frame)
    }

    fn recv(&self, timeout: Option<Duration>) -> Result<Option<LinMessage>> {
        self.bus()?.recv(timeout)
    }
}
