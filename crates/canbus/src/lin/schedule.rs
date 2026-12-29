//! [`Schedule`]: a master's plan of which header to send when.

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex, PoisonError, Weak};
use std::thread;
use std::time::{Duration, Instant};

use super::{LinBus, LinFrame, LinId, LinMode};
use crate::vendor::lock;
use crate::{Error, ErrorKind, Result};

/// What a slot sends.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Action {
    Header(LinId, Option<u8>),
    Publish(LinFrame),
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
                stopped: false,
            }),
            wake: Condvar::new(),
            sent: AtomicU64::new(0),
            failed: AtomicU64::new(0),
        });
        let (bus, for_thread) = (Arc::downgrade(bus), Arc::clone(&shared));
        let thread = thread::Builder::new()
            .name("canbus-lin-schedule".into())
            .spawn(move || run(&bus, &for_thread))
            .map_err(|e| Error::new(ErrorKind::Operation, "can't start a thread").with_source(e))?;
        Ok(ScheduleTask {
            shared,
            thread: Some(thread),
        })
    }
}

#[derive(Debug)]
struct State {
    slots: Vec<(Action, Duration)>,
    stopped: bool,
}

#[derive(Debug)]
struct Shared {
    state: Mutex<State>,
    wake: Condvar,
    sent: AtomicU64,
    failed: AtomicU64,
}

fn run(bus: &Weak<dyn LinBus>, shared: &Shared) {
    let mut next = Instant::now();
    let mut slot = 0;
    loop {
        let (action, delay) = {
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
            state.slots[slot % state.slots.len()]
        };
        let Some(bus) = bus.upgrade() else {
            return;
        };
        let result = match action {
            Action::Header(id, len) => bus.send_header(id, len),
            Action::Publish(frame) => bus.publish(&frame),
        };
        drop(bus);
        match result {
            Ok(()) => shared.sent.fetch_add(1, Ordering::Relaxed),
            Err(e) => {
                if shared.failed.fetch_add(1, Ordering::Relaxed) == 0 {
                    log::warn!("a LIN schedule can't send: {e}");
                }
                if e.kind() == ErrorKind::Closed {
                    lock(&shared.state).stopped = true;
                    return;
                }
                0
            }
        };
        slot += 1;
        next += delay;
        let now = Instant::now();
        if now.saturating_duration_since(next) > delay {
            next = now;
        }
    }
}

/// A running [`Schedule`]. Dropping it stops it.
#[derive(Debug)]
pub struct ScheduleTask {
    shared: Arc<Shared>,
    thread: Option<thread::JoinHandle<()>>,
}

impl ScheduleTask {
    /// Replaces the response of every slot that publishes this frame's identifier, from the
    /// next time on.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::InvalidInput`] if there is no such slot.
    pub fn update(&self, frame: &LinFrame) -> Result<()> {
        let mut found = false;
        for (action, _) in &mut lock(&self.shared.state).slots {
            if let Action::Publish(old) = action {
                if old.id() == frame.id() {
                    *old = *frame;
                    found = true;
                }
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
