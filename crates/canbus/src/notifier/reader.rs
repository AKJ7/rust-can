//! [`BufferedReader`]: a listener that keeps messages until they are asked for.

use std::collections::VecDeque;
use std::future::poll_fn;
use std::sync::{Arc, Condvar, Mutex, MutexGuard, PoisonError};
use std::task::{Poll, Waker};
use std::time::{Duration, Instant};

use crate::{Listener, Message, Result};

/// How many messages are kept unless said otherwise.
const DEFAULT_CAPACITY: usize = 65_536;

/// A queue of received messages, to read them where it suits.
///
/// Clones share the queue: give one to a [`Notifier`](crate::Notifier), with
/// [`Notifier::with_inline`](crate::Notifier::with_inline), and read from another.
/// Each message is returned once.
#[derive(Debug, Clone)]
pub struct BufferedReader {
    shared: Arc<Shared>,
}

#[derive(Debug)]
struct Shared {
    capacity: usize,
    state: Mutex<State>,
    changed: Condvar,
}

#[derive(Debug, Default)]
struct State {
    messages: VecDeque<Message>,
    dropped: u64,
    stopped: bool,
    /// Of the async readers that are waiting.
    wakers: Vec<Waker>,
}

impl BufferedReader {
    /// A queue that keeps up to 65536 messages.
    pub fn new() -> Self {
        Self::with_capacity(DEFAULT_CAPACITY)
    }

    /// A queue that keeps up to `messages`, at least 1. When it is full, the oldest is
    /// dropped and counted in [`BufferedReader::dropped`].
    pub fn with_capacity(messages: usize) -> Self {
        Self {
            shared: Arc::new(Shared {
                capacity: messages.max(1),
                state: Mutex::default(),
                changed: Condvar::new(),
            }),
        }
    }

    fn state(&self) -> MutexGuard<'_, State> {
        let state = self.shared.state.lock();
        state.unwrap_or_else(PoisonError::into_inner)
    }

    /// The next message, waiting at most `timeout` for one, or forever if `None`.
    ///
    /// Returns `None` if the timeout ran out, or the notifier has stopped and every
    /// message was read. [`BufferedReader::is_stopped`] tells which.
    pub fn recv(&self, timeout: Option<Duration>) -> Option<Message> {
        // A timeout too long to represent is the same as none.
        let deadline = timeout.and_then(|t| Instant::now().checked_add(t));
        let mut state = self.state();
        loop {
            if let Some(msg) = state.messages.pop_front() {
                return Some(msg);
            }
            if state.stopped {
                return None;
            }
            let changed = &self.shared.changed;
            state = match deadline.map(|d| d.saturating_duration_since(Instant::now())) {
                Some(Duration::ZERO) => return None,
                Some(remaining) => {
                    changed
                        .wait_timeout(state, remaining)
                        .unwrap_or_else(PoisonError::into_inner)
                        .0
                }
                None => changed.wait(state).unwrap_or_else(PoisonError::into_inner),
            };
        }
    }

    /// The next message, or `None` once the notifier has stopped and every message was
    /// read. Works in any async runtime. Dropping the future loses no message.
    pub async fn recv_async(&self) -> Option<Message> {
        poll_fn(|context| {
            let mut state = self.state();
            if let Some(msg) = state.messages.pop_front() {
                return Poll::Ready(Some(msg));
            }
            if state.stopped {
                return Poll::Ready(None);
            }
            if !state.wakers.iter().any(|w| w.will_wake(context.waker())) {
                state.wakers.push(context.waker().clone());
            }
            Poll::Pending
        })
        .await
    }

    /// The messages as a [`Stream`](futures_util::Stream), which ends when the notifier
    /// has stopped.
    #[cfg(feature = "futures")]
    pub fn stream(&self) -> futures_util::stream::BoxStream<'_, Message> {
        Box::pin(futures_util::stream::unfold(self, |reader| async move {
            Some((reader.recv_async().await?, reader))
        }))
    }

    /// How many messages are waiting.
    pub fn len(&self) -> usize {
        self.state().messages.len()
    }

    /// Whether no message is waiting.
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// How many messages were dropped because the queue was full.
    pub fn dropped(&self) -> u64 {
        self.state().dropped
    }

    /// Whether the notifier has stopped, so that no more messages will come.
    pub fn is_stopped(&self) -> bool {
        self.state().stopped
    }

    /// Changes the state and wakes everyone who waits for that.
    fn change(&self, f: impl FnOnce(&mut State)) {
        let mut state = self.state();
        f(&mut state);
        let wakers = std::mem::take(&mut state.wakers);
        drop(state);
        self.shared.changed.notify_all();
        wakers.into_iter().for_each(Waker::wake);
    }
}

impl Default for BufferedReader {
    fn default() -> Self {
        Self::new()
    }
}

impl Listener for BufferedReader {
    fn on_message(&mut self, msg: &Message) {
        let capacity = self.shared.capacity;
        self.change(|state| {
            if state.messages.len() >= capacity {
                state.messages.pop_front();
                if state.dropped == 0 {
                    log::warn!("a BufferedReader is full, dropping the oldest messages");
                }
                state.dropped += 1;
            }
            state.messages.push_back(msg.clone());
        });
    }

    fn stop(&mut self) -> Result<()> {
        self.change(|state| state.stopped = true);
        Ok(())
    }
}
