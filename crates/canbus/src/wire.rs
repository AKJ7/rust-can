//! What backends share that talk to something over a stream of bytes: a queue that their
//! receiving thread fills, and writing with a timeout.

use std::collections::VecDeque;
use std::io::{self, Write};
use std::net::TcpStream;
use std::sync::{Condvar, Mutex, MutexGuard, PoisonError};
use std::time::{Duration, Instant};

use crate::{BusStats, Error, ErrorKind, Frame, Message, Result};

/// Received messages kept. When full, the oldest is dropped.
const RX_QUEUE_SIZE: usize = 65_536;
/// How long the rest of a command may take once its start was sent.
const FINISH_TIMEOUT: Duration = Duration::from_secs(10);

pub(crate) fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(PoisonError::into_inner)
}

/// What the receiving thread shares with the bus.
#[derive(Debug)]
pub(crate) struct Queue<F = Frame> {
    /// The backend, for what is logged.
    interface: &'static str,
    state: Mutex<QueueState<F>>,
    ready: Condvar,
}

#[derive(Debug)]
struct QueueState<F> {
    messages: VecDeque<Result<Message<F>>>,
    /// Why no more will arrive.
    closed: Option<String>,
    /// Messages that there was no room for.
    dropped: u64,
}

impl<F> Queue<F> {
    pub(crate) fn new(interface: &'static str) -> Self {
        Self {
            interface,
            state: Mutex::new(QueueState {
                messages: VecDeque::new(),
                closed: None,
                dropped: 0,
            }),
            ready: Condvar::new(),
        }
    }

    pub(crate) fn push(&self, msg: Message<F>) {
        self.put(Ok(msg));
    }

    /// Something that went wrong, but doesn't close the bus. Receiving returns it.
    pub(crate) fn push_error(&self, error: Error) {
        self.put(Err(error));
    }

    fn put(&self, msg: Result<Message<F>>) {
        let mut state = lock(&self.state);
        if state.messages.len() >= RX_QUEUE_SIZE {
            if state.dropped == 0 {
                log::warn!(
                    "{}: the receive queue is full, dropping the oldest messages",
                    self.interface
                );
            }
            if let Some(Ok(_)) = state.messages.pop_front() {
                state.dropped += 1;
            }
        }
        state.messages.push_back(msg);
        drop(state);
        self.ready.notify_one();
    }

    /// How many messages were dropped because the program was too slow.
    pub(crate) fn stats(&self) -> BusStats {
        BusStats::new().with_rx_dropped(lock(&self.state).dropped)
    }

    pub(crate) fn close(&self, why: String) {
        lock(&self.state).closed.get_or_insert(why);
        self.ready.notify_all();
    }

    pub(crate) fn check_open(&self) -> Result<()> {
        match &lock(&self.state).closed {
            Some(why) => Err(Error::new(ErrorKind::Closed, why.clone())),
            None => Ok(()),
        }
    }

    /// Messages received before the connection closed are still returned.
    pub(crate) fn pop(&self, timeout: Option<Duration>) -> Result<Option<Message<F>>> {
        self.pop_first(timeout).map(|(first, _)| first)
    }

    /// Adds what is there to `messages`, at most `max`, once there is something. For
    /// `Bus::recv_batch`, so `max` isn't 0.
    pub(crate) fn pop_batch(
        &self,
        messages: &mut Vec<Message<F>>,
        max: usize,
        timeout: Option<Duration>,
    ) -> Result<usize> {
        let (Some(first), mut state) = self.pop_first(timeout)? else {
            return Ok(0);
        };
        messages.push(first);
        let mut count = 1;
        // An error is left for the next call.
        while count < max && matches!(state.messages.front(), Some(Ok(_))) {
            messages.extend(state.messages.pop_front().and_then(Result::ok));
            count += 1;
        }
        Ok(count)
    }

    fn pop_first(&self, timeout: Option<Duration>) -> Result<Popped<'_, F>> {
        // A timeout too long to represent is the same as none.
        let deadline = timeout.and_then(|t| Instant::now().checked_add(t));
        let mut state = lock(&self.state);
        loop {
            if let Some(msg) = state.messages.pop_front() {
                return msg.map(|msg| (Some(msg), state));
            }
            if let Some(why) = &state.closed {
                return Err(Error::new(ErrorKind::Closed, why.clone()));
            }
            let in_time;
            (state, in_time) = wait_until(&self.ready, state, deadline);
            if !in_time {
                return Ok((None, state));
            }
        }
    }
}

/// The first message in a queue, and the queue, which is still locked.
type Popped<'a, F> = (Option<Message<F>>, MutexGuard<'a, QueueState<F>>);

/// Something to write to whose timeout can be set.
pub(crate) trait Output: Write + Send {
    /// `None` waits forever. Zero may not be allowed.
    fn set_timeout(&mut self, timeout: Option<Duration>) -> io::Result<()>;
}

impl Output for TcpStream {
    fn set_timeout(&mut self, timeout: Option<Duration>) -> io::Result<()> {
        self.set_write_timeout(timeout)
    }
}

pub(crate) fn is_timeout(e: &io::Error) -> bool {
    // Which one it is depends on the system.
    matches!(
        e.kind(),
        io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
    )
}

/// Writes a whole command, or nothing if the timeout runs out.
pub(crate) fn write_command(
    output: &mut (impl Output + ?Sized),
    command: &[u8],
    timeout: Option<Duration>,
) -> io::Result<()> {
    // Zero is not allowed, and means "don't wait" here.
    output.set_timeout(timeout.map(|t| t.max(Duration::from_millis(1))))?;
    let written = loop {
        match output.write(command) {
            Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
            other => break other?,
        }
    };
    if written == command.len() {
        return Ok(());
    }
    // Half a command would garble the next one.
    output.set_timeout(Some(FINISH_TIMEOUT))?;
    output
        .write_all(&command[written..])
        .map_err(|e| io::Error::new(io::ErrorKind::BrokenPipe, e))
}

/// Waits for a condition no longer than until a deadline. Returns whether there is still
/// time.
pub(crate) fn wait_until<'a, T>(
    condition: &Condvar,
    guard: MutexGuard<'a, T>,
    deadline: Option<Instant>,
) -> (MutexGuard<'a, T>, bool) {
    let Some(deadline) = deadline else {
        let guard = condition.wait(guard);
        return (guard.unwrap_or_else(PoisonError::into_inner), true);
    };
    let remaining = deadline.saturating_duration_since(Instant::now());
    if remaining.is_zero() {
        return (guard, false);
    }
    let result = condition.wait_timeout(guard, remaining);
    (result.unwrap_or_else(PoisonError::into_inner).0, true)
}
