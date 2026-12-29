//! The thread that has the adapter, and how others talk to it.

use std::fmt;
use std::sync::atomic::{AtomicBool, AtomicU8, Ordering};
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender, SyncSender};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use crate::wire::{Queue, lock};
use crate::{BusStats, Channel, Direction, Error, ErrorKind, Message, Result, Timestamp};

/// The shortest time to wait for the adapter to be free: it is listening most of the time,
/// and looks for something to send only now and then.
const MIN_WAIT: Duration = Duration::from_millis(100);

// What became of a request.
const WAITING: u8 = 0;
const STARTED: u8 = 1;
const CANCELLED: u8 = 2;

/// Uses an adapter. All of it happens in one thread.
///
/// An error of the kind [`ErrorKind::Closed`] ends that thread.
pub(super) trait Driver: Send + 'static {
    type Request: Send + 'static;
    type Event: Send + 'static;

    /// Sends something. Until it is on the bus, or as close to that as the adapter can tell.
    fn transmit(&mut self, request: &Self::Request, out: &Sink<Self::Event>) -> Result<()>;

    /// Receives for a few milliseconds.
    fn listen(&mut self, out: &Sink<Self::Event>) -> Result<()>;

    fn close(&mut self) {}
}

/// Where received messages go.
pub(super) struct Sink<E> {
    queue: Arc<Queue<E>>,
    channel: Channel,
    receive_own_messages: bool,
}

impl<E> Sink<E> {
    pub(super) fn received(&self, event: E, time: Timestamp) {
        self.queue
            .push(Message::new(event, time).with_channel(self.channel.clone()));
    }

    /// What was sent just now. Only passed on if that was asked for.
    pub(super) fn sent(&self, event: impl FnOnce() -> E) {
        if self.receive_own_messages {
            let msg = Message::now(event()).with_channel(self.channel.clone());
            self.queue.push(msg.with_direction(Direction::Tx));
        }
    }
}

struct Request<R> {
    what: R,
    state: Arc<AtomicU8>,
    done: SyncSender<Result<()>>,
}

pub(super) struct Worker<R, E> {
    queue: Arc<Queue<E>>,
    requests: Mutex<Sender<Request<R>>>,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl<R, E> fmt::Debug for Worker<R, E> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Worker").finish_non_exhaustive()
    }
}

impl<R: Send + 'static, E: Send + 'static> Worker<R, E> {
    pub(super) fn start(
        interface: &'static str,
        channel: &str,
        receive_own_messages: bool,
        driver: impl Driver<Request = R, Event = E>,
    ) -> Result<Self> {
        let queue = Arc::new(Queue::new(interface));
        let stop = Arc::<AtomicBool>::default();
        let (sender, receiver) = mpsc::channel();
        let sink = Sink {
            queue: Arc::clone(&queue),
            channel: channel.into(),
            receive_own_messages,
        };
        let thread = thread::Builder::new()
            .name(format!("canbus-{interface}"))
            .spawn({
                let stop = Arc::clone(&stop);
                move || run(driver, &receiver, &sink, &stop)
            })
            .map_err(|e| {
                let message = format!("{interface}: can't start a thread: {e}");
                Error::new(ErrorKind::Initialization, message).with_source(e)
            })?;
        Ok(Self {
            queue,
            requests: Mutex::new(sender),
            stop,
            thread: Some(thread),
        })
    }

    /// Sends something, and waits until it was. The timeout is only for how long the adapter
    /// is busy with other things.
    pub(super) fn send(&self, what: R, timeout: Option<Duration>) -> Result<()> {
        self.queue.check_open()?;
        let state = Arc::new(AtomicU8::new(WAITING));
        let (done, result) = mpsc::sync_channel(1);
        let request = Request {
            what,
            state: Arc::clone(&state),
            done,
        };
        let ended = || {
            let closed = self.queue.check_open().err();
            closed.unwrap_or_else(|| Error::new(ErrorKind::Closed, "the bus is closed"))
        };
        lock(&self.requests).send(request).map_err(|_| ended())?;
        let answer = match timeout {
            None => result.recv().ok(),
            Some(timeout) => match result.recv_timeout(timeout.max(MIN_WAIT)) {
                Ok(answer) => Some(answer),
                Err(RecvTimeoutError::Disconnected) => None,
                Err(RecvTimeoutError::Timeout) => {
                    let cancelled = state.compare_exchange(
                        WAITING,
                        CANCELLED,
                        Ordering::SeqCst,
                        Ordering::SeqCst,
                    );
                    if cancelled.is_ok() {
                        return Err(Error::new(ErrorKind::Timeout, "the adapter is busy"));
                    }
                    result.recv().ok()
                }
            },
        };
        answer.unwrap_or_else(|| Err(ended()))
    }

    pub(super) fn recv(&self, timeout: Option<Duration>) -> Result<Option<Message<E>>> {
        self.queue.pop(timeout)
    }

    pub(super) fn recv_batch(
        &self,
        messages: &mut Vec<Message<E>>,
        max: usize,
        timeout: Option<Duration>,
    ) -> Result<usize> {
        self.queue.pop_batch(messages, max, timeout)
    }

    pub(super) fn stats(&self) -> BusStats {
        self.queue.stats()
    }
}

impl<R, E> Drop for Worker<R, E> {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

fn run<D: Driver>(
    mut driver: D,
    requests: &Receiver<Request<D::Request>>,
    out: &Sink<D::Event>,
    stop: &AtomicBool,
) {
    while !stop.load(Ordering::Relaxed) {
        let result = match requests.try_recv() {
            Err(_) => driver.listen(out),
            Ok(request) => {
                let started = request.state.compare_exchange(
                    WAITING,
                    STARTED,
                    Ordering::SeqCst,
                    Ordering::SeqCst,
                );
                if started.is_err() {
                    continue;
                }
                let result = driver.transmit(&request.what, out);
                let closed = match &result {
                    Err(e) if e.kind() == ErrorKind::Closed => Err(e.message().to_owned()),
                    _ => Ok(()),
                };
                if let Err(why) = &closed {
                    out.queue.close(why.clone());
                }
                // The other side waits for it, and is only gone if it panicked.
                let _ = request.done.send(result);
                if closed.is_err() {
                    return;
                }
                Ok(())
            }
        };
        match result {
            Ok(()) => {}
            Err(e) if e.kind() == ErrorKind::Closed => {
                return out.queue.close(e.message().to_owned());
            }
            Err(e) => out.queue.push_error(e),
        }
    }
    driver.close();
}
