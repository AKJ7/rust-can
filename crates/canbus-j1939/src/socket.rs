//! [`J1939`]: a node on a bus.

use alloc::collections::{BTreeMap, VecDeque};
use alloc::string::ToString as _;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;
use core::sync::atomic::{AtomicBool, Ordering};
use core::time::Duration;
use std::sync::{Condvar, Mutex, MutexGuard, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::Instant;

use canbus_core::{Bus, Direction, Error, ErrorKind, Filter, Result};

use crate::{Assurance, Config, Event, Group, J1939Error, J1939Message, Name, Node, Pgn, SendId};

/// How long the thread waits for a frame before it looks whether to stop.
const POLL: Duration = Duration::from_millis(50);
/// How many received messages are kept.
const QUEUE_SIZE: usize = 16_384;

/// A node on a bus: it claims an address, and sends and receives messages.
///
/// - **A thread** receives from the bus, and answers the other nodes in time. It ends when
///   this is dropped.
/// - **The bus** may be an `Arc<dyn Bus>`, to also send on it in other ways. But don't
///   receive from it: a message goes to only one caller. Its filters are replaced.
/// - **Several threads** can send and receive at once. Each received message goes to one.
/// - **If another node takes the address,** and no other is free, sending fails with
///   [`J1939Error::NoAddress`]. Messages for every node are still received.
#[derive(Debug)]
pub struct J1939 {
    shared: Arc<Shared>,
    thread: Option<JoinHandle<()>>,
}

/// What a node missed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub struct Stats {
    /// Messages dropped because [`J1939::recv`] wasn't called often enough. The oldest go
    /// first, once 16384 are waiting.
    pub dropped: u64,
    /// Messages of more than 8 bytes that didn't arrive completely.
    pub incomplete: u64,
}

struct Shared {
    bus: Arc<dyn Bus>,
    /// What the node's time counts from.
    start: Instant,
    stop: AtomicBool,
    state: Mutex<State>,
    changed: Condvar,
}

struct State {
    node: Node,
    received: VecDeque<(J1939Message, Option<Assurance>)>,
    /// How sending went, for the threads that wait for it.
    results: BTreeMap<SendId, Result<()>>,
    /// An error of the bus that no call has returned yet.
    error: Option<Error>,
    closed: bool,
    cannot_claim: bool,
    stats: Stats,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Shared")
            .field("bus", self.bus.info())
            .field("node", &self.lock().node)
            .finish_non_exhaustive()
    }
}

impl J1939 {
    /// Starts a node on a bus. If the configuration has an address, this returns once it, or
    /// a free one instead, is claimed, which takes at least 250 ms.
    ///
    /// # Errors
    ///
    /// - [`ErrorKind::InvalidInput`] if the configuration is invalid.
    /// - [`ErrorKind::Operation`] if the address is taken, or the bus fails.
    /// - Those of [`Bus::send`].
    pub fn open(bus: impl Into<Arc<dyn Bus>>, name: Name, config: Config) -> Result<Self> {
        let wants_address = config.address.is_some();
        let node = Node::new(name, config)?;
        let bus = bus.into();
        bus.set_filters(&[Filter::extended(0, 0)])?;
        let shared = Arc::new(Shared {
            bus,
            start: Instant::now(),
            stop: AtomicBool::new(false),
            state: Mutex::new(State {
                node,
                received: VecDeque::new(),
                results: BTreeMap::new(),
                error: None,
                closed: false,
                cannot_claim: false,
                stats: Stats::default(),
            }),
            changed: Condvar::new(),
        });
        let thread = thread::Builder::new()
            .name("canbus-j1939".to_string())
            .spawn({
                let shared = Arc::clone(&shared);
                move || shared.run()
            })
            .map_err(|e| {
                Error::new(ErrorKind::Initialization, "can't start a thread").with_source(e)
            })?;
        // From here on, dropping it stops the thread.
        let this = Self {
            shared,
            thread: Some(thread),
        };
        if wants_address {
            this.await_claim()?;
        }
        Ok(this)
    }

    /// Claims another address, for example after a [`Pgn::COMMANDED_ADDRESS`], and waits for
    /// it. Messages being sent are given up.
    ///
    /// # Errors
    ///
    /// Those of [`J1939::open`].
    pub fn claim(&self, address: u8) -> Result<()> {
        let mut state = self.shared.lock();
        state.cannot_claim = false;
        state.node.claim(address, self.shared.now())?;
        drop(state);
        self.await_claim()
    }

    fn await_claim(&self) -> Result<()> {
        self.shared.transmit();
        let mut state = self.shared.lock();
        loop {
            if state.node.address().is_some() {
                return Ok(());
            }
            if state.cannot_claim {
                let why = "another node has the address";
                return Err(
                    Error::new(ErrorKind::Operation, why).with_source(J1939Error::NoAddress)
                );
            }
            state.check()?;
            state = self.shared.wait(state, None);
        }
    }

    /// The node's address. `None` while it has none.
    pub fn address(&self) -> Option<u8> {
        self.shared.lock().node.address()
    }

    /// The other nodes that were seen claiming an address. To hear of all, call
    /// [`J1939::request`] with [`Pgn::ADDRESS_CLAIMED`] and give them time to answer.
    pub fn others(&self) -> Vec<(u8, Name)> {
        self.shared.lock().node.others().collect()
    }

    /// What was missed so far.
    pub fn stats(&self) -> Stats {
        self.shared.lock().stats
    }

    /// Sends a message, and returns when it is sent.
    ///
    /// With more than 8 bytes to one node, that is when the node has confirmed it. To every
    /// node, it takes [`Config::broadcast_interval`] for every 7 bytes, up to 13 s.
    ///
    /// # Errors
    ///
    /// - [`ErrorKind::InvalidInput`] if something is wrong with the message.
    /// - [`ErrorKind::Timeout`] if the other node doesn't answer, or the bus doesn't accept
    ///   a frame in time.
    /// - [`ErrorKind::Operation`] if this node has no address, or the other gives up. The
    ///   source is a [`J1939Error`].
    /// - Those of [`Bus::send`].
    pub fn send(&self, message: &J1939Message) -> Result<()> {
        self.send_with(|node| node.send(message))
    }

    /// Sends several parameter groups in one CAN FD frame (J1939-22), to one node, or to all with
    /// `None`. They need 4 bytes each, and with these at most 64.
    ///
    /// # Errors
    ///
    /// Those of [`J1939::send`].
    pub fn send_groups(
        &self,
        destination: Option<u8>,
        priority: u8,
        groups: &[Group],
    ) -> Result<()> {
        self.send_with(|node| node.send_groups(destination, priority, groups))
    }

    /// Starts sending, without waiting. [`J1939::sent`] has the result later.
    #[cfg(feature = "isobus")]
    pub(crate) fn start_send(&self, message: &J1939Message) -> Result<SendId> {
        let mut state = self.shared.lock();
        if state.closed {
            return Err(closed());
        }
        let id = state.node.send(message)?;
        drop(state);
        self.shared.transmit();
        Ok(id)
    }

    /// The result, once there is one.
    #[cfg(feature = "isobus")]
    pub(crate) fn sent(&self, id: SendId) -> Option<Result<()>> {
        self.shared.lock().results.remove(&id)
    }

    fn send_with(&self, send: impl FnOnce(&mut Node) -> Result<SendId, J1939Error>) -> Result<()> {
        let mut state = self.shared.lock();
        if state.closed {
            return Err(closed());
        }
        let id = send(&mut state.node)?;
        loop {
            drop(state);
            // The thread does this too, but may be waiting for a frame.
            self.shared.transmit();
            state = self.shared.lock();
            if let Some(result) = state.results.remove(&id) {
                return result;
            }
            if state.closed {
                return Err(closed());
            }
            // The thread handles what is overdue, so don't wait for that in a tight loop.
            let now = self.shared.now();
            let next = state.node.next_wakeup().map(|t| t.saturating_sub(now));
            let next = next.map(|t| t.max(Duration::from_millis(1)));
            state = self.shared.wait(state, next);
        }
    }

    /// Asks one node, or all with `None`, for a parameter group. The answer is a message
    /// for [`J1939::recv`].
    ///
    /// # Errors
    ///
    /// Those of [`J1939::send`].
    pub fn request(&self, pgn: Pgn, destination: Option<u8>) -> Result<()> {
        self.send(&J1939Message::request(pgn, destination))
    }

    /// Receives the next message for this node or every node, waiting at most `timeout`, or
    /// forever with `None`. `Ok(None)` means that the timeout ran out.
    ///
    /// Address claims and the frames of the transport protocol are not among them. Messages
    /// that didn't arrive completely are only counted, in [`J1939::stats`].
    ///
    /// # Errors
    ///
    /// Those of [`Bus::recv`]. Unless it is [`ErrorKind::Closed`], receiving goes on.
    pub fn recv(&self, timeout: Option<Duration>) -> Result<Option<J1939Message>> {
        let received = self.recv_with_assurance(timeout)?;
        Ok(received.map(|(message, _)| message))
    }

    /// Like [`J1939::recv`], with the assurance data that J1939-22 messages can have.
    /// [`J1939::recv`] drops these. Neither checks them.
    ///
    /// # Errors
    ///
    /// Those of [`J1939::recv`].
    pub fn recv_with_assurance(
        &self,
        timeout: Option<Duration>,
    ) -> Result<Option<(J1939Message, Option<Assurance>)>> {
        // A timeout too long to represent is the same as none.
        let deadline = timeout.and_then(|t| Instant::now().checked_add(t));
        let mut state = self.shared.lock();
        loop {
            if let Some(message) = state.received.pop_front() {
                return Ok(Some(message));
            }
            state.check()?;
            let left = deadline.map(|d| d.saturating_duration_since(Instant::now()));
            if left == Some(Duration::ZERO) {
                return Ok(None);
            }
            state = self.shared.wait(state, left);
        }
    }
}

impl Drop for J1939 {
    fn drop(&mut self) {
        self.shared.stop.store(true, Ordering::Relaxed);
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

fn closed() -> Error {
    Error::new(ErrorKind::Closed, "the bus was closed")
}

impl State {
    /// The bus's error, if there is one to report.
    fn check(&mut self) -> Result<()> {
        match self.error.take() {
            Some(e) => Err(e),
            None if self.closed => Err(closed()),
            None => Ok(()),
        }
    }

    fn push(&mut self, message: J1939Message, assurance: Option<Assurance>) {
        if self.received.len() >= QUEUE_SIZE {
            self.received.pop_front();
            self.stats.dropped += 1;
        }
        self.received.push_back((message, assurance));
    }

    fn handle_events(&mut self) {
        while let Some(event) = self.node.poll_event() {
            match event {
                Event::AddressClaimed(_) | Event::AddressLost => self.cannot_claim = false,
                Event::CannotClaim => self.cannot_claim = true,
                Event::Sent(id) => {
                    self.results.insert(id, Ok(()));
                }
                Event::SendFailed(id, e) => {
                    self.results.insert(id, Err(e.into()));
                }
                Event::Received(message) => self.push(message, None),
                Event::ReceivedWithAssurance(message, assurance) => {
                    self.push(message, Some(assurance));
                }
                Event::ReceiveFailed { .. } => self.stats.incomplete += 1,
            }
        }
    }
}

impl Shared {
    fn lock(&self) -> MutexGuard<'_, State> {
        self.state.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn now(&self) -> Duration {
        self.start.elapsed()
    }

    fn wait<'a>(
        &self,
        state: MutexGuard<'a, State>,
        timeout: Option<Duration>,
    ) -> MutexGuard<'a, State> {
        if let Some(timeout) = timeout {
            let result = self.changed.wait_timeout(state, timeout);
            result.unwrap_or_else(PoisonError::into_inner).0
        } else {
            let result = self.changed.wait(state);
            result.unwrap_or_else(PoisonError::into_inner)
        }
    }

    /// The thread.
    fn run(&self) {
        while !self.stop.load(Ordering::Relaxed) {
            self.transmit();
            // Only when no frame is waiting in the bus is it certain that an answer didn't
            // come. A busy bus is never quiet for long, so don't wait for that.
            let now = self.now();
            let result = match self.bus.recv(Some(Duration::ZERO)) {
                Ok(None) => {
                    let mut state = self.lock();
                    state.node.on_timeout(now);
                    state.handle_events();
                    let next = state.node.next_wakeup();
                    drop(state);
                    self.changed.notify_all();
                    let wait = next.map_or(POLL, |t| t.saturating_sub(self.now()).min(POLL));
                    self.bus.recv(Some(wait))
                }
                other => other,
            };
            match result {
                // Not the frames sent here, if the bus reports those.
                Ok(Some(msg)) if msg.direction == Direction::Rx => {
                    let mut state = self.lock();
                    state.node.on_frame(&msg.frame, self.now());
                    state.handle_events();
                    drop(state);
                    self.changed.notify_all();
                }
                Ok(_) => {}
                Err(e) => {
                    let closed = e.kind() == ErrorKind::Closed;
                    let mut state = self.lock();
                    state.closed = closed;
                    state.error = Some(e);
                    drop(state);
                    self.changed.notify_all();
                    if closed {
                        return;
                    }
                    // Don't spin on a driver that keeps failing.
                    thread::sleep(POLL);
                }
            }
        }
    }

    /// Sends the frames that are due.
    fn transmit(&self) {
        loop {
            // Held while sending, so that frames keep their order.
            let mut state = self.lock();
            let Some(frame) = state.node.poll_transmit(self.now()) else {
                return;
            };
            let timeout = state.node.config().send_timeout;
            if let Err(e) = self.bus.send(&frame, Some(timeout)) {
                match state.node.on_send_error(self.now()) {
                    Some(id) => {
                        state.results.insert(id, Err(e));
                    }
                    None => state.error = Some(e),
                }
            }
            state.handle_events();
            self.changed.notify_all();
        }
    }
}
