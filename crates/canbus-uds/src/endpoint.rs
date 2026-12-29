//! [`Endpoint`]: several control units on one bus.

use alloc::collections::VecDeque;
use alloc::string::ToString as _;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;
use core::sync::atomic::{AtomicBool, Ordering};
use core::time::Duration;
use std::sync::{Condvar, Mutex, MutexGuard, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::Instant;

use canbus_core::{Bus, Direction, Error, ErrorKind, ExtendedId, Id, StandardId};
use canbus_isotp::{Address, Config, Event, Link};

use crate::error::{Result, UdsError};
use crate::exchange::{Exchange, Step, Timing};
use crate::message::{Request, Response};
use crate::transport::Transport;

/// Where all control units with 11-bit identifiers receive.
pub const FUNCTIONAL: Id = match StandardId::new(0x7DF) {
    Some(id) => Id::Standard(id),
    None => unreachable!(),
};
/// Where all control units with 29-bit identifiers receive, from the tester `0xF1`.
pub const FUNCTIONAL_EXTENDED: Id = match ExtendedId::new(0x18DB_33F1) {
    Some(id) => Id::Extended(id),
    None => unreachable!(),
};

/// How long the thread waits for a frame before it looks whether to stop.
const POLL: Duration = Duration::from_millis(50);
/// How many messages each connection keeps.
const QUEUE_SIZE: usize = 1024;

/// Connections to several control units on one bus, and requests to all of them at once.
///
/// - **A thread** receives, and hands each frame to the connection it belongs to. It ends when
///   this and all connections are dropped.
/// - **The bus** may be an `Arc<dyn Bus>`, to also send on it in other ways. But don't receive
///   from it: a message goes to only one caller. Its filters are replaced.
///
/// ```no_run
/// use canbus::id;
/// use canbus_isotp::{Address, Config};
/// use canbus_uds::{Client, Endpoint, FUNCTIONAL, Request, Session, Timing};
///
/// let endpoint = Endpoint::new(canbus::open("socketcan:can0".parse()?)?)?;
/// let connect = |tx, rx| -> canbus::Result<_> {
///     let address = Address::normal(id::standard(tx)?, id::standard(rx)?);
///     Ok(Client::new(endpoint.connect(address, Config::default())?))
/// };
/// let engine = connect(0x7E0, 0x7E8)?;
/// let gearbox = connect(0x7E1, 0x7E9)?;
///
/// let request = Request::SessionControl(Session::EXTENDED);
/// for answer in endpoint.request_all(FUNCTIONAL, &request, Timing::default())? {
///     println!("{:?}: {:?}", answer.address.rx(), answer.response);
/// }
/// println!("{:02X?} {:02X?}", engine.read_data(0xF190)?, gearbox.read_data(0xF190)?);
/// # Ok::<(), canbus::Error>(())
/// ```
#[derive(Debug)]
pub struct Endpoint {
    thread: Arc<Thread>,
}

/// One connection of an [`Endpoint`], for a [`Client`](crate::Client). Dropping it ends it.
#[derive(Debug)]
pub struct Connection {
    thread: Arc<Thread>,
    key: u64,
    address: Address,
}

/// What a control unit answered to a request for all.
#[derive(Debug)]
#[non_exhaustive]
pub struct Answer {
    /// The connection to it.
    pub address: Address,
    /// Its answer, or why it refused.
    pub response: Result<Response>,
}

/// Runs the connections, until the last owner is gone.
#[derive(Debug)]
struct Thread {
    shared: Arc<Shared>,
    handle: Mutex<Option<JoinHandle<()>>>,
}

struct Shared {
    bus: Arc<dyn Bus>,
    /// What the time of the links counts from.
    start: Instant,
    stop: AtomicBool,
    state: Mutex<State>,
    changed: Condvar,
}

#[derive(Default)]
struct State {
    slots: Vec<Slot>,
    next_key: u64,
    closed: bool,
}

struct Slot {
    key: u64,
    link: Link,
    received: VecDeque<Result<Vec<u8>>>,
    /// How sending went.
    sent: Option<Result<()>>,
    /// Takes the messages that belong to it, for a request to all.
    collector: Option<Exchange>,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Shared")
            .field("bus", self.bus.info())
            .field("connections", &self.lock().slots.len())
            .finish_non_exhaustive()
    }
}

fn closed() -> UdsError {
    Error::new(ErrorKind::Closed, "the bus was closed").into()
}

impl Endpoint {
    /// Uses a bus, without any connection yet.
    ///
    /// # Errors
    ///
    /// [`UdsError::Transport`] if there can be no thread.
    pub fn new(bus: impl Into<Arc<dyn Bus>>) -> Result<Self> {
        let shared = Arc::new(Shared {
            bus: bus.into(),
            start: Instant::now(),
            stop: AtomicBool::new(false),
            state: Mutex::default(),
            changed: Condvar::new(),
        });
        let handle = thread::Builder::new()
            .name("canbus-uds-endpoint".to_string())
            .spawn({
                let shared = Arc::clone(&shared);
                move || shared.run()
            })
            .map_err(|e| {
                Error::new(ErrorKind::Initialization, "can't start a thread").with_source(e)
            })?;
        let handle = Mutex::new(Some(handle));
        let thread = Arc::new(Thread { shared, handle });
        Ok(Self { thread })
    }

    /// Adds a connection.
    ///
    /// # Errors
    ///
    /// - [`UdsError::Invalid`] if there is one with this address already.
    /// - [`UdsError::Transport`] if the configuration is invalid, asks for CAN FD on a classic
    ///   bus, or the bus rejects the filters.
    pub fn connect(&self, address: Address, config: Config) -> Result<Connection> {
        let shared = &self.thread.shared;
        shared.check_format(&config)?;
        let link = Link::new(address, config)?;
        let mut state = shared.lock();
        if state
            .slots
            .iter()
            .any(|slot| *slot.link.address() == address)
        {
            return Err(UdsError::invalid(
                "there already is a connection with this address",
            ));
        }
        let key = state.next_key;
        state.next_key += 1;
        state.slots.push(Slot {
            key,
            link,
            received: VecDeque::new(),
            sent: None,
            collector: None,
        });
        if let Err(e) = shared.set_filters(&state) {
            state.slots.pop();
            return Err(e);
        }
        drop(state);
        Ok(Connection {
            thread: Arc::clone(&self.thread),
            key,
            address,
        })
    }

    /// Sends a request to all control units at once, such as to [`FUNCTIONAL`], and returns
    /// what those with a connection here answered. It has to fit into one frame.
    ///
    /// This waits as long as [`Timing::p2`] says, as nobody knows how many will answer, and
    /// longer for those that ask for it. Control units keep silent if they don't know the
    /// service. While this runs, don't ask one of them for the same.
    ///
    /// # Errors
    ///
    /// - [`UdsError::Invalid`] if the request can't be sent like this.
    /// - [`UdsError::Transport`] if sending fails.
    pub fn request_all(
        &self,
        to: impl Into<Id>,
        request: &Request,
        timing: Timing,
    ) -> Result<Vec<Answer>> {
        self.collect(to.into(), &request.encode()?, timing)
    }

    /// Sends a request to all control units at once that asks for no positive response, and
    /// returns who refused within [`Timing::refusal`].
    ///
    /// # Errors
    ///
    /// Those of [`Endpoint::request_all`].
    pub fn request_all_without_response(
        &self,
        to: impl Into<Id>,
        request: &Request,
        timing: Timing,
    ) -> Result<Vec<Answer>> {
        self.collect(to.into(), &request.encode_without_response()?, timing)
    }

    fn collect(&self, to: Id, request: &[u8], timing: Timing) -> Result<Vec<Answer>> {
        let shared = &self.thread.shared;
        // A control unit that is busy isn't asked again, as that would ask all.
        let timing = timing.with_busy(Duration::ZERO, 0);
        let mut state = shared.lock();
        if state.closed {
            return Err(closed());
        }
        if state.slots.iter().any(|slot| slot.collector.is_some()) {
            return Err(UdsError::invalid("another request to all is still running"));
        }
        // Sent as the first connection would, but for the identifier.
        let config = state.slots.first().map(|slot| slot.link.config().clone());
        let config = config.unwrap_or_default();
        let send_timeout = config.send_timeout;
        let mut link = Link::new(Address::normal(to, to), config)?;
        link.send(request).map_err(Error::from)?;
        let frame = link.poll_transmit(shared.now());
        if link.is_sending() {
            return Err(UdsError::invalid(
                "a request to all has to fit into one frame",
            ));
        }
        // Before sending, as answers may come at once.
        let now = shared.now();
        for slot in &mut state.slots {
            let mut exchange = Exchange::new(request, timing, now);
            exchange.sent(now);
            slot.collector = Some(exchange);
        }
        if let Some(frame) = frame {
            if let Err(e) = shared.bus.send(&frame, Some(send_timeout)) {
                state
                    .slots
                    .iter_mut()
                    .for_each(|slot| slot.collector = None);
                return Err(e.into());
            }
        }
        let mut answers = Vec::new();
        loop {
            let now = shared.now();
            let mut until = None;
            for slot in &mut state.slots {
                let Some(exchange) = &mut slot.collector else {
                    continue;
                };
                let result = match exchange.poll(now) {
                    Step::Wait(time) => {
                        until = Some(until.map_or(time, |u: Duration| u.min(time)));
                        continue;
                    }
                    // Requests are not repeated here.
                    Step::Send => Ok(None),
                    Step::Done(result) => result,
                };
                slot.collector = None;
                let response = match result {
                    // This one had nothing to say.
                    Ok(None) | Err(UdsError::Timeout) => continue,
                    Ok(Some(message)) => Response::decode(&message),
                    Err(e) => Err(e),
                };
                let address = *slot.link.address();
                answers.push(Answer { address, response });
            }
            let Some(until) = until else {
                return Ok(answers);
            };
            if state.closed {
                state
                    .slots
                    .iter_mut()
                    .for_each(|slot| slot.collector = None);
                return Err(closed());
            }
            state = shared.wait(state, until.saturating_sub(now));
        }
    }
}

impl Connection {
    /// The addresses.
    pub fn address(&self) -> &Address {
        &self.address
    }
}

impl Transport for Connection {
    fn send(&mut self, message: &[u8]) -> Result<()> {
        let shared = &self.thread.shared;
        let mut state = shared.lock();
        if state.closed {
            return Err(closed());
        }
        let slot = state.slot(self.key)?;
        slot.sent = None;
        slot.link.send(message).map_err(Error::from)?;
        loop {
            // The thread does this too, but may be waiting for a frame.
            shared.transmit(&mut state);
            if let Some(result) = state.slot(self.key)?.sent.take() {
                return result;
            }
            if state.closed {
                return Err(closed());
            }
            state = shared.wait(state, POLL);
        }
    }

    fn recv(&mut self, timeout: Option<Duration>) -> Result<Option<Vec<u8>>> {
        let shared = &self.thread.shared;
        // A timeout too long to represent is the same as none.
        let deadline = timeout.and_then(|t| Instant::now().checked_add(t));
        let mut state = shared.lock();
        loop {
            if let Some(message) = state.slot(self.key)?.received.pop_front() {
                return message.map(Some);
            }
            if state.closed {
                return Err(closed());
            }
            let left = deadline.map(|d| d.saturating_duration_since(Instant::now()));
            if left == Some(Duration::ZERO) {
                return Ok(None);
            }
            state = shared.wait(state, left.unwrap_or(Duration::from_secs(1)));
        }
    }
}

impl Drop for Connection {
    fn drop(&mut self) {
        let mut state = self.thread.shared.lock();
        state.slots.retain(|slot| slot.key != self.key);
        if !state.slots.is_empty() {
            // With too wide filters, it only receives more than it needs.
            let _ = self.thread.shared.set_filters(&state);
        }
    }
}

impl Drop for Thread {
    fn drop(&mut self) {
        self.shared.stop.store(true, Ordering::Relaxed);
        let handle = self
            .handle
            .get_mut()
            .unwrap_or_else(PoisonError::into_inner);
        if let Some(handle) = handle.take() {
            // It doesn't panic.
            let _ = handle.join();
        }
    }
}

impl State {
    fn slot(&mut self, key: u64) -> Result<&mut Slot> {
        let slot = self.slots.iter_mut().find(|slot| slot.key == key);
        slot.ok_or_else(closed)
    }
}

impl Slot {
    fn handle_events(&mut self, now: Duration) {
        while let Some(event) = self.link.poll_event() {
            match event {
                Event::Sent => self.sent = Some(Ok(())),
                Event::SendFailed(e) => self.sent = Some(Err(Error::from(e).into())),
                Event::Received(message) => {
                    let taken = self
                        .collector
                        .as_mut()
                        .is_some_and(|c| c.on_message(&message, now));
                    if !taken {
                        self.keep(Ok(message));
                    }
                }
                Event::ReceiveFailed(e) => self.keep(Err(Error::from(e).into())),
                // It has no others so far.
                _ => {}
            }
        }
    }

    fn keep(&mut self, message: Result<Vec<u8>>) {
        if self.received.len() == QUEUE_SIZE {
            self.received.pop_front();
        }
        self.received.push_back(message);
    }
}

impl Shared {
    fn lock(&self) -> MutexGuard<'_, State> {
        self.state.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn now(&self) -> Duration {
        self.start.elapsed()
    }

    fn wait<'a>(&self, state: MutexGuard<'a, State>, time: Duration) -> MutexGuard<'a, State> {
        let result = self.changed.wait_timeout(state, time);
        result.unwrap_or_else(PoisonError::into_inner).0
    }

    fn check_format(&self, config: &Config) -> Result<()> {
        let protocol = self.bus.info().protocol;
        if config.format != canbus_isotp::Format::Classic && protocol < canbus_core::Protocol::Fd {
            return Err(UdsError::invalid(
                "CAN FD frames can't be sent on a classic bus",
            ));
        }
        Ok(())
    }

    fn set_filters(&self, state: &State) -> Result<()> {
        let filters: Vec<_> = state
            .slots
            .iter()
            .map(|s| s.link.address().filter())
            .collect();
        Ok(self.bus.set_filters(&filters)?)
    }

    /// Sends the frames that are due, one for each connection. The state stays locked, so that
    /// frames keep their order. Returns whether there were any.
    fn transmit(&self, state: &mut State) -> bool {
        let mut any = false;
        for slot in &mut state.slots {
            let now = self.now();
            if let Some(frame) = slot.link.poll_transmit(now) {
                any = true;
                let timeout = slot.link.config().send_timeout;
                if let Err(e) = self.bus.send(&frame, Some(timeout)) {
                    slot.link.reset();
                    // Not that it was sent.
                    slot.handle_events(now);
                    slot.sent = Some(Err(e.into()));
                }
            }
            slot.handle_events(now);
        }
        if any {
            self.changed.notify_all();
        }
        any
    }

    /// The thread.
    fn run(&self) {
        while !self.stop.load(Ordering::Relaxed) {
            let sent = self.transmit(&mut self.lock());
            // Only when no frame is waiting in the bus is it certain that an answer didn't
            // come.
            let now = self.now();
            let result = match self.bus.recv(Some(Duration::ZERO)) {
                Ok(None) if !sent => {
                    let mut state = self.lock();
                    for slot in &mut state.slots {
                        slot.link.on_timeout(now);
                        slot.handle_events(now);
                    }
                    let next = state
                        .slots
                        .iter()
                        .filter_map(|s| s.link.next_wakeup())
                        .min();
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
                    let now = self.now();
                    for slot in &mut state.slots {
                        slot.link.on_frame(&msg.frame, now);
                        slot.handle_events(now);
                    }
                    drop(state);
                    self.changed.notify_all();
                }
                Ok(_) => {}
                Err(e) if e.kind() == ErrorKind::Closed => {
                    self.lock().closed = true;
                    self.changed.notify_all();
                    return;
                }
                Err(e) => {
                    let mut state = self.lock();
                    let what = e.to_string();
                    for slot in &mut state.slots {
                        slot.keep(Err(Error::new(e.kind(), what.clone()).into()));
                    }
                    drop(state);
                    self.changed.notify_all();
                    // Don't spin on a driver that keeps failing.
                    thread::sleep(POLL);
                }
            }
        }
    }
}
