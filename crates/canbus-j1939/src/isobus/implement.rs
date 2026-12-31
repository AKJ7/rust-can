//! [`Implement`]: the clients on a node.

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

use canbus_core::{Error, ErrorKind, Result};

use super::{TcClient, TcEvent, VtClient, VtEvent, earliest};
use crate::{J1939, J1939Message, SendId};

/// How long the thread waits at most, to notice that it should stop.
const POLL: Duration = Duration::from_millis(50);
/// The same while something long is sent.
const SENDING_POLL: Duration = Duration::from_millis(5);
/// How many events are kept. The oldest are dropped.
const QUEUE_SIZE: usize = 16_384;

/// What happened to an [`Implement`].
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub enum ImplementEvent {
    /// On the virtual terminal.
    Vt(VtEvent),
    /// On the task controller.
    Tc(TcEvent),
    /// Any message that the node received, also those that the clients have used.
    Message(J1939Message),
}

/// An implement on the network of a tractor: a node with a [`VtClient`], a [`TcClient`], or
/// both, and a thread that runs them.
///
/// Dropping it stops the thread and closes the node.
#[derive(Debug)]
pub struct Implement {
    shared: Arc<Shared>,
    thread: Option<JoinHandle<()>>,
}

struct Shared {
    node: J1939,
    start: Instant,
    stop: AtomicBool,
    state: Mutex<State>,
    changed: Condvar,
}

#[derive(Debug)]
struct State {
    vt: Option<VtClient>,
    tc: Option<TcClient>,
    /// What is being sent.
    sending: Vec<(SendId, J1939Message)>,
    events: VecDeque<ImplementEvent>,
    error: Option<Error>,
    closed: bool,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Shared")
            .field("node", &self.node)
            .finish_non_exhaustive()
    }
}

impl Implement {
    /// Starts the clients on a node that has an address.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Initialization`] if the thread can't be started.
    pub fn start(node: J1939, vt: Option<VtClient>, tc: Option<TcClient>) -> Result<Self> {
        let shared = Arc::new(Shared {
            node,
            start: Instant::now(),
            stop: AtomicBool::new(false),
            state: Mutex::new(State {
                vt,
                tc,
                sending: Vec::new(),
                events: VecDeque::new(),
                error: None,
                closed: false,
            }),
            changed: Condvar::new(),
        });
        let thread = thread::Builder::new()
            .name("canbus-isobus".to_string())
            .spawn({
                let shared = Arc::clone(&shared);
                move || shared.run()
            })
            .map_err(|e| {
                Error::new(ErrorKind::Initialization, "can't start a thread").with_source(e)
            })?;
        Ok(Self {
            shared,
            thread: Some(thread),
        })
    }

    /// The node, to send other messages. Its received ones come from [`Implement::recv`].
    pub fn node(&self) -> &J1939 {
        &self.shared.node
    }

    /// Does something with the client of the virtual terminal, such as changing a value. `None`
    /// if there is none.
    pub fn with_vt<T>(&self, f: impl FnOnce(&mut VtClient) -> T) -> Option<T> {
        let mut state = self.shared.lock();
        let result = state.vt.as_mut().map(f);
        self.shared.transmit(&mut state);
        result
    }

    /// Does something with the client of the task controller, such as setting a value. `None` if
    /// there is none.
    pub fn with_tc<T>(&self, f: impl FnOnce(&mut TcClient, Duration) -> T) -> Option<T> {
        let mut state = self.shared.lock();
        let now = self.shared.start.elapsed();
        let result = state.tc.as_mut().map(|tc| f(tc, now));
        self.shared.transmit(&mut state);
        result
    }

    /// Waits for something to happen. `None` after the timeout. Without one, it waits forever.
    ///
    /// # Errors
    ///
    /// What the bus reports. With [`ErrorKind::Closed`], it is over.
    pub fn recv(&self, timeout: Option<Duration>) -> Result<Option<ImplementEvent>> {
        // A timeout too long to represent is the same as none.
        let deadline = timeout.and_then(|t| Instant::now().checked_add(t));
        let mut state = self.shared.lock();
        loop {
            if let Some(event) = state.events.pop_front() {
                return Ok(Some(event));
            }
            if let Some(error) = state.error.take() {
                return Err(error);
            }
            if state.closed {
                return Err(Error::new(ErrorKind::Closed, "the bus was closed"));
            }
            let changed = &self.shared.changed;
            state = if let Some(deadline) = deadline {
                let left = deadline.saturating_duration_since(Instant::now());
                if left.is_zero() {
                    return Ok(None);
                }
                let result = changed.wait_timeout(state, left);
                result.unwrap_or_else(PoisonError::into_inner).0
            } else {
                let result = changed.wait(state);
                result.unwrap_or_else(PoisonError::into_inner)
            };
        }
    }
}

impl Drop for Implement {
    fn drop(&mut self) {
        self.shared.stop.store(true, Ordering::Relaxed);
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

impl Shared {
    fn lock(&self) -> MutexGuard<'_, State> {
        self.state.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn run(&self) {
        while !self.stop.load(Ordering::Relaxed) {
            let mut state = self.lock();
            let now = self.start.elapsed();
            if let Some(vt) = &mut state.vt {
                vt.on_timeout(now);
            }
            if let Some(tc) = &mut state.tc {
                tc.on_timeout(now);
            }
            self.transmit(&mut state);
            let vt = state.vt.as_ref().and_then(VtClient::next_wakeup);
            let tc = state.tc.as_ref().and_then(TcClient::next_wakeup);
            let poll = if state.sending.is_empty() {
                POLL
            } else {
                SENDING_POLL
            };
            drop(state);
            let next = earliest([vt, tc]).map(|t| t.saturating_sub(self.start.elapsed()));
            match self.node.recv(Some(next.map_or(poll, |t| t.min(poll)))) {
                Ok(Some(message)) => {
                    let mut state = self.lock();
                    let now = self.start.elapsed();
                    if let Some(vt) = &mut state.vt {
                        vt.on_message(&message, now);
                    }
                    if let Some(tc) = &mut state.tc {
                        tc.on_message(&message, now);
                    }
                    state.push(ImplementEvent::Message(message));
                    self.transmit(&mut state);
                }
                Ok(None) => {}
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
                }
            }
        }
    }

    /// Sends what the clients have, tells them what was sent, and takes their events.
    fn transmit(&self, state: &mut State) {
        loop {
            let now = self.start.elapsed();
            let mut done = Vec::new();
            let mut index = 0;
            while index < state.sending.len() {
                match self.node.sent(state.sending[index].0) {
                    Some(result) => {
                        let (_, message) = state.sending.remove(index);
                        done.push((message, result.is_ok()));
                    }
                    None => index += 1,
                }
            }
            let vt = state.vt.as_mut().and_then(|vt| vt.poll_transmit(now));
            let tc = state.tc.as_mut().and_then(TcClient::poll_transmit);
            let messages: Vec<_> = [vt, tc].into_iter().flatten().collect();
            if done.is_empty() && messages.is_empty() {
                break;
            }
            for message in messages {
                match self.node.start_send(&message) {
                    Ok(id) => state.sending.push((id, message)),
                    // Such as without an address. The other side will miss it.
                    Err(_) => done.push((message, false)),
                }
            }
            for (message, arrived) in done {
                if let Some(vt) = &mut state.vt {
                    vt.on_sent(&message, arrived, now);
                }
                if let Some(tc) = &mut state.tc {
                    tc.on_sent(&message, arrived, now);
                }
            }
        }
        while let Some(event) = state.vt.as_mut().and_then(VtClient::poll_event) {
            state.push(ImplementEvent::Vt(event));
        }
        while let Some(event) = state.tc.as_mut().and_then(TcClient::poll_event) {
            state.push(ImplementEvent::Tc(event));
        }
        self.changed.notify_all();
    }
}

impl State {
    fn push(&mut self, event: ImplementEvent) {
        if self.events.len() >= QUEUE_SIZE {
            self.events.pop_front();
        }
        self.events.push_back(event);
    }
}
