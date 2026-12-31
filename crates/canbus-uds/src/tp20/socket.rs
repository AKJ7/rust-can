//! [`Tp20`]: a channel on a bus.

use alloc::collections::VecDeque;
use alloc::string::ToString as _;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;
use core::time::Duration;
use std::sync::{Condvar, Mutex, MutexGuard, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::Instant;

use canbus_core::{Bus, Direction, Error, ErrorKind, Filter};

use super::{Channel, Config, Event, Tp20Error};
use crate::error::Result;
use crate::transport::Transport;

/// How long the thread waits for a frame before it looks whether to stop.
const POLL: Duration = Duration::from_millis(20);
/// How long the bus may take to accept a frame.
const SEND_TIMEOUT: Duration = Duration::from_secs(1);

/// A channel of TP 2.0 on a bus. A thread keeps it open. Dropping this closes it.
///
/// The bus may be an `Arc<dyn Bus>`, to also send on it in other ways. But don't receive from
/// it: a message goes to only one caller. Its filters are replaced.
pub struct Tp20 {
    shared: Arc<Shared>,
    thread: Option<JoinHandle<()>>,
}

struct Shared {
    bus: Arc<dyn Bus>,
    /// What the time of the channel counts from.
    start: Instant,
    state: Mutex<State>,
    changed: Condvar,
}

struct State {
    channel: Channel,
    received: VecDeque<Result<Vec<u8>, Tp20Error>>,
    /// How sending went.
    sent: Option<Result<(), Tp20Error>>,
    open: bool,
    /// Why it isn't open any more.
    closed: Option<Tp20Error>,
    /// If the bus failed. Reported once, and as closed then.
    failed: Option<Error>,
    stop: bool,
}

impl fmt::Debug for Tp20 {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Tp20")
            .field("bus", self.shared.bus.info())
            .field("channel", &self.shared.lock().channel)
            .finish_non_exhaustive()
    }
}

impl Tp20 {
    /// Opens a channel to a module, such as `01` for the engine.
    ///
    /// # Errors
    ///
    /// Those of [`Tp20::connect_with`].
    pub fn connect(bus: impl Into<Arc<dyn Bus>>, module: u8) -> Result<Self> {
        Self::connect_with(bus, module, Config::default())
    }

    /// The same with other settings.
    ///
    /// # Errors
    ///
    /// [`UdsError::Transport`](crate::UdsError::Transport) if the module doesn't answer or refuses, with a [`Tp20Error`] as
    /// its source, or if the bus fails.
    pub fn connect_with(bus: impl Into<Arc<dyn Bus>>, module: u8, config: Config) -> Result<Self> {
        let this = Self::start(bus.into(), Channel::open(module, config)?)?;
        // The thread sees to it that this ends.
        let mut state = this.shared.lock();
        while !state.open {
            state.check_open()?;
            state = this.shared.wait(state, None);
        }
        drop(state);
        Ok(this)
    }

    /// Is a simulated module, for tests. It listens on `receive_id` once a tester has opened
    /// the channel. After it is closed, there can't be another one.
    ///
    /// # Errors
    ///
    /// [`UdsError::Transport`](crate::UdsError::Transport) if the bus fails or the configuration is invalid.
    pub fn module(
        bus: impl Into<Arc<dyn Bus>>,
        module: u8,
        receive_id: u16,
        config: Config,
    ) -> Result<Self> {
        Self::start(bus.into(), Channel::module(module, receive_id, config)?)
    }

    fn start(bus: Arc<dyn Bus>, channel: Channel) -> Result<Self> {
        set_filters(&*bus, &channel)?;
        let shared = Arc::new(Shared {
            bus,
            start: Instant::now(),
            state: Mutex::new(State {
                channel,
                received: VecDeque::new(),
                sent: None,
                open: false,
                closed: None,
                failed: None,
                stop: false,
            }),
            changed: Condvar::new(),
        });
        let thread = thread::Builder::new()
            .name("canbus-tp20".to_string())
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

    /// Whether messages can be sent.
    pub fn is_open(&self) -> bool {
        self.shared.lock().channel.is_open()
    }
}

impl Drop for Tp20 {
    fn drop(&mut self) {
        let mut state = self.shared.lock();
        state.channel.close();
        self.shared.transmit(&mut state);
        state.stop = true;
        drop(state);
        if let Some(thread) = self.thread.take() {
            // It doesn't panic.
            let _ = thread.join();
        }
    }
}

/// The frames for a channel, as it is now.
fn set_filters(bus: &dyn Bus, channel: &Channel) -> canbus_core::Result<()> {
    let ids = channel.receive_ids();
    let filters: Vec<_> = ids
        .iter()
        .map(|id| Filter::standard(u32::from(*id), 0x7FF))
        .collect();
    bus.set_filters(&filters)
}

impl State {
    /// An error if the channel is over.
    fn check_open(&mut self) -> Result<()> {
        if let Some(e) = self.failed.take() {
            return Err(e.into());
        }
        match self.closed {
            Some(why) => Err(why.into()),
            None => Ok(()),
        }
    }

    fn fail(&mut self, error: Error) {
        self.failed.get_or_insert(error);
        self.closed.get_or_insert(Tp20Error::Disconnected);
    }
}

impl Shared {
    fn lock(&self) -> MutexGuard<'_, State> {
        self.state.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn wait<'a>(
        &self,
        state: MutexGuard<'a, State>,
        timeout: Option<Duration>,
    ) -> MutexGuard<'a, State> {
        match timeout {
            Some(timeout) => {
                self.changed
                    .wait_timeout(state, timeout)
                    .unwrap_or_else(PoisonError::into_inner)
                    .0
            }
            None => self
                .changed
                .wait(state)
                .unwrap_or_else(PoisonError::into_inner),
        }
    }

    fn now(&self) -> Duration {
        self.start.elapsed()
    }

    /// Sends the frames whose time has come. Under the lock, so that they stay in order.
    fn transmit(&self, state: &mut State) {
        while let Some(frame) = state.channel.poll_transmit(self.now()) {
            if let Err(e) = self.bus.send(&frame, Some(SEND_TIMEOUT)) {
                state.fail(e);
                break;
            }
        }
        while let Some(event) = state.channel.poll_event() {
            match event {
                Event::Open => state.open = true,
                Event::Sent => state.sent = Some(Ok(())),
                Event::SendFailed(e) => state.sent = Some(Err(e)),
                Event::Received(message) => state.received.push_back(Ok(message)),
                Event::ReceiveFailed(e) => state.received.push_back(Err(e)),
                Event::Closed(why) => {
                    state.closed = Some(why.unwrap_or(Tp20Error::Disconnected));
                }
            }
        }
        self.changed.notify_all();
    }

    fn run(&self) {
        loop {
            let mut state = self.lock();
            state.channel.on_timeout(self.now());
            self.transmit(&mut state);
            if state.stop || state.closed.is_some() {
                return;
            }
            let now = self.now();
            let next = state.channel.next_wakeup();
            let wait = next.map_or(POLL, |t| t.saturating_sub(now).min(POLL));
            drop(state);
            let received = self.bus.recv(Some(wait));
            let mut state = self.lock();
            match received {
                Ok(Some(msg)) if msg.direction == Direction::Rx => {
                    let before = state.channel.receive_ids();
                    state.channel.on_frame(&msg.frame, self.now());
                    // Before the frame that has the other side send something.
                    if state.channel.receive_ids() != before {
                        if let Err(e) = set_filters(&*self.bus, &state.channel) {
                            state.fail(e);
                        }
                    }
                }
                Ok(_) => {}
                // The next frame may be all right.
                Err(e) if e.kind() == ErrorKind::Operation => {}
                Err(e) => state.fail(e),
            }
        }
    }
}

impl Transport for Tp20 {
    /// Returns when the message was confirmed.
    fn send(&mut self, message: &[u8]) -> Result<()> {
        let mut state = self.shared.lock();
        state.check_open()?;
        state.sent = None;
        state.channel.send(message)?;
        loop {
            self.shared.transmit(&mut state);
            if let Some(result) = state.sent.take() {
                return Ok(result?);
            }
            state.check_open()?;
            // The thread does what is late, but not the pauses between packets.
            let next = state.channel.next_wakeup();
            let wait = next.map(|t| t.saturating_sub(self.shared.now()));
            let wait = wait.unwrap_or(POLL).clamp(Duration::from_micros(100), POLL);
            state = self.shared.wait(state, Some(wait));
        }
    }

    fn recv(&mut self, timeout: Option<Duration>) -> Result<Option<Vec<u8>>> {
        let deadline = timeout.and_then(|t| Instant::now().checked_add(t));
        let mut state = self.shared.lock();
        loop {
            if let Some(received) = state.received.pop_front() {
                return Ok(Some(received?));
            }
            state.check_open()?;
            let left = deadline.map(|d| d.saturating_duration_since(Instant::now()));
            if left.is_some_and(|left| left.is_zero()) {
                return Ok(None);
            }
            state = self.shared.wait(state, left);
        }
    }
}
