//! [`Tester`]: what the clients of all protocols share. It runs one request at a time, and
//! keeps sessions alive.

use alloc::collections::VecDeque;
use alloc::string::ToString as _;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::time::Duration;
use std::sync::mpsc::{self, RecvTimeoutError, Sender};
use std::sync::{Mutex, MutexGuard, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::Instant;

use canbus_core::{Error, ErrorKind};

use crate::error::{Result, UdsError};
use crate::exchange::{Exchange, Rules, Step, Timing};
use crate::message::SessionTiming;
use crate::service::Service;
use crate::transport::Transport;

/// How many messages that nobody asked for are kept.
const QUEUE_SIZE: usize = 1024;

/// How to tell a control unit that somebody is here.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Present {
    pub(crate) request: &'static [u8],
    pub(crate) answered: bool,
}

#[derive(Debug)]
pub(crate) struct Tester<T: Transport> {
    inner: Arc<Mutex<Inner<T>>>,
    keep_alive: Mutex<Option<KeepAlive>>,
}

#[derive(Debug)]
pub(crate) struct Inner<T> {
    pub(crate) transport: T,
    rules: Rules,
    present: Present,
    pub(crate) timing: Timing,
    /// What the session asks for.
    pub(crate) session: Option<SessionTiming>,
    /// What the time of an [`Exchange`] counts from.
    start: Instant,
    /// Messages that no request was about.
    pub(crate) unasked: VecDeque<Vec<u8>>,
    last_sent: Instant,
    /// How often to send `TesterPresent` when nothing else is.
    interval: Option<Duration>,
}

#[derive(Debug)]
struct KeepAlive {
    /// The thread ends when this is dropped.
    stop: Option<Sender<()>>,
    thread: Option<JoinHandle<()>>,
}

impl Drop for KeepAlive {
    fn drop(&mut self) {
        drop(self.stop.take());
        if let Some(thread) = self.thread.take() {
            // It doesn't panic.
            let _ = thread.join();
        }
    }
}

impl<T: Transport> Inner<T> {
    fn now(&self) -> Duration {
        self.start.elapsed()
    }

    pub(crate) fn keep(&mut self, message: Vec<u8>) {
        // A refusal of the TesterPresent in the background is of no use to anybody.
        if message.first() == Some(&0x7F) && message.get(1) == Some(&Service::TESTER_PRESENT.0) {
            return;
        }
        if self.unasked.len() == QUEUE_SIZE {
            self.unasked.pop_front();
        }
        self.unasked.push_back(message);
    }

    /// Takes what has already arrived, so that it isn't mistaken for an answer.
    pub(crate) fn drain(&mut self) -> Result<()> {
        // Not for ever, if a control unit never stops sending.
        for _ in 0..QUEUE_SIZE {
            match self.transport.recv(Some(Duration::ZERO)) {
                Ok(Some(message)) => self.keep(message),
                Ok(None) => break,
                // A message that didn't arrive completely, and wasn't asked for.
                Err(UdsError::Transport(e))
                    if matches!(e.kind(), ErrorKind::Timeout | ErrorKind::Operation) => {}
                // One that couldn't be read.
                Err(UdsError::Malformed(_)) => {}
                Err(e) => return Err(e),
            }
        }
        Ok(())
    }

    pub(crate) fn exchange(&mut self, request: &[u8]) -> Result<Option<Vec<u8>>> {
        self.drain()?;
        let timing = match self.session {
            Some(session) => self.timing.in_session(session),
            None => self.timing,
        };
        let mut exchange = Exchange::with_rules(self.rules, request, timing, self.now());
        loop {
            let now = self.now();
            match exchange.poll(now) {
                Step::Send => {
                    self.transport.send(request)?;
                    self.last_sent = Instant::now();
                    exchange.sent(self.now());
                }
                Step::Wait(until) => {
                    let wait = until.saturating_sub(now);
                    if let Some(message) = self.transport.recv(Some(wait))? {
                        if !exchange.on_message(&message, self.now()) {
                            self.keep(message);
                        }
                    }
                }
                Step::Done(result) => return result,
            }
        }
    }

    /// Sends `TesterPresent` if it is time, and returns when to look again.
    pub(crate) fn stay(&mut self) -> Option<Duration> {
        let interval = self.interval?;
        let due = interval.saturating_sub(self.last_sent.elapsed());
        if !due.is_zero() {
            return Some(due);
        }
        // If the bus fails, the next request says so.
        let Present { request, answered } = self.present;
        if answered {
            let _ = self.exchange(request);
        } else {
            let _ = self.transport.send(request);
        }
        self.last_sent = Instant::now();
        Some(interval)
    }
}

impl<T: Transport> Tester<T> {
    pub(crate) fn new(transport: T, rules: Rules, present: Present) -> Self {
        let now = Instant::now();
        Self {
            inner: Arc::new(Mutex::new(Inner {
                transport,
                rules,
                present,
                timing: Timing::default(),
                session: None,
                start: now,
                unasked: VecDeque::new(),
                last_sent: now,
                interval: None,
            })),
            keep_alive: Mutex::new(None),
        }
    }

    pub(crate) fn lock(&self) -> MutexGuard<'_, Inner<T>> {
        self.inner.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Sends [`Present`] from a thread whenever nothing else was sent for this long.
    pub(crate) fn keep_alive(&self, interval: Duration) -> Result<()>
    where
        T: Send + 'static,
    {
        if interval.is_zero() {
            return Err(UdsError::invalid("the interval has to be longer than zero"));
        }
        self.stop_keep_alive();
        self.lock().interval = Some(interval);
        let (stop, stopped) = mpsc::channel();
        let inner = Arc::clone(&self.inner);
        let thread = thread::Builder::new()
            .name("canbus-uds".to_string())
            .spawn(move || {
                let mut wait = interval;
                while stopped.recv_timeout(wait) == Err(RecvTimeoutError::Timeout) {
                    let mut inner = inner.lock().unwrap_or_else(PoisonError::into_inner);
                    wait = inner.stay().unwrap_or(interval);
                }
            })
            .map_err(|e| {
                Error::new(ErrorKind::Initialization, "can't start a thread").with_source(e)
            })?;
        let mut slot = self
            .keep_alive
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        *slot = Some(KeepAlive {
            stop: Some(stop),
            thread: Some(thread),
        });
        Ok(())
    }

    pub(crate) fn stop_keep_alive(&self) {
        self.lock().interval = None;
        let mut slot = self
            .keep_alive
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        *slot = None;
    }
}
