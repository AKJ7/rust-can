//! Runs the conformance suite against a minimal in-process loopback bus, which
//! stands in for the virtual bus (roadmap item 05) until that exists. It checks the
//! suite itself, and shows the smallest backend that passes it.

use std::collections::VecDeque;
use std::sync::{Arc, Condvar, Mutex, PoisonError, Weak};
use std::time::{Duration, Instant};

use canbus::conformance::Harness;
use canbus::{
    Bus, BusInfo, Capabilities, Direction, Error, ErrorKind, Filter, Frame, Message, Protocol,
    Result, SoftwareFilters, Timestamp,
};

/// One bus's receive queue.
#[derive(Default)]
struct Endpoint {
    queue: Mutex<VecDeque<Message>>,
    ready: Condvar,
}

impl Endpoint {
    fn push(&self, msg: Message) {
        self.queue
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .push_back(msg);
        self.ready.notify_all();
    }
}

/// Every bus on one medium receives what the others send.
#[derive(Default)]
struct Medium {
    endpoints: Mutex<Vec<Weak<Endpoint>>>,
}

struct LoopbackBus {
    medium: Arc<Medium>,
    endpoint: Arc<Endpoint>,
    own_messages: bool,
    filters: SoftwareFilters,
    info: BusInfo,
}

impl LoopbackBus {
    fn recv_raw(&self, timeout: Option<Duration>) -> Result<Option<Message>> {
        let deadline = timeout.map(|t| Instant::now() + t);
        let mut queue = self
            .endpoint
            .queue
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        loop {
            if let Some(msg) = queue.pop_front() {
                return Ok(Some(msg));
            }
            queue = match deadline {
                None => self
                    .endpoint
                    .ready
                    .wait(queue)
                    .unwrap_or_else(PoisonError::into_inner),
                Some(d) => {
                    let left = d.saturating_duration_since(Instant::now());
                    if left.is_zero() {
                        return Ok(None);
                    }
                    self.endpoint
                        .ready
                        .wait_timeout(queue, left)
                        .unwrap_or_else(PoisonError::into_inner)
                        .0
                }
            };
        }
    }
}

impl Bus for LoopbackBus {
    fn info(&self) -> &BusInfo {
        &self.info
    }

    fn send(&self, frame: &Frame, _timeout: Option<Duration>) -> Result<()> {
        self.info.check_send(frame)?;
        let msg = Message::new(frame.clone(), Timestamp::now());
        let mut endpoints = self
            .medium
            .endpoints
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        endpoints.retain(|e| e.strong_count() > 0);
        for endpoint in endpoints.iter().filter_map(Weak::upgrade) {
            if Arc::ptr_eq(&endpoint, &self.endpoint) {
                if self.own_messages {
                    endpoint.push(msg.clone().with_direction(Direction::Tx));
                }
            } else {
                endpoint.push(msg.clone());
            }
        }
        Ok(())
    }

    fn recv(&self, timeout: Option<Duration>) -> Result<Option<Message>> {
        self.filters.recv(timeout, |t| self.recv_raw(t))
    }

    fn set_filters(&self, filters: &[Filter]) -> Result<()> {
        self.filters.set(filters, false);
        Ok(())
    }

    fn close(self: Box<Self>) -> Result<()> {
        if Arc::strong_count(&self.endpoint) != 1 {
            return Err(Error::new(ErrorKind::Operation, "endpoint still shared"));
        }
        Ok(())
    }
}

struct LoopbackHarness {
    medium: Arc<Medium>,
    protocol: Protocol,
}

impl LoopbackHarness {
    fn new(protocol: Protocol) -> Self {
        Self {
            medium: Arc::default(),
            protocol,
        }
    }
}

impl Harness for LoopbackHarness {
    fn open(&self, receive_own_messages: bool) -> Box<dyn Bus> {
        let endpoint = Arc::new(Endpoint::default());
        self.medium
            .endpoints
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .push(Arc::downgrade(&endpoint));
        let mut capabilities = Capabilities::OWN_MESSAGES;
        if self.protocol >= Protocol::Fd {
            capabilities |= Capabilities::FD;
        }
        Box::new(LoopbackBus {
            medium: Arc::clone(&self.medium),
            endpoint,
            own_messages: receive_own_messages,
            filters: SoftwareFilters::new(),
            info: BusInfo::new("loopback", "test", self.protocol).with_capabilities(capabilities),
        })
    }
}

mod fd {
    use super::*;

    canbus::conformance_tests!(LoopbackHarness::new(Protocol::Fd));
}

mod classic {
    use super::*;

    canbus::conformance_tests!(LoopbackHarness::new(Protocol::Classic));
}
