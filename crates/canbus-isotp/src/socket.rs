//! [`IsoTp`]: the protocol on a bus.

use alloc::boxed::Box;
use alloc::collections::VecDeque;
use alloc::vec::Vec;
use core::fmt;
use core::time::Duration;
use std::time::Instant;

use canbus_core::{Bus, Direction, Error, ErrorKind, Message, Result};

use crate::{Address, Config, Event, IsoTpError, Link};

/// Sends and receives messages on a bus, blocking.
///
/// - **The bus** belongs to it, and only receives what [`Address::filter`] passes. For
///   several connections, open the bus once for each, where the adapter allows that.
/// - **Nothing happens in the background:** the other side's frames are only answered
///   during [`IsoTp::send`] and [`IsoTp::recv`]. If it starts a long message at another
///   time, it gives up after a while, usually one second.
/// - **The separation time** that the other side asks for is kept between handing frames to
///   the bus. The gap on the wire is shorter, by up to the length of a frame.
pub struct IsoTp<B: Bus = Box<dyn Bus>> {
    bus: B,
    link: Link,
    /// What the link's time counts from.
    start: Instant,
    /// What was received while sending, for [`IsoTp::recv`].
    received: VecDeque<Result<Vec<u8>, IsoTpError>>,
}

impl<B: Bus> fmt::Debug for IsoTp<B> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("IsoTp")
            .field("bus", self.bus.info())
            .field("link", &self.link)
            .finish_non_exhaustive()
    }
}

impl<B: Bus> IsoTp<B> {
    /// Uses a bus for one connection. This replaces its filters.
    ///
    /// # Errors
    ///
    /// - [`ErrorKind::InvalidInput`] if the configuration is invalid, or asks for CAN FD on
    ///   a classic bus.
    /// - [`ErrorKind::Operation`] if the bus rejects the filter.
    pub fn new(bus: B, address: Address, config: Config) -> Result<Self> {
        if config.protocol() > bus.info().protocol {
            return Err(Error::new(
                ErrorKind::InvalidInput,
                "CAN FD frames can't be sent on a classic bus",
            ));
        }
        let link = Link::new(address, config)?;
        bus.set_filters(&[address.filter()])?;
        Ok(Self {
            bus,
            link,
            start: Instant::now(),
            received: VecDeque::new(),
        })
    }

    /// The bus, for example to send a functional request, which always is a single frame.
    /// Frames received from it here are missing from the messages.
    pub fn bus(&self) -> &B {
        &self.bus
    }

    /// The bus back, with the filter still set.
    pub fn into_bus(self) -> B {
        self.bus
    }

    /// Sends a message, and returns when the bus has accepted its last frame. Messages
    /// that arrive meanwhile are kept for [`IsoTp::recv`].
    ///
    /// # Errors
    ///
    /// - [`ErrorKind::InvalidInput`] if the message is empty or longer than 4 GiB.
    /// - [`ErrorKind::Timeout`] if the other side doesn't answer, or the bus doesn't accept
    ///   a frame in time.
    /// - [`ErrorKind::Operation`] if the other side refuses the message or breaks the
    ///   protocol. The source is an [`IsoTpError`].
    /// - Those of [`Bus::send`] and [`Bus::recv`].
    pub fn send(&mut self, message: &[u8]) -> Result<()> {
        self.link.send(message)?;
        loop {
            // Without a deadline, there is always an event.
            match self.next_event(None)? {
                Some(Event::Sent) => return Ok(()),
                Some(Event::SendFailed(e)) => return Err(e.into()),
                Some(Event::Received(message)) => self.received.push_back(Ok(message)),
                Some(Event::ReceiveFailed(e)) => self.received.push_back(Err(e)),
                None => {}
            }
        }
    }

    /// Receives the next message, waiting at most `timeout`, or forever with `None`.
    /// `Ok(None)` means that the timeout ran out. If a message was arriving then, the next
    /// call goes on with it.
    ///
    /// # Errors
    ///
    /// - [`ErrorKind::Timeout`] if the other side stopped in the middle of a message.
    /// - [`ErrorKind::Operation`] if a part of a message was lost. The source is an
    ///   [`IsoTpError`]. The next call receives the message after it.
    /// - Those of [`Bus::send`] and [`Bus::recv`].
    pub fn recv(&mut self, timeout: Option<Duration>) -> Result<Option<Vec<u8>>> {
        if let Some(received) = self.received.pop_front() {
            return Ok(Some(received?));
        }
        // A timeout too long to represent is the same as none.
        let deadline = timeout.and_then(|t| self.start.elapsed().checked_add(t));
        loop {
            match self.next_event(deadline)? {
                Some(Event::Received(message)) => return Ok(Some(message)),
                Some(Event::ReceiveFailed(e)) => return Err(e.into()),
                // Nothing is being sent.
                Some(Event::Sent | Event::SendFailed(_)) => {}
                None => return Ok(None),
            }
        }
    }

    /// Runs the protocol until something happens or the deadline passes. If the bus fails,
    /// the messages under way are given up.
    fn next_event(&mut self, deadline: Option<Duration>) -> Result<Option<Event>> {
        let result = self.run(deadline);
        if result.is_err() {
            self.link.reset();
        }
        result
    }

    fn run(&mut self, deadline: Option<Duration>) -> Result<Option<Event>> {
        loop {
            // Before the events, so that a message is reported as sent only once it is.
            let frame = self.link.poll_transmit(self.start.elapsed());
            if let Some(frame) = &frame {
                let timeout = self.link.config().send_timeout;
                if let Err(e) = self.bus.send(frame, Some(timeout)) {
                    self.discard_sent();
                    return Err(e);
                }
            }
            if let Some(event) = self.link.poll_event() {
                return Ok(Some(event));
            }
            // Frames may have waited in the bus since the last call, so time has only run
            // out when there are none.
            let now = self.start.elapsed();
            if let Some(msg) = self.bus.recv(Some(Duration::ZERO))? {
                self.on_message(&msg);
                continue;
            }
            if frame.is_some() {
                continue;
            }
            self.link.on_timeout(now);
            if let Some(event) = self.link.poll_event() {
                return Ok(Some(event));
            }
            if deadline.is_some_and(|d| d <= now) {
                return Ok(None);
            }
            let wakeup = [self.link.next_wakeup(), deadline];
            let wait = wakeup.into_iter().flatten().min();
            let wait = wait.map(|t| t.saturating_sub(self.start.elapsed()));
            if let Some(msg) = self.bus.recv(wait)? {
                self.on_message(&msg);
            }
        }
    }

    fn on_message(&mut self, msg: &Message) {
        // Not the frames sent here, if the bus reports those.
        if msg.direction == Direction::Rx {
            self.link.on_frame(&msg.frame, self.start.elapsed());
        }
    }

    /// Keeps what was received, but not that a message was sent, as its last frame wasn't.
    fn discard_sent(&mut self) {
        while let Some(event) = self.link.poll_event() {
            match event {
                Event::Received(message) => self.received.push_back(Ok(message)),
                Event::ReceiveFailed(e) => self.received.push_back(Err(e)),
                Event::Sent | Event::SendFailed(_) => {}
            }
        }
    }
}
