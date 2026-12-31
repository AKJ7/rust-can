//! [`LinTp`]: messages on a LIN bus.

use alloc::boxed::Box;
use alloc::format;
use alloc::vec::Vec;
use core::fmt;
use core::time::Duration;
use std::thread;
use std::time::Instant;

use canbus_core::lin::{LinBus, LinEvent, LinFrame, LinId, LinMessage, LinMode};
use canbus_core::{Direction, Error, ErrorKind};

use super::segments::{Assembler, MAX_LEN, split};
use crate::error::{Result, UdsError};
use crate::transport::Transport;

/// How long the next part of a message may take (`N_Cr`).
const NEXT_PART: Duration = Duration::from_secs(1);
/// How long an adapter may take to tell what came of a header.
const REPORT: Duration = Duration::from_millis(100);

/// Messages to and from a node on a LIN bus.
///
/// Don't receive from the bus elsewhere: a message goes to only one caller. This passes those
/// that it has no use for to the function given to [`LinTp::with_others`].
pub struct LinTp<B: LinBus> {
    bus: B,
    pub(super) nad: u8,
    pub(super) timeout: Duration,
    /// How long a frame of 8 bytes takes on the bus.
    slot: Duration,
    /// When the bus is free after the last frame.
    free: Instant,
    assembler: Assembler,
    last_part: Instant,
    others: Option<Box<dyn FnMut(LinMessage) + Send>>,
}

impl<B: LinBus> fmt::Debug for LinTp<B> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("LinTp")
            .field("bus", self.bus.info())
            .field("nad", &self.nad)
            .field("slot", &self.slot)
            .finish_non_exhaustive()
    }
}

impl<B: LinBus> LinTp<B> {
    /// The master, which talks to the node with this address (NAD).
    ///
    /// # Errors
    ///
    /// [`UdsError::Invalid`] if the bus is a slave, or for the address 0, which puts nodes to
    /// sleep.
    pub fn master(bus: B, nad: u8) -> Result<Self> {
        Self::new(bus, nad, LinMode::Master)
    }

    /// A node with this address (NAD), which the master talks to. For simulations, with a
    /// [`Server`](crate::Server).
    ///
    /// It needs a bus with [`LinBus::respond_once`], such as the virtual one. An answer is
    /// ready at once, and given up when the master sends another request.
    ///
    /// # Errors
    ///
    /// [`UdsError::Invalid`] if the bus is a master, or for the address 0.
    pub fn slave(bus: B, nad: u8) -> Result<Self> {
        Self::new(bus, nad, LinMode::Slave)
    }

    fn new(bus: B, nad: u8, mode: LinMode) -> Result<Self> {
        if bus.info().mode != mode {
            return Err(UdsError::invalid(format!("this LIN bus is no {mode}")));
        }
        if nad == 0 {
            return Err(UdsError::invalid("no LIN node has the address 0"));
        }
        // 124 bits, and 1.4 times as long at most.
        let micros = 124 * 1_400_000 / u64::from(bus.info().baudrate.max(1));
        let now = Instant::now();
        Ok(Self {
            slot: Duration::from_micros(micros) + Duration::from_millis(1),
            bus,
            nad,
            timeout: Duration::from_secs(1),
            free: now,
            assembler: Assembler::default(),
            last_part: now,
            others: None,
        })
    }

    /// With another time from one frame to the next. Without this, it is what a frame needs at
    /// most, and 1 ms more. Some nodes need longer: `ST_min` in an LDF file.
    #[must_use]
    pub const fn with_slot(mut self, slot: Duration) -> Self {
        self.slot = slot;
        self
    }

    /// With another time for a node to answer the requests that configure it, 1 s without this.
    #[must_use]
    pub const fn with_timeout(mut self, timeout: Duration) -> Self {
        self.timeout = timeout;
        self
    }

    /// Passes on all other messages of the bus, such as those of the schedule. They only arrive
    /// while this receives.
    #[must_use]
    pub fn with_others(mut self, others: impl FnMut(LinMessage) + Send + 'static) -> Self {
        self.others = Some(Box::new(others));
        self
    }

    /// The address of the node.
    pub const fn nad(&self) -> u8 {
        self.nad
    }

    /// Talks to another node, or as another one, from now on.
    ///
    /// # Errors
    ///
    /// [`UdsError::Invalid`] for the address 0.
    pub fn set_nad(&mut self, nad: u8) -> Result<()> {
        if nad == 0 {
            return Err(UdsError::invalid("no LIN node has the address 0"));
        }
        self.nad = nad;
        self.assembler.clear();
        Ok(())
    }

    fn is_master(&self) -> bool {
        self.bus.info().mode == LinMode::Master
    }

    /// Waits until the frame before is over, and notes that there is another one.
    fn pace(&mut self) {
        let now = Instant::now();
        thread::sleep(self.free.saturating_duration_since(now));
        self.free = self.free.max(now) + self.slot;
    }

    /// Has the frames of a message sent.
    fn transmit(&mut self, message: &[u8]) -> Result<()> {
        if message.is_empty() || message.len() > MAX_LEN {
            return Err(UdsError::invalid(format!(
                "a message on LIN has 1 to {MAX_LEN} bytes, not {}",
                message.len()
            )));
        }
        let is_master = self.is_master();
        let id = if is_master {
            LinId::MASTER_REQUEST
        } else {
            LinId::SLAVE_RESPONSE
        };
        let frames = split(self.nad, message);
        let frames = frames.iter().map(|data| LinFrame::new(id, data));
        let frames: Vec<_> = frames.collect::<Result<_, _>>().map_err(Error::from)?;
        if !is_master {
            return Ok(self.bus.respond_once(id, &frames)?);
        }
        // An answer that is still arriving belongs to an older request.
        self.assembler.clear();
        for frame in &frames {
            self.pace();
            self.bus.publish(frame)?;
        }
        Ok(())
    }

    /// The next message of the bus, unless it is for others.
    fn next(&mut self, wait: Duration) -> Result<Option<LinEvent>> {
        let Some(msg) = self.bus.recv(Some(wait))? else {
            return Ok(None);
        };
        let wanted = if self.is_master() {
            LinId::SLAVE_RESPONSE
        } else {
            LinId::MASTER_REQUEST
        };
        if msg.direction == Direction::Rx && msg.frame.id() == Some(wanted) {
            return Ok(Some(msg.frame));
        }
        if let Some(others) = &mut self.others {
            others(msg);
        }
        Ok(None)
    }

    /// Whether a frame with this address is for this.
    fn is_ours(&self, nad: u8) -> bool {
        nad == self.nad || self.is_master() && self.nad == super::BROADCAST_NAD
    }

    fn take(&mut self, event: LinEvent) -> Result<Option<Vec<u8>>> {
        let lost = |what| {
            let what = format!("a message on LIN is incomplete: {what}");
            Err(UdsError::Transport(Error::new(ErrorKind::Operation, what)))
        };
        match event {
            LinEvent::Frame(frame) => {
                if !self.is_master() {
                    // Whatever the master asks now, it doesn't wait for the last answer.
                    self.bus.respond_once(LinId::SLAVE_RESPONSE, &[])?;
                }
                if !frame.data().first().is_some_and(|nad| self.is_ours(*nad)) {
                    return Ok(None);
                }
                self.last_part = Instant::now();
                self.assembler.feed(frame.data()).or_else(lost)
            }
            LinEvent::Error(error) if self.assembler.is_busy() => {
                self.assembler.clear();
                lost(format!("{}", error.kind()))
            }
            // A header without an answer, so the node needs longer.
            _ => Ok(None),
        }
    }
}

impl<B: LinBus> Transport for LinTp<B> {
    fn send(&mut self, message: &[u8]) -> Result<()> {
        self.transmit(message)
    }

    /// Receives the next message. As the master, this asks the node for it, over and over. Once
    /// a message has begun, this waits for the rest of it for longer than `timeout`.
    fn recv(&mut self, timeout: Option<Duration>) -> Result<Option<Vec<u8>>> {
        let deadline = timeout.and_then(|t| Instant::now().checked_add(t));
        let poll = timeout == Some(Duration::ZERO);
        // Until when the answer to a header may come.
        let mut asked: Option<Instant> = None;
        loop {
            let now = Instant::now();
            if self.assembler.is_busy() && now > self.last_part + NEXT_PART {
                self.assembler.clear();
                let what = "the rest of a message on LIN didn't come";
                return Err(UdsError::Transport(Error::new(ErrorKind::Timeout, what)));
            }
            let limit = if self.assembler.is_busy() && !poll {
                Some(self.last_part + NEXT_PART)
            } else {
                deadline
            };
            let expired = limit.is_some_and(|limit| limit <= now);
            if self.is_master() && !expired && asked.is_none_or(|until| until <= now) {
                self.pace();
                self.bus.send_header(LinId::SLAVE_RESPONSE, Some(8))?;
                asked = Some(Instant::now() + self.slot + REPORT);
                continue;
            }
            // Even without time left, what is there is taken.
            let ends = [limit, asked].into_iter().flatten().min();
            let wait = ends.map_or(NEXT_PART, |end| end.saturating_duration_since(now));
            match self.next(wait)? {
                Some(event) => {
                    asked = None;
                    if let Some(message) = self.take(event)? {
                        return Ok(Some(message));
                    }
                }
                // Others may have been first, and there may be more.
                None if expired => return Ok(None),
                None => {}
            }
        }
    }
}
