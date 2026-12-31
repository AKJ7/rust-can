//! [`KLine`]: KWP2000 on the bus it was made for.

use alloc::boxed::Box;
use alloc::vec::Vec;
use core::fmt;
use core::time::Duration;
use std::time::Instant;

use canbus_core::{Bus, DataFrame, Direction, FdFrame, Filter, Frame, Id, IdExt as _, id};

use crate::error::{Result, UdsError};
use crate::transport::Transport;

/// The address of a tester.
const TESTER: u8 = 0xF1;
const PHYSICAL: u8 = 0x80;
const FUNCTIONAL: u8 = 0xC0;
/// The length in the format byte.
const LENGTH: u8 = 0x3F;
/// Waking up the control unit at 5 baud takes 2.5 s.
const WAKE_UP: Duration = Duration::from_millis(3500);
/// How long the adapter may take to accept a message.
const SEND_TIMEOUT: Duration = Duration::from_secs(5);

/// A control unit on a K-Line, for a [`KwpClient`](super::KwpClient). The bus is one of
/// rust-can's interfaces `elm327_kline` and `kline_raw`, which wake it up and do the timing.
///
/// - **Messages** can have 63 bytes.
/// - **The first answer** may take 3.5 s, however long the caller wants to wait, as waking up
///   the control unit can be a part of it.
///
/// ```no_run
/// use canbus_uds::kwp::{DtcGroup, KLine, KwpClient};
///
/// // The engine is usually 11 or 01.
/// let bus = canbus::open("kline_raw:/dev/ttyUSB0@kwp-fast".parse()?)?;
/// let engine = KwpClient::new(KLine::new(bus, 0x11)?);
/// for dtc in engine.dtcs(DtcGroup::All)? {
///     println!("{} {:02X}", dtc.sae(), dtc.status);
/// }
/// # Ok::<(), canbus::Error>(())
/// ```
pub struct KLine<B: Bus = Box<dyn Bus>> {
    bus: B,
    target: u8,
    source: u8,
    functional: bool,
    answered: bool,
}

impl<B: Bus> fmt::Debug for KLine<B> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("KLine")
            .field("bus", self.bus.info())
            .field("target", &self.target)
            .field("source", &self.source)
            .field("functional", &self.functional)
            .finish_non_exhaustive()
    }
}

impl<B: Bus> KLine<B> {
    /// Talks to the control unit with this address, as the tester `F1`. This replaces the
    /// filters of the bus.
    ///
    /// # Errors
    ///
    /// [`UdsError::Transport`] if the bus rejects the filters.
    pub fn new(bus: B, target: u8) -> Result<Self> {
        Self::with_source(bus, target, TESTER)
    }

    /// The same as another tester.
    ///
    /// # Errors
    ///
    /// Those of [`KLine::new`].
    pub fn with_source(bus: B, target: u8, source: u8) -> Result<Self> {
        let answers = u32::from_be_bytes([0, 0, source, target]);
        bus.set_filters(&[Filter::extended(answers, 0xFFFF)])?;
        Ok(Self {
            bus,
            target,
            source,
            functional: false,
            answered: false,
        })
    }

    /// Sends to a function instead of a single control unit. It takes answers only from a
    /// control unit whose address is the same.
    #[must_use]
    pub const fn functional(mut self) -> Self {
        self.functional = true;
        self
    }

    /// The bus.
    pub fn bus(&self) -> &B {
        &self.bus
    }

    fn message(&self, frame: &Frame) -> Option<Vec<u8>> {
        let id = frame.id().filter(Id::is_extended)?.as_raw();
        let [_, format, target, source] = id.to_be_bytes();
        if (target, source) != (self.source, self.target) || frame.data().is_empty() {
            return None;
        }
        let len = super::k_line_len(format, frame.data().len());
        Some(frame.data()[..len].to_vec())
    }
}

impl<B: Bus> Transport for KLine<B> {
    fn send(&mut self, message: &[u8]) -> Result<()> {
        let len = u8::try_from(message.len()).unwrap_or(u8::MAX);
        if !(1..=LENGTH).contains(&len) {
            return Err(UdsError::invalid("a message on a K-Line has 1 to 63 bytes"));
        }
        let kind = if self.functional {
            FUNCTIONAL
        } else {
            PHYSICAL
        };
        let id = u32::from_be_bytes([0, kind | len, self.target, self.source]);
        let id = id::extended(id).map_err(canbus_core::Error::from)?;
        let frame: Frame = if len <= 8 {
            DataFrame::new(id, message)
                .map_err(canbus_core::Error::from)?
                .into()
        } else {
            FdFrame::new(id, message)
                .map_err(canbus_core::Error::from)?
                .into()
        };
        Ok(self.bus.send(&frame, Some(SEND_TIMEOUT))?)
    }

    fn recv(&mut self, timeout: Option<Duration>) -> Result<Option<Vec<u8>>> {
        // Not when only looking for what is there already.
        let timeout = match timeout {
            Some(t) if !self.answered && !t.is_zero() => Some(t.max(WAKE_UP)),
            timeout => timeout,
        };
        let deadline = timeout.and_then(|t| Instant::now().checked_add(t));
        loop {
            let left = deadline.map(|d| d.saturating_duration_since(Instant::now()));
            let Some(msg) = self.bus.recv(left)? else {
                return Ok(None);
            };
            if msg.direction != Direction::Rx {
                continue;
            }
            if let Some(message) = self.message(&msg.frame) {
                self.answered = true;
                return Ok(Some(message));
            }
        }
    }
}
