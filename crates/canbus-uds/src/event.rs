//! `ResponseOnEvent` (`0x86`): answers that a control unit sends by itself when something
//! happens.

use alloc::format;
use alloc::vec::Vec;

use crate::codec::Reader;
use crate::dtc::StatusMask;
use crate::error::{Result, UdsError};

/// For how long an event is watched: for ever. Others are named by the manufacturer.
pub const WINDOW_INFINITE: u8 = 0x02;

/// What to do with events.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum Event {
    /// `0x00`: stop watching.
    Stop,
    /// `0x01`: when the status of a fault code changes in these bits.
    OnDtcStatus(StatusMask),
    /// `0x03`: when this data changes.
    OnChange(u16),
    /// `0x04`: which events are set up.
    Report,
    /// `0x05`: start watching those that were set up.
    Start,
    /// `0x06`: forget all.
    Clear,
    /// `0x07`: when a value passes a limit.
    OnComparison(Comparison),
    /// Any other, with its record as it is.
    Other {
        /// The kind of event.
        kind: u8,
        /// What describes it, and the service to answer with.
        record: Vec<u8>,
    },
}

/// Compares a part of some data with a number.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[allow(clippy::exhaustive_structs)] // all that the message has
pub struct Comparison {
    /// The data.
    pub id: u16,
    /// How: 1 is less, 2 is greater, 3 is equal and 4 is not equal.
    pub logic: u8,
    /// The number.
    pub value: u32,
    /// How far the value has to go back before it counts again, in percent.
    pub hysteresis: u8,
    /// Whether the value has a sign.
    pub signed: bool,
    /// How many bits it has, 0 to 31; 0 is all of the data.
    pub bits: u8,
    /// At which bit it starts, 0 to 1023.
    pub offset: u16,
}

/// Sets up, starts or stops events.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub struct EventRequest {
    /// What to do.
    pub event: Event,
    /// Whether to keep it when the control unit restarts.
    pub store: bool,
    /// For how long to watch, such as [`WINDOW_INFINITE`].
    pub window: u8,
    /// The request whose answer is sent, for those that set up an event.
    pub response: Vec<u8>,
}

impl EventRequest {
    /// Without storing it, and for ever.
    pub const fn new(event: Event) -> Self {
        Self {
            event,
            store: false,
            window: WINDOW_INFINITE,
            response: Vec::new(),
        }
    }

    /// Whose answer to send, as an encoded [`Request`](crate::Request).
    #[must_use]
    pub fn with_response(mut self, request: impl Into<Vec<u8>>) -> Self {
        self.response = request.into();
        self
    }

    /// With another window.
    #[must_use]
    pub const fn with_window(mut self, window: u8) -> Self {
        self.window = window;
        self
    }

    /// Also after the control unit restarts.
    #[must_use]
    pub const fn stored(mut self) -> Self {
        self.store = true;
        self
    }

    /// The sub-function.
    pub const fn kind(&self) -> u8 {
        let kind = match &self.event {
            Event::Stop => 0,
            Event::OnDtcStatus(_) => 1,
            Event::OnChange(_) => 3,
            Event::Report => 4,
            Event::Start => 5,
            Event::Clear => 6,
            Event::OnComparison(_) => 7,
            Event::Other { kind, .. } => *kind & 0x3F,
        };
        kind | if self.store { 0x40 } else { 0 }
    }

    pub(crate) fn put(&self, to: &mut Vec<u8>) -> Result<()> {
        to.push(self.window);
        match &self.event {
            Event::OnDtcStatus(mask) => to.push(mask.bits()),
            Event::OnChange(id) => to.extend(id.to_be_bytes()),
            Event::OnComparison(c) => {
                if c.bits > 31 || c.offset > 1023 {
                    return Err(UdsError::invalid(
                        "a comparison has at most 31 bits, which start at bit 1023 or before",
                    ));
                }
                to.extend(c.id.to_be_bytes());
                to.push(c.logic);
                to.extend(c.value.to_be_bytes());
                to.push(c.hysteresis);
                let place = u16::from(c.signed) << 15 | u16::from(c.bits) << 10 | c.offset;
                to.extend(place.to_be_bytes());
            }
            Event::Other { record, .. } => to.extend_from_slice(record),
            Event::Stop | Event::Report | Event::Start | Event::Clear => return Ok(()),
        }
        to.extend_from_slice(&self.response);
        Ok(())
    }

    pub(crate) fn read(kind: u8, r: &mut Reader<'_>) -> Result<Self> {
        let window = r.u8("window")?;
        let event = match kind & 0x3F {
            0 => Event::Stop,
            1 => Event::OnDtcStatus(StatusMask::from_bits_retain(r.u8("status mask")?)),
            3 => Event::OnChange(r.u16("identifier")?),
            4 => Event::Report,
            5 => Event::Start,
            6 => Event::Clear,
            7 => {
                let (id, logic) = (r.u16("identifier")?, r.u8("comparison")?);
                let value = r.take(4, "number")?;
                let value = u32::from_be_bytes([value[0], value[1], value[2], value[3]]);
                let hysteresis = r.u8("hysteresis")?;
                let place = r.u16("place of the value")?;
                Event::OnComparison(Comparison {
                    id,
                    logic,
                    value,
                    hysteresis,
                    signed: place >> 15 == 1,
                    bits: place.to_be_bytes()[0] >> 2 & 0x1F,
                    offset: place & 0x3FF,
                })
            }
            kind => Event::Other {
                kind,
                record: r.rest(),
            },
        };
        // The control has nothing after the window that would matter.
        let response = r.rest();
        if !response.is_empty() && matches!(kind & 0x3F, 0 | 4 | 5 | 6) {
            let count = response.len();
            return Err(UdsError::malformed(format!(
                "the message has {count} bytes too many"
            )));
        }
        Ok(Self {
            event,
            store: kind & 0x40 != 0,
            window,
            response,
        })
    }
}

/// The answer to an [`EventRequest`].
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub struct EventResponse {
    /// The sub-function that is answered.
    pub kind: u8,
    /// How many events there were, or are set up for [`Event::Report`].
    pub count: u8,
    /// For how long is watched. Not for [`Event::Report`].
    pub window: Option<u8>,
    /// What was asked for, or the events that are set up, as they are.
    pub record: Vec<u8>,
}

impl EventResponse {
    /// The answer to a request.
    ///
    /// # Errors
    ///
    /// [`UdsError::Invalid`] if the request can't be encoded.
    pub fn new(request: &EventRequest, count: u8) -> Result<Self> {
        let mut record = Vec::new();
        request.put(&mut record)?;
        let window = record.remove(0);
        Ok(Self {
            kind: request.kind(),
            count,
            window: (request.event != Event::Report).then_some(window),
            record,
        })
    }

    pub(crate) fn put(&self, to: &mut Vec<u8>) {
        to.push(self.count);
        to.extend(self.window);
        to.extend_from_slice(&self.record);
    }

    pub(crate) fn read(kind: u8, r: &mut Reader<'_>) -> Result<Self> {
        let count = r.u8("number of events")?;
        let window = if kind & 0x3F == 4 || r.is_empty() {
            None
        } else {
            Some(r.u8("window")?)
        };
        Ok(Self {
            kind,
            count,
            window,
            record: r.rest(),
        })
    }
}
