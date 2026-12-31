//! [`Kw1281Client`]: a tester that asks one module.

use alloc::boxed::Box;
use alloc::format;
use alloc::vec::Vec;
use core::fmt;
use core::time::Duration;
use std::time::Instant;

use canbus_core::{Bus, DataFrame, Direction, Error, FdFrame, Filter, Frame, Id, IdExt as _, id};

use super::{
    AFTER_WAKE_UP, BASE, Block, Fault, Identification, MeasuredValue, Title, faults, has_more,
};
use crate::error::{Result, UdsError};

/// A module has 3 s to start a block, which then takes a while.
const TIMEOUT: Duration = Duration::from_secs(4);
/// The first answer can come after waking up, and all that the module says then.
const FIRST_TIMEOUT: Duration = Duration::from_secs(8);
const SEND_TIMEOUT: Duration = Duration::from_secs(8);
/// How often to ask for more texts.
const MAX_ROUNDS: usize = 8;
/// More blocks than any answer has.
const MAX_BLOCKS: usize = 1024;

/// Asks a module in KW1281, blocking.
///
/// The bus is rust-can's interface `kline_raw` with the protocol `kw1281`. Dropping this
/// leaves the connection to the module open, which [`Kw1281Client::end`] closes.
///
/// ```no_run
/// use canbus_uds::kw1281::Kw1281Client;
///
/// let bus = canbus::open("kline_raw:/dev/ttyUSB0@kw1281".parse()?)?;
/// // The instruments
/// let mut module = Kw1281Client::new(bus, 0x17)?;
/// println!("{}", module.identification()?);
/// for fault in module.faults()? {
///     println!("{fault}, status {:02X}", fault.status);
/// }
/// module.end()?;
/// # Ok::<(), canbus::Error>(())
/// ```
pub struct Kw1281Client<B: Bus = Box<dyn Bus>> {
    bus: B,
    address: u8,
    timeout: Option<Duration>,
    answered: bool,
}

impl<B: Bus> fmt::Debug for Kw1281Client<B> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Kw1281Client")
            .field("bus", self.bus.info())
            .field("address", &self.address)
            .finish_non_exhaustive()
    }
}

impl<B: Bus> Kw1281Client<B> {
    /// Talks to the module with this address, up to `7F`. This replaces the filters of the bus.
    ///
    /// # Errors
    ///
    /// [`UdsError::Invalid`] for a higher address, and [`UdsError::Transport`] if the bus
    /// rejects the filters.
    pub fn new(bus: B, address: u8) -> Result<Self> {
        if address > 0x7F {
            return Err(UdsError::invalid("the address of a module is at most 7F"));
        }
        let mask = 0x1FFF_FFFF & !AFTER_WAKE_UP;
        bus.set_filters(&[Filter::extended(BASE | u32::from(address), mask)])?;
        Ok(Self {
            bus,
            address,
            timeout: None,
            answered: false,
        })
    }

    /// With another time to wait for each block: 4 s by default, and 8 s for the first one, as
    /// the module has to wake up.
    #[must_use]
    pub const fn with_timeout(mut self, timeout: Duration) -> Self {
        self.timeout = Some(timeout);
        self
    }

    /// The bus.
    pub fn bus(&self) -> &B {
        &self.bus
    }

    /// Sends a block and returns those that answer it, without the ACK at their end.
    ///
    /// # Errors
    ///
    /// - [`UdsError::Kw1281`] if the module refuses.
    /// - [`UdsError::Timeout`] if it doesn't answer.
    /// - [`UdsError::Transport`] if sending or receiving fails.
    pub fn request(&mut self, title: Title, data: &[u8]) -> Result<Vec<Block>> {
        // What came too late for the request before.
        for _ in 0..MAX_BLOCKS {
            if self.recv(Some(Duration::ZERO))?.is_none() {
                break;
            }
        }
        self.send(title, data)?;
        let mut blocks = Vec::new();
        while blocks.len() < MAX_BLOCKS {
            let timeout = self.timeout.unwrap_or(if self.answered {
                TIMEOUT
            } else {
                FIRST_TIMEOUT
            });
            let block = self.recv(Some(timeout))?.ok_or(UdsError::Timeout)?;
            self.answered = true;
            match block.title {
                Title::ACK => return Ok(blocks),
                Title::NAK => return Err(UdsError::Kw1281(title)),
                _ => blocks.push(block),
            }
        }
        Err(UdsError::malformed("the answer has no end"))
    }

    fn send(&self, title: Title, data: &[u8]) -> Result<()> {
        let id = id::extended(BASE | u32::from(self.address)).map_err(Error::from)?;
        let data = [&[title.0], data].concat();
        let frame: Frame = if data.len() <= 8 {
            DataFrame::new(id, &data).map_err(Error::from)?.into()
        } else {
            FdFrame::new(id, &data).map_err(Error::from)?.into()
        };
        Ok(self.bus.send(&frame, Some(SEND_TIMEOUT))?)
    }

    fn recv(&self, timeout: Option<Duration>) -> Result<Option<Block>> {
        let deadline = timeout.and_then(|t| Instant::now().checked_add(t));
        loop {
            let left = deadline.map(|d| d.saturating_duration_since(Instant::now()));
            let Some(msg) = self.bus.recv(left)? else {
                return Ok(None);
            };
            let id = msg.frame.id().filter(Id::is_extended);
            // What the module says by itself is not an answer.
            if msg.direction != Direction::Rx
                || id.map(|id| id.as_raw()) != Some(BASE | u32::from(self.address))
            {
                continue;
            }
            if let [title, data @ ..] = msg.frame.data() {
                return Ok(Some(Block {
                    title: Title(*title),
                    data: data.to_vec(),
                }));
            }
        }
    }

    /// Reads what the module says about itself.
    ///
    /// # Errors
    ///
    /// Those of [`Kw1281Client::request`].
    pub fn identification(&mut self) -> Result<Identification> {
        let mut blocks = Vec::new();
        for _ in 0..MAX_ROUNDS {
            let answer = self.request(Title::READ_IDENTIFICATION, &[])?;
            let more = answer.first().is_some_and(has_more);
            blocks.extend(answer);
            if !more {
                break;
            }
        }
        Ok(Identification::from_blocks(&blocks))
    }

    /// Reads the stored fault codes.
    ///
    /// # Errors
    ///
    /// Those of [`Kw1281Client::request`].
    pub fn faults(&mut self) -> Result<Vec<Fault>> {
        let blocks = self.request(Title::READ_FAULTS, &[])?;
        let blocks = blocks.iter().filter(|b| b.title == Title::FAULTS);
        Ok(blocks.flat_map(|b| faults(&b.data)).collect())
    }

    /// Clears the fault codes.
    ///
    /// # Errors
    ///
    /// Those of [`Kw1281Client::request`].
    pub fn clear_faults(&mut self) -> Result<()> {
        self.request(Title::CLEAR_FAULTS, &[]).map(drop)
    }

    /// Reads a group of measured values. Empty if the group has none.
    ///
    /// # Errors
    ///
    /// Those of [`Kw1281Client::request`], and [`UdsError::Malformed`] if something else comes.
    pub fn measured_values(&mut self, group: u8) -> Result<Vec<MeasuredValue>> {
        let mut values = Vec::new();
        for block in self.request(Title::READ_GROUP, &[group])? {
            if block.title != Title::GROUP {
                return Err(unexpected(&block));
            }
            values.extend(MeasuredValue::all(&block.data));
        }
        // No value has formula 0, so these are the end of a CAN FD frame.
        values.retain(|v| (v.formula, v.a, v.b) != (0, 0, 0));
        Ok(values)
    }

    /// Logs in, which some modules want before an adaptation.
    ///
    /// # Errors
    ///
    /// Those of [`Kw1281Client::request`], and [`UdsError::Invalid`] if the workshop's number has
    /// more than three bytes.
    pub fn login(&mut self, code: u16, workshop: u32) -> Result<()> {
        let data = [&code.to_be_bytes()[..], &three(workshop)?].concat();
        self.request(Title::LOGIN, &data).map(drop)
    }

    /// Reads the value of an adaptation channel.
    ///
    /// # Errors
    ///
    /// Those of [`Kw1281Client::request`], and [`UdsError::Malformed`] if the answer is about
    /// another channel.
    pub fn read_adaptation(&mut self, channel: u8) -> Result<u16> {
        self.adaptation(Title::READ_ADAPTATION, channel, &[])
    }

    /// Tries a value, which the module forgets again. Returns the one that it uses.
    ///
    /// # Errors
    ///
    /// Those of [`Kw1281Client::read_adaptation`].
    pub fn test_adaptation(&mut self, channel: u8, value: u16) -> Result<u16> {
        self.adaptation(Title::TEST_ADAPTATION, channel, &value.to_be_bytes())
    }

    /// Stores a value, with the number of the workshop. Returns the one that is stored.
    ///
    /// Channel 0 resets all others in many modules.
    ///
    /// # Errors
    ///
    /// Those of [`Kw1281Client::read_adaptation`], and [`UdsError::Invalid`] if the workshop's
    /// number has more than three bytes.
    pub fn save_adaptation(&mut self, channel: u8, value: u16, workshop: u32) -> Result<u16> {
        let data = [&value.to_be_bytes()[..], &three(workshop)?].concat();
        self.adaptation(Title::SAVE_ADAPTATION, channel, &data)
    }

    fn adaptation(&mut self, title: Title, channel: u8, data: &[u8]) -> Result<u16> {
        let blocks = self.request(title, &[&[channel], data].concat())?;
        let block = blocks
            .first()
            .ok_or_else(|| UdsError::malformed("the answer has no value"))?;
        match block.data[..] {
            [c, high, low, ..] if block.title == Title::ADAPTATION && c == channel => {
                Ok(u16::from_be_bytes([high, low]))
            }
            _ => Err(unexpected(block)),
        }
    }

    /// Ends the connection. The next request wakes the module up again.
    ///
    /// # Errors
    ///
    /// [`UdsError::Transport`] if sending fails.
    pub fn end(&mut self) -> Result<()> {
        // It has no answer.
        self.send(Title::END, &[])?;
        self.answered = false;
        Ok(())
    }
}

fn unexpected(block: &Block) -> UdsError {
    UdsError::malformed(format!(
        "another answer came: {} {:02X?}",
        block.title, block.data
    ))
}

fn three(number: u32) -> Result<[u8; 3]> {
    match number.to_be_bytes() {
        [0, a, b, c] => Ok([a, b, c]),
        _ => Err(UdsError::invalid(
            "the workshop's number is at most 16777215",
        )),
    }
}
