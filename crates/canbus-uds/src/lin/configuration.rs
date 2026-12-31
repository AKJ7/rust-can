//! What configures nodes: their address, the identifiers of their frames, and who they are.

use alloc::format;
use alloc::vec::Vec;
use std::time::Instant;

use canbus_core::lin::{LinBus, LinId};

use super::{BROADCAST_NAD, FUNCTIONAL_NAD, LinTp};
use crate::error::{Result, UdsError};
use crate::service::{Nrc, Service};
use crate::transport::Transport as _;

const ASSIGN_NAD: u8 = 0xB0;
const ASSIGN_FRAME_ID: u8 = 0xB1;
const READ_BY_ID: u8 = 0xB2;
const CONDITIONAL_CHANGE_NAD: u8 = 0xB3;
const DATA_DUMP: u8 = 0xB4;
const SAVE_CONFIGURATION: u8 = 0xB6;
const ASSIGN_FRAME_ID_RANGE: u8 = 0xB7;
const NEGATIVE: u8 = 0x7F;

/// Which product a node is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ProductId {
    /// Who makes it, by a number that the LIN consortium gave.
    pub supplier: u16,
    /// What it does.
    pub function: u16,
    /// Which variant it is.
    pub variant: u8,
}

impl ProductId {
    /// Every product, in requests.
    pub const ANY: Self = Self {
        supplier: 0x7FFF,
        function: 0xFFFF,
        variant: 0xFF,
    };

    /// A product, of any variant.
    pub const fn new(supplier: u16, function: u16) -> Self {
        Self {
            supplier,
            function,
            variant: 0xFF,
        }
    }

    fn bytes(self) -> [u8; 4] {
        let ([s0, s1], [f0, f1]) = (self.supplier.to_le_bytes(), self.function.to_le_bytes());
        [s0, s1, f0, f1]
    }
}

/// What becomes of the identifier of a frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum FrameIdChange {
    /// It stays as it is.
    Keep,
    /// The node no longer takes part in the frame.
    Remove,
    /// The frame has this one now.
    Set(LinId),
}

impl FrameIdChange {
    const fn byte(self) -> u8 {
        match self {
            Self::Keep => 0xFF,
            Self::Remove => 0,
            Self::Set(id) => id.protected(),
        }
    }
}

/// These need a [`LinTp::master`]. A node that doesn't know a request may keep silent, which is
/// [`UdsError::Timeout`], or refuse it, which is [`UdsError::Negative`].
impl<B: LinBus> LinTp<B> {
    /// Sends a request that fits into one frame, and returns what follows the service in the
    /// answer.
    fn configure(&mut self, service: u8, data: &[u8]) -> Result<Vec<u8>> {
        while self.recv(Some(core::time::Duration::ZERO))?.is_some() {}
        let mut request = Vec::from([service]);
        request.extend(data);
        self.send(&request)?;
        let deadline = Instant::now() + self.timeout;
        loop {
            let left = deadline.saturating_duration_since(Instant::now());
            let answer = self.recv(Some(left))?.ok_or(UdsError::Timeout)?;
            match answer[..] {
                [NEGATIVE, of, code, ..] if of == service => {
                    return Err(UdsError::Negative {
                        service: Service(service),
                        code: Nrc(code),
                    });
                }
                [first, ref rest @ ..] if first == service | 0x40 => return Ok(rest.to_vec()),
                // The answer to something else.
                _ => {}
            }
        }
    }

    fn check_new_nad(nad: u8) -> Result<()> {
        if matches!(nad, 0 | FUNCTIONAL_NAD | BROADCAST_NAD) {
            return Err(UdsError::invalid(format!(
                "{nad:#04X} can't be the address of one LIN node"
            )));
        }
        Ok(())
    }

    /// Gives the node another address, which this talks to from then on. The address until then
    /// has to be the node's initial one. Only a node that is this product takes it.
    ///
    /// # Errors
    ///
    /// [`UdsError::Invalid`] for an address that can't be one, and those of any request.
    pub fn assign_nad(&mut self, product: ProductId, nad: u8) -> Result<()> {
        Self::check_new_nad(nad)?;
        let [s0, s1, f0, f1] = product.bytes();
        self.configure(ASSIGN_NAD, &[s0, s1, f0, f1, nad])?;
        self.set_nad(nad)
    }

    /// Gives another address to those nodes for which a bit is set in something that they can
    /// be asked for: `byte`, counted from 1, of what [`LinTp::read_by_id`] reads with `id`, is
    /// combined with `invert` by exclusive or, then with `mask` by and, and is not 0.
    ///
    /// # Errors
    ///
    /// Those of [`LinTp::assign_nad`].
    pub fn change_nad_if(&mut self, id: u8, byte: u8, mask: u8, invert: u8, nad: u8) -> Result<()> {
        Self::check_new_nad(nad)?;
        self.configure(CONDITIONAL_CHANGE_NAD, &[id, byte, mask, invert, nad])?;
        self.set_nad(nad)
    }

    /// Changes the identifiers of up to four frames, from the one with the number `first` in the
    /// node's list of configurable frames on. From LIN 2.1 on.
    ///
    /// # Errors
    ///
    /// [`UdsError::Invalid`] for more than four, and those of any request.
    pub fn assign_frame_ids(&mut self, first: u8, changes: &[FrameIdChange]) -> Result<()> {
        if changes.len() > 4 {
            return Err(UdsError::invalid("one request is for up to four frames"));
        }
        let mut data = [first, 0xFF, 0xFF, 0xFF, 0xFF];
        for (byte, change) in data[1..].iter_mut().zip(changes) {
            *byte = change.byte();
        }
        self.configure(ASSIGN_FRAME_ID_RANGE, &data).map(drop)
    }

    /// Gives a frame an identifier, by the message identifier that the node has for it. Only in
    /// LIN 2.0.
    ///
    /// # Errors
    ///
    /// Those of any request.
    pub fn assign_frame_id(&mut self, supplier: u16, message: u16, id: LinId) -> Result<()> {
        let ([s0, s1], [m0, m1]) = (supplier.to_le_bytes(), message.to_le_bytes());
        self.configure(ASSIGN_FRAME_ID, &[s0, s1, m0, m1, id.protected()])
            .map(drop)
    }

    /// Has the node keep its configuration when it is switched off.
    ///
    /// # Errors
    ///
    /// Those of any request.
    pub fn save_configuration(&mut self) -> Result<()> {
        self.configure(SAVE_CONFIGURATION, &[]).map(drop)
    }

    /// Sends five bytes whose meaning only the supplier knows, and returns the answer.
    ///
    /// # Errors
    ///
    /// Those of any request.
    pub fn data_dump(&mut self, data: [u8; 5]) -> Result<Vec<u8>> {
        self.configure(DATA_DUMP, &data)
    }

    /// Reads something from the node, if it is this product: 0 is its product identification, 1
    /// its serial number, and 32 to 63 are the supplier's.
    ///
    /// # Errors
    ///
    /// Those of any request.
    pub fn read_by_id(&mut self, id: u8, product: ProductId) -> Result<Vec<u8>> {
        let [s0, s1, f0, f1] = product.bytes();
        self.configure(READ_BY_ID, &[id, s0, s1, f0, f1])
    }

    /// Reads which product the node is.
    ///
    /// # Errors
    ///
    /// [`UdsError::Malformed`] if the answer is too short, and those of any request.
    pub fn read_product_id(&mut self) -> Result<ProductId> {
        match self.read_by_id(0, ProductId::ANY)?[..] {
            [s0, s1, f0, f1, variant, ..] => Ok(ProductId {
                supplier: u16::from_le_bytes([s0, s1]),
                function: u16::from_le_bytes([f0, f1]),
                variant,
            }),
            _ => Err(UdsError::malformed(
                "the product identification has less than 5 bytes",
            )),
        }
    }

    /// Reads the node's serial number.
    ///
    /// # Errors
    ///
    /// Those of [`LinTp::read_product_id`].
    pub fn read_serial_number(&mut self) -> Result<u32> {
        match self.read_by_id(1, ProductId::ANY)?[..] {
            [a, b, c, d, ..] => Ok(u32::from_le_bytes([a, b, c, d])),
            _ => Err(UdsError::malformed(
                "the serial number has less than 4 bytes",
            )),
        }
    }
}
