//! [`Raw`]: a frame's fields, as vendors' structs have them.

use canbus_core::{DataFrame, FdFrame, Frame, IdExt as _, RemoteFrame, id};

/// A frame without its data.
#[derive(Debug, Clone, Copy, Default)]
#[allow(clippy::struct_excessive_bools)] // they are flags
pub struct Raw {
    /// The identifier, without flags.
    pub id: u32,
    /// Whether it has 29 bits.
    pub extended: bool,
    /// Whether it is a remote frame.
    pub remote: bool,
    /// Whether it is a CAN FD frame.
    pub fd: bool,
    /// Whether its data is faster.
    pub brs: bool,
    /// Whether the sender is error passive.
    pub esi: bool,
    /// The length as it is on the bus: up to 15 for CAN FD.
    pub dlc: u8,
}

const LENGTHS: [usize; 16] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64];

impl Raw {
    /// The fields of a frame. `None` for an error frame.
    pub fn new(frame: &Frame) -> Option<Self> {
        let id = frame.id()?;
        let (brs, esi) = match frame {
            Frame::Fd(f) => (f.brs(), f.esi()),
            _ => (false, false),
        };
        Some(Self {
            id: id.as_raw(),
            extended: id.is_extended(),
            remote: matches!(frame, Frame::Remote(_)),
            fd: matches!(frame, Frame::Fd(_)),
            brs,
            esi,
            dlc: frame.dlc()?,
        })
    }

    /// How many bytes [`dlc`](Self::dlc) stands for.
    pub fn len(&self) -> usize {
        LENGTHS[usize::from(self.dlc & 15)]
    }

    /// Whether there is no data.
    pub fn is_empty(&self) -> bool {
        self.dlc == 0
    }

    /// The length code for a number of bytes that a frame can have.
    pub fn dlc_of(len: usize) -> Option<u8> {
        let code = LENGTHS.iter().position(|l| *l == len)?;
        u8::try_from(code).ok()
    }

    /// The frame. `None` if there can't be such a one, or `data` is too short.
    pub fn frame(&self, data: &[u8]) -> Option<Frame> {
        let id = if self.extended {
            id::extended(self.id).ok()?
        } else {
            id::standard(u16::try_from(self.id).ok()?).ok()?
        };
        if self.remote {
            return Some(RemoteFrame::new(id, self.dlc).ok()?.into());
        }
        let data = data.get(..self.len())?;
        Some(if self.fd {
            let frame = FdFrame::new(id, data).ok()?;
            frame.with_brs(self.brs).with_esi(self.esi).into()
        } else {
            DataFrame::new(id, data).ok()?.into()
        })
    }
}
