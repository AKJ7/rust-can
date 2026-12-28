//! Frames as `struct can_frame` and `struct canfd_frame`.

use super::sys::{CLASSIC_MTU, FD_MTU};
use crate::{DataFrame, ErrorFrame, FdFrame, Frame, FrameError, Id, IdExt as _, RemoteFrame, id};

const EXTENDED: u32 = 0x8000_0000;
const REMOTE: u32 = 0x4000_0000;
const ERROR: u32 = 0x2000_0000;
const EXTENDED_MASK: u32 = 0x1FFF_FFFF;

const BRS: u8 = 0x01;
const ESI: u8 = 0x02;
const FDF: u8 = 0x04;

/// Both structs start with the identifier, length and flags; the data follows.
const DATA: usize = 8;

fn raw_id(id: Id) -> u32 {
    id.as_raw() | if id.is_extended() { EXTENDED } else { 0 }
}

/// The bytes to write, and how many of them. `None` for frames `SocketCAN` can't send
/// here.
#[allow(clippy::cast_possible_truncation)] // at most 64
pub(super) fn encode(frame: &Frame) -> Option<([u8; FD_MTU], usize)> {
    let (id, len, flags, size) = match frame {
        Frame::Data(f) => (raw_id(f.id()), f.len() as u8, 0, CLASSIC_MTU),
        Frame::Remote(f) => (raw_id(f.id()) | REMOTE, f.dlc(), 0, CLASSIC_MTU),
        Frame::Fd(f) => {
            let brs = if f.brs() { BRS } else { 0 };
            let esi = if f.esi() { ESI } else { 0 };
            (raw_id(f.id()), f.len() as u8, FDF | brs | esi, FD_MTU)
        }
        _ => return None,
    };
    let mut bytes = [0; FD_MTU];
    bytes[..4].copy_from_slice(&id.to_ne_bytes());
    bytes[4] = len;
    bytes[5] = flags;
    bytes[DATA..DATA + frame.len()].copy_from_slice(frame.data());
    Some((bytes, size))
}

/// The frame in the first `size` bytes. `None` if the size is of neither struct.
pub(super) fn decode(bytes: &[u8; FD_MTU], size: usize) -> Option<Result<Frame, FrameError>> {
    let fd = match size {
        CLASSIC_MTU => false,
        FD_MTU => true,
        _ => return None,
    };
    let raw = u32::from_ne_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]);
    let (len, flags) = (bytes[4], bytes[5]);
    Some(if raw & ERROR != 0 {
        let mut data = [0; 8];
        data.copy_from_slice(&bytes[DATA..DATA + 8]);
        Ok(ErrorFrame::from_linux(raw & EXTENDED_MASK, data).into())
    } else {
        frame(raw, len, flags, fd, &bytes[DATA..])
    })
}

fn frame(raw: u32, len: u8, flags: u8, fd: bool, data: &[u8]) -> Result<Frame, FrameError> {
    let id = if raw & EXTENDED != 0 {
        id::extended(raw & EXTENDED_MASK)?
    } else {
        #[allow(clippy::cast_possible_truncation)] // masked
        id::standard((raw & 0x7FF) as u16)?
    };
    if raw & REMOTE != 0 && !fd {
        return Ok(RemoteFrame::new(id, len)?.into());
    }
    let max = if fd { 64 } else { 8 };
    let len = usize::from(len);
    let data = data.get(..len).filter(|_| len <= max);
    let data = data.ok_or(FrameError::InvalidLength { len, min: 0, max })?;
    Ok(if fd {
        FdFrame::new(id, data)?
            .with_brs(flags & BRS != 0)
            .with_esi(flags & ESI != 0)
            .into()
    } else {
        DataFrame::new(id, data)?.into()
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{ErrorClass, XlFrame};

    #[test]
    fn frames_round_trip() {
        let (std, ext) = (id::standard(0x7FF).unwrap(), id::extended(0x7FF).unwrap());
        for frame in [
            Frame::from(DataFrame::new(std, &[1, 2, 3]).unwrap()),
            DataFrame::new(ext, &[]).unwrap().into(),
            RemoteFrame::new(ext, 8).unwrap().into(),
            FdFrame::new(std, &[7; 64]).unwrap().into(),
            FdFrame::new(ext, &[7; 12])
                .unwrap()
                .with_brs(true)
                .with_esi(true)
                .into(),
        ] {
            let (bytes, size) = encode(&frame).unwrap();
            assert_eq!(decode(&bytes, size).unwrap().unwrap(), frame);
        }
        assert!(encode(&XlFrame::new(1, &[1]).unwrap().into()).is_none());
    }

    #[test]
    fn odd_input() {
        let mut bytes = [0; FD_MTU];
        assert!(decode(&bytes, 20).is_none());
        bytes[4] = 9;
        assert!(decode(&bytes, CLASSIC_MTU).unwrap().is_err());
        bytes[4] = 65;
        assert!(decode(&bytes, FD_MTU).unwrap().is_err());
        bytes[..4].copy_from_slice(&(ERROR | 0x40).to_ne_bytes());
        let Frame::Error(e) = decode(&bytes, CLASSIC_MTU).unwrap().unwrap() else {
            panic!("not an error frame");
        };
        assert_eq!(e.class, ErrorClass::BUS_OFF);
    }
}
