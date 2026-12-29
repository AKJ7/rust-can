//! Frames as `struct can_frame`, `struct canfd_frame` and `struct canxl_frame`.

use super::sys::{CLASSIC_MTU, FD_MTU};
use crate::{
    DataFrame, ErrorFrame, FdFrame, Frame, FrameError, Id, IdExt as _, RemoteFrame, XlFrame, id,
};

const EXTENDED: u32 = 0x8000_0000;
const REMOTE: u32 = 0x4000_0000;
const ERROR: u32 = 0x2000_0000;
const EXTENDED_MASK: u32 = 0x1FFF_FFFF;

const BRS: u8 = 0x01;
const ESI: u8 = 0x02;
const FDF: u8 = 0x04;

/// Both of the first structs start with the identifier, length and flags; the data follows.
const DATA: usize = 8;

const SEC: u8 = 0x01;
const RRS: u8 = 0x02;
/// Set in every XL frame, where the others have a length of at most 64.
const XLF: u8 = 0x80;
const VCID_SHIFT: u32 = 16;
/// `CANXL_HDR_SIZE`: where the data of an XL frame starts.
const XL_DATA: usize = 12;

/// The bytes of a frame to write.
#[derive(Debug)]
pub(super) enum Encoded {
    Short([u8; FD_MTU], usize),
    Xl(Vec<u8>),
}

impl AsRef<[u8]> for Encoded {
    fn as_ref(&self) -> &[u8] {
        match self {
            Self::Short(bytes, size) => &bytes[..*size],
            Self::Xl(bytes) => bytes,
        }
    }
}

fn raw_id(id: Id) -> u32 {
    id.as_raw() | if id.is_extended() { EXTENDED } else { 0 }
}

/// The bytes to write. `None` for frames `SocketCAN` can't send.
#[allow(clippy::cast_possible_truncation)] // at most 64
pub(super) fn encode(frame: &Frame) -> Option<Encoded> {
    let (id, len, flags, size) = match frame {
        Frame::Data(f) => (raw_id(f.id()), f.len() as u8, 0, CLASSIC_MTU),
        Frame::Remote(f) => (raw_id(f.id()) | REMOTE, f.dlc(), 0, CLASSIC_MTU),
        Frame::Fd(f) => {
            let brs = if f.brs() { BRS } else { 0 };
            let esi = if f.esi() { ESI } else { 0 };
            (raw_id(f.id()), f.len() as u8, FDF | brs | esi, FD_MTU)
        }
        Frame::Xl(f) => return Some(Encoded::Xl(encode_xl(f))),
        _ => return None,
    };
    let mut bytes = [0; FD_MTU];
    bytes[..4].copy_from_slice(&id.to_ne_bytes());
    bytes[4] = len;
    bytes[5] = flags;
    bytes[DATA..DATA + frame.len()].copy_from_slice(frame.data());
    Some(Encoded::Short(bytes, size))
}

#[allow(clippy::cast_possible_truncation)] // at most 2048
fn encode_xl(f: &XlFrame) -> Vec<u8> {
    let priority = u32::from(f.priority()) | u32::from(f.vcid()) << VCID_SHIFT;
    let sec = if f.sec() { SEC } else { 0 };
    let rrs = if f.rrs() { RRS } else { 0 };
    let mut bytes = Vec::with_capacity(XL_DATA + f.len());
    bytes.extend(priority.to_ne_bytes());
    bytes.extend([XLF | sec | rrs, f.sdt()]);
    bytes.extend((f.len() as u16).to_ne_bytes());
    bytes.extend(f.af().to_ne_bytes());
    bytes.extend(f.data());
    bytes
}

fn decode_xl(bytes: &[u8]) -> Result<Frame, FrameError> {
    let word =
        |at: usize| u32::from_ne_bytes([bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]]);
    let (priority, flags) = (word(0), bytes[4]);
    let len = usize::from(u16::from_ne_bytes([bytes[6], bytes[7]]));
    let max = bytes.len() - XL_DATA;
    let data = bytes[XL_DATA..].get(..len);
    let data = data.ok_or(FrameError::InvalidLength { len, min: 1, max })?;
    #[allow(clippy::cast_possible_truncation)] // masked
    let (vcid, priority) = ((priority >> VCID_SHIFT) as u8, (priority & 0x7FF) as u16);
    Ok(XlFrame::new(priority, data)?
        .with_vcid(vcid)
        .with_sdt(bytes[5])
        .with_af(word(8))
        .with_sec(flags & SEC != 0)
        .with_rrs(flags & RRS != 0)
        .into())
}

/// The frame in these bytes. `None` if they are none of the structs.
pub(super) fn decode(bytes: &[u8]) -> Option<Result<Frame, FrameError>> {
    // XL frames have any length, also those of the others.
    if bytes.len() > XL_DATA && bytes[4] & XLF != 0 {
        return Some(decode_xl(bytes));
    }
    let fd = match bytes.len() {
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
    use crate::ErrorClass;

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
            XlFrame::new(0x7FF, &[7; 2048]).unwrap().into(),
            // As long as a classic frame and an FD frame.
            XlFrame::new(1, &[7; 4]).unwrap().with_sec(true).into(),
            XlFrame::new(2, &[7; 60])
                .unwrap()
                .with_vcid(0xFE)
                .with_sdt(3)
                .with_af(0xDEAD_BEEF)
                .with_rrs(true)
                .into(),
        ] {
            let bytes = encode(&frame).unwrap();
            assert_eq!(decode(bytes.as_ref()).unwrap().unwrap(), frame);
        }
        assert!(encode(&ErrorFrame::default().into()).is_none());
    }

    #[test]
    #[cfg(target_endian = "little")]
    fn xl_frames_are_laid_out_as_the_kernel_wants() {
        let frame = XlFrame::new(0x123, &[0xAA]).unwrap();
        let frame = frame.with_vcid(0x45).with_sdt(6).with_af(0x0102_0304);
        let expected = [0x23, 0x01, 0x45, 0, 0x80, 6, 1, 0, 4, 3, 2, 1, 0xAA];
        assert_eq!(encode(&frame.into()).unwrap().as_ref(), expected);
    }

    #[test]
    fn odd_input() {
        let mut bytes = [0; FD_MTU];
        assert!(decode(&bytes[..20]).is_none());
        assert!(decode(&[]).is_none());
        assert!(decode(&[0x80; 12]).is_none());
        bytes[4] = 9;
        assert!(decode(&bytes[..CLASSIC_MTU]).unwrap().is_err());
        bytes[4] = 65;
        assert!(decode(&bytes).unwrap().is_err());
        // An XL frame without data, and with less than it says.
        bytes[4] = XLF;
        assert!(decode(&bytes).unwrap().is_err());
        bytes[6..8].copy_from_slice(&61u16.to_ne_bytes());
        assert!(decode(&bytes).unwrap().is_err());
        bytes[4] = 0;
        bytes[..4].copy_from_slice(&(ERROR | 0x40).to_ne_bytes());
        let Frame::Error(e) = decode(&bytes[..CLASSIC_MTU]).unwrap().unwrap() else {
            panic!("not an error frame");
        };
        assert_eq!(e.class, ErrorClass::BUS_OFF);
    }
}
