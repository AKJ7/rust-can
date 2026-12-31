//! BLF, the binary format of Vector's programs, below the level of messages: every object
//! of a file with [`Reader`], also those that are no CAN messages.
//!
//! [`read`](crate::read) and [`create`](crate::create) are all it takes for the messages.
//!
//! ```no_run
//! let mut file = canbus_io::blf::Reader::open("drive.blf")?;
//! println!("recorded from {:?} to {:?}", file.header().start, file.header().end);
//! while let Some(object) = file.next_object()? {
//!     match object.message() {
//!         Some(msg) => println!("{:?}", msg?),
//!         None => match object.lin_message() {
//!             Some(msg) => println!("LIN: {:?}", msg?),
//!             None => println!("type {}, {} bytes", object.kind(), object.data().len()),
//!         },
//!     }
//! }
//! # Ok::<(), canbus_core::Error>(())
//! ```

mod lin;
mod read;
mod write;

use canbus_core::{
    DataFrame, Direction, Error, ErrorClass, ErrorFrame, ErrorKind, FdFrame, Frame, Message,
    RemoteFrame, Result, Timestamp, TimestampSource, XlFrame, frame::dlc_to_len,
};
use chrono::{DateTime, Datelike as _, NaiveDate, Timelike as _};

use crate::text::{LineError, make_id};

pub use read::Reader;
pub(crate) use write::Writer;

const FILE_SIGNATURE: &[u8; 4] = b"LOGG";
const OBJECT_SIGNATURE: &[u8; 4] = b"LOBJ";
/// The size of the file header that is written, and that of the part that is used.
const FILE_HEADER_SIZE: u16 = 144;
const FILE_HEADER_USED: usize = 72;
/// What every object starts with: signature, sizes and type.
const BASE_HEADER_SIZE: usize = 16;
/// The same with flags and a time.
const OBJECT_HEADER_SIZE: usize = 32;

const CAN_MESSAGE: u32 = 1;
const CAN_ERROR: u32 = 2;
const LOG_CONTAINER: u32 = 10;
const CAN_ERROR_EXT: u32 = 73;
const CAN_MESSAGE2: u32 = 86;
const GLOBAL_MARKER: u32 = 96;
const CAN_FD_MESSAGE: u32 = 100;
const CAN_FD_MESSAGE_64: u32 = 101;
const CAN_FD_ERROR_64: u32 = 104;

/// A frame on a channel with CAN XL, which can also be one of CAN FD or a classic one. Its
/// layout is from Wireshark's `blf.h`.
const CAN_XL: u32 = 139;

const NOT_COMPRESSED: u16 = 0;
const ZLIB: u16 = 2;

/// The flag of objects whose time is in units of 10 µs. Otherwise it is nanoseconds.
const TIME_TEN_MICROS: u32 = 1;
const TIME_NANOS: u32 = 2;

const ID_EXTENDED: u32 = 0x8000_0000;
const ID_MASK: u32 = 0x1FFF_FFFF;
const FLAG_TX: u8 = 0x01;
const FLAG_REMOTE: u8 = 0x80;
const FD_EDL: u8 = 1;
const FD_BRS: u8 = 2;
const FD_ESI: u8 = 4;
const FD64_REMOTE: u32 = 0x10;
const FD64_EDL: u32 = 0x1000;
const FD64_BRS: u32 = 0x2000;
const FD64_ESI: u32 = 0x4000;
/// The size of the fixed part of a `CAN_FD_MESSAGE_64`, which the data follows.
const FD64_SIZE: usize = 40;

/// The size of the fixed part of a `CAN_XL`, which the data follows.
const XL_SIZE: usize = 104;
const XL_XLF: u32 = 0x40_0000;
const XL_RRS: u32 = 0x80_0000;
const XL_SEC: u32 = 0x100_0000;

/// The start of 1990, in nanoseconds. Earlier start times are not written, as in
/// python-can.
const EARLIEST: u64 = 631_152_000 * 1_000_000_000;

fn u16_at(bytes: &[u8], at: usize) -> Option<u16> {
    Some(u16::from_le_bytes(*bytes.get(at..)?.first_chunk()?))
}

fn u32_at(bytes: &[u8], at: usize) -> Option<u32> {
    Some(u32::from_le_bytes(*bytes.get(at..)?.first_chunk()?))
}

fn u64_at(bytes: &[u8], at: usize) -> Option<u64> {
    Some(u64::from_le_bytes(*bytes.get(at..)?.first_chunk()?))
}

/// What the header of a file says about it. All of it can be missing or wrong if the
/// program that wrote the file crashed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub struct Header {
    /// When the recording started, to the millisecond.
    pub start: Option<Timestamp>,
    /// When it ended, to the millisecond.
    pub end: Option<Timestamp>,
    /// How many objects there are.
    pub objects: u32,
    /// The size of the file, in bytes.
    pub file_size: u64,
    /// The size that it would have without compression, in bytes.
    pub uncompressed_size: u64,
}

impl Header {
    /// Reads the header, and returns its whole size too.
    fn decode(bytes: &[u8; FILE_HEADER_USED]) -> Option<(Self, usize)> {
        if !bytes.starts_with(FILE_SIGNATURE) {
            return None;
        }
        let header = Self {
            file_size: u64_at(bytes, 16)?,
            uncompressed_size: u64_at(bytes, 24)?,
            objects: u32_at(bytes, 32)?,
            start: decode_time(&bytes[40..56]),
            end: decode_time(&bytes[56..72]),
        };
        let size = u32_at(bytes, 4)? as usize;
        (size >= FILE_HEADER_USED).then_some((header, size))
    }

    fn encode(&self) -> [u8; FILE_HEADER_SIZE as usize] {
        let mut bytes = [0; FILE_HEADER_SIZE as usize];
        bytes[..4].copy_from_slice(FILE_SIGNATURE);
        bytes[4..8].copy_from_slice(&u32::from(FILE_HEADER_SIZE).to_le_bytes());
        // An application's number and version, then the format's version. As python-can.
        bytes[8..16].copy_from_slice(&[5, 0, 0, 0, 2, 6, 8, 1]);
        bytes[16..24].copy_from_slice(&self.file_size.to_le_bytes());
        bytes[24..32].copy_from_slice(&self.uncompressed_size.to_le_bytes());
        bytes[32..36].copy_from_slice(&self.objects.to_le_bytes());
        bytes[40..56].copy_from_slice(&encode_time(self.start));
        bytes[56..72].copy_from_slice(&encode_time(self.end));
        bytes
    }
}

/// Reads a Windows `SYSTEMTIME`, which is UTC here, as python-can has it.
fn decode_time(bytes: &[u8]) -> Option<Timestamp> {
    let part = |i: usize| u16_at(bytes, 2 * i).map(u32::from);
    let date = NaiveDate::from_ymd_opt(i32::from(u16_at(bytes, 0)?), part(1)?, part(3)?)?;
    let time = date.and_hms_milli_opt(part(4)?, part(5)?, part(6)?, part(7)?)?;
    let nanos = u64::try_from(time.and_utc().timestamp_nanos_opt()?).ok()?;
    Some(Timestamp::from_nanos(nanos, TimestampSource::Unknown))
}

fn encode_time(time: Option<Timestamp>) -> [u8; 16] {
    let mut bytes = [0; 16];
    let Some(nanos) = time.map(|t| t.as_nanos()).filter(|n| *n >= EARLIEST) else {
        return bytes;
    };
    let Some(time) = i64::try_from(nanos / 1_000_000)
        .ok()
        .and_then(DateTime::from_timestamp_millis)
    else {
        return bytes;
    };
    let parts = [
        time.year().unsigned_abs(),
        time.month(),
        time.weekday().num_days_from_sunday(),
        time.day(),
        time.hour(),
        time.minute(),
        time.second(),
        time.timestamp_subsec_millis(),
    ];
    for (to, part) in bytes.chunks_exact_mut(2).zip(parts) {
        to.copy_from_slice(&u16::try_from(part).unwrap_or(0).to_le_bytes());
    }
    bytes
}

/// An object of a BLF file.
#[derive(Debug, Clone, Copy)]
pub struct Object<'a> {
    kind: u32,
    /// When the recording started, in nanoseconds.
    start: u64,
    header: &'a [u8],
    data: &'a [u8],
}

impl<'a> Object<'a> {
    /// Its type, as a number of Vector's: 1 and 86 are classic CAN frames, 100 and 101 CAN
    /// FD frames, 65 is text, and so on.
    pub fn kind(&self) -> u32 {
        self.kind
    }

    /// Its header, starting with the signature `LOBJ`.
    pub fn header(&self) -> &'a [u8] {
        self.header
    }

    /// What follows the header.
    pub fn data(&self) -> &'a [u8] {
        self.data
    }

    /// When it was recorded. `None` if its header has no time.
    pub fn timestamp(&self) -> Option<Timestamp> {
        let flags = u32_at(self.header, BASE_HEADER_SIZE)?;
        let time = u64_at(self.header, OBJECT_HEADER_SIZE - 8)?;
        let unit = if flags == TIME_TEN_MICROS { 10_000 } else { 1 };
        let nanos = time.saturating_mul(unit).saturating_add(self.start);
        Some(Timestamp::from_nanos(nanos, TimestampSource::Unknown))
    }

    /// The message in it, if this type of object holds one.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::InvalidInput`] if the object is malformed.
    pub fn message(&self) -> Option<Result<Message>> {
        self.decode()
            .map(|result| result.map_err(|e| self.malformed(e)))
    }

    fn malformed(&self, e: LineError) -> Error {
        match e {
            LineError::Skip(why) => Error::new(
                ErrorKind::InvalidInput,
                format!("a BLF object of type {} is malformed: {why}", self.kind),
            ),
            LineError::Fatal(e) => e,
        }
    }

    fn decode(&self) -> Option<Result<Message, LineError>> {
        let parsed = match self.kind {
            CAN_MESSAGE | CAN_MESSAGE2 => self.classic(),
            CAN_FD_MESSAGE => self.fd(),
            CAN_FD_MESSAGE_64 => self.fd_64(),
            CAN_XL => self.xl(),
            CAN_ERROR | CAN_ERROR_EXT => {
                Ok(u16_at(self.data, 0).map(|channel| (channel, false, bus_error())))
            }
            CAN_FD_ERROR_64 => Ok(self
                .data
                .first()
                .map(|channel| (u16::from(*channel), false, bus_error()))),
            _ => return None,
        };
        Some(parsed.and_then(|parsed| {
            let (channel, tx, frame) = parsed.ok_or("it is too short")?;
            let time = self.timestamp().ok_or("it has no time")?;
            let mut msg = Message::new(frame, time);
            // They count from 1.
            if let Some(index) = channel.checked_sub(1) {
                msg = msg.with_channel(u32::from(index));
            }
            if tx {
                msg = msg.with_direction(Direction::Tx);
            }
            Ok(msg)
        }))
    }

    fn classic(&self) -> Parsed {
        let Some((head, bytes)) = self.data.split_first_chunk::<8>() else {
            return Ok(None);
        };
        let channel = u16::from_le_bytes([head[0], head[1]]);
        let (flags, dlc) = (head[2], head[3]);
        let id = u32::from_le_bytes([head[4], head[5], head[6], head[7]]);
        let kind = Kind {
            remote: flags & FLAG_REMOTE != 0,
            ..Kind::default()
        };
        let Some(bytes) = bytes.get(..8) else {
            return Ok(None);
        };
        let frame = frame(id, dlc, kind, &bytes[..usize::from(dlc.min(8))])?;
        Ok(Some((channel, flags & FLAG_TX != 0, frame)))
    }

    fn fd(&self) -> Parsed {
        let (Some(head), Some(bytes)) = (self.data.get(..20), self.data.get(20..)) else {
            return Ok(None);
        };
        let channel = u16::from_le_bytes([head[0], head[1]]);
        let (flags, dlc) = (head[2], head[3]);
        let id = u32::from_le_bytes([head[4], head[5], head[6], head[7]]);
        let (fd_flags, valid) = (head[13], usize::from(head[14]));
        let kind = Kind {
            remote: flags & FLAG_REMOTE != 0,
            fd: fd_flags & FD_EDL != 0,
            brs: fd_flags & FD_BRS != 0,
            esi: fd_flags & FD_ESI != 0,
        };
        let Some(bytes) = bytes.get(..valid.min(64)) else {
            return Ok(None);
        };
        Ok(Some((
            channel,
            flags & FLAG_TX != 0,
            frame(id, dlc, kind, bytes)?,
        )))
    }

    fn fd_64(&self) -> Parsed {
        let (Some(head), Some(bytes)) = (self.data.get(..FD64_SIZE), self.data.get(FD64_SIZE..))
        else {
            return Ok(None);
        };
        let (channel, dlc, valid) = (head[0], head[1], usize::from(head[2]).min(64));
        let id = u32_at(head, 4).unwrap_or_default();
        let flags = u32_at(head, 12).unwrap_or_default();
        let (tx, extra) = (head[34] != 0, usize::from(head[35]));
        let kind = Kind {
            remote: flags & FD64_REMOTE != 0,
            fd: flags & FD64_EDL != 0,
            brs: flags & FD64_BRS != 0,
            esi: flags & FD64_ESI != 0,
        };
        // Other fields can follow the data, and there can be less of it than it says. The
        // rest is zeros then.
        let end = match extra.checked_sub(self.header.len() + FD64_SIZE) {
            Some(end) => end.min(bytes.len()),
            None if extra == 0 => bytes.len(),
            None => 0,
        };
        let present = &bytes[..end.min(valid)];
        let mut padded = [0; 64];
        padded[..present.len()].copy_from_slice(present);
        let frame = frame(id, dlc, kind, &padded[..valid])?;
        Ok(Some((u16::from(channel), tx, frame)))
    }
}

impl Object<'_> {
    fn xl(&self) -> Parsed {
        let (Some(head), Some(bytes)) = (self.data.get(..XL_SIZE), self.data.get(XL_SIZE..)) else {
            return Ok(None);
        };
        let channel = u16::from(head[0]);
        let tx = head[2] != 0;
        let number = |at| u32_at(head, at).unwrap_or_default();
        let (id, flags) = (number(12), number(48));
        let len = usize::from(u16_at(head, 20).unwrap_or_default());
        let Some(bytes) = bytes.get(..len) else {
            return Ok(None);
        };
        if flags & XL_XLF == 0 {
            // The flags are those of CAN_FD_MESSAGE_64.
            let kind = Kind {
                remote: flags & FD64_REMOTE != 0,
                fd: flags & FD64_EDL != 0,
                brs: flags & FD64_BRS != 0,
                esi: flags & FD64_ESI != 0,
            };
            let extended = if id & ID_MASK > 0x7FF { ID_EXTENDED } else { 0 };
            let dlc = u8::try_from(u16_at(head, 18).unwrap_or_default()).unwrap_or(u8::MAX);
            return Ok(Some((channel, tx, frame(id | extended, dlc, kind, bytes)?)));
        }
        #[allow(clippy::cast_possible_truncation)] // 11 bits
        let priority = (id & 0x7FF) as u16;
        let frame = XlFrame::new(priority, bytes)?
            .with_sdt(head[16])
            .with_vcid(head[26])
            .with_af(number(28))
            .with_sec(flags & XL_SEC != 0)
            .with_rrs(flags & XL_RRS != 0);
        Ok(Some((channel, tx, frame.into())))
    }
}

/// Channel, whether it was sent, and the frame. `None` if the object is too short.
type Parsed = Result<Option<(u16, bool, Frame)>, LineError>;

#[derive(Clone, Copy, Default)]
#[allow(clippy::struct_excessive_bools)] // as the format has them
struct Kind {
    remote: bool,
    fd: bool,
    brs: bool,
    esi: bool,
}

fn bus_error() -> Frame {
    ErrorFrame::new(ErrorClass::BUS_ERROR).into()
}

fn frame(id: u32, dlc: u8, kind: Kind, bytes: &[u8]) -> Result<Frame, LineError> {
    let id = make_id(id & ID_MASK, id & ID_EXTENDED != 0)?;
    Ok(if kind.remote {
        RemoteFrame::new(id, dlc.min(8))?.into()
    } else if kind.fd {
        // The DLC says how long the frame was, whatever part of it is in the file.
        let len = dlc_to_len(dlc).ok_or("the DLC is malformed")?;
        let mut data = [0; 64];
        let present = bytes.len().min(len);
        data[..present].copy_from_slice(&bytes[..present]);
        let frame = FdFrame::new(id, &data[..len])?;
        frame.with_brs(kind.brs).with_esi(kind.esi).into()
    } else {
        DataFrame::new(id, &bytes[..bytes.len().min(8)])?.into()
    })
}
