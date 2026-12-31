//! Writes the same objects as python-can, which Vector's programs read.

use std::io::Write as _;

use canbus_core::lin::LinMessage;
use canbus_core::{Direction, Frame, Message, Timestamp, TimestampSource, XlFrame};
use flate2::Compression;
use flate2::write::ZlibEncoder;

use super::{
    BASE_HEADER_SIZE, CAN_ERROR_EXT, CAN_FD_MESSAGE, CAN_MESSAGE, CAN_XL, EARLIEST, FD_BRS, FD_EDL,
    FD_ESI, FILE_HEADER_SIZE, FILE_HEADER_USED, FLAG_REMOTE, FLAG_TX, GLOBAL_MARKER, Header,
    ID_EXTENDED, LOG_CONTAINER, NOT_COMPRESSED, OBJECT_HEADER_SIZE, OBJECT_SIGNATURE, TIME_NANOS,
    XL_RRS, XL_SEC, XL_SIZE, XL_XLF, ZLIB,
};
use crate::WriteOptions;
use crate::text::raw_id;

/// How much goes into a container, before compression.
const CONTAINER: usize = 128 * 1024;

/// Turns messages into the bytes of a file.
pub(crate) struct Writer {
    options: WriteOptions,
    header: Header,
    /// Whether the header was put out already.
    started: bool,
    /// Objects that are in no container yet.
    pending: Vec<u8>,
}

impl Writer {
    pub(crate) fn new(options: WriteOptions) -> Self {
        Self {
            options,
            header: Header {
                file_size: FILE_HEADER_SIZE.into(),
                uncompressed_size: FILE_HEADER_SIZE.into(),
                ..Header::default()
            },
            started: false,
            pending: Vec::new(),
        }
    }

    /// Goes on with a file that has this header and is `size` bytes long. `None` if it is
    /// no header that can be updated later.
    pub(crate) fn append(
        options: WriteOptions,
        header: &[u8; FILE_HEADER_SIZE as usize],
        size: u64,
    ) -> Option<Self> {
        let (mut header, header_size) = Header::decode(header.first_chunk::<FILE_HEADER_USED>()?)?;
        if header_size != usize::from(FILE_HEADER_SIZE) {
            return None;
        }
        // If it has no start time, the times in it are since the epoch.
        header
            .start
            .get_or_insert(Timestamp::from_nanos(0, TimestampSource::Unknown));
        header.file_size = size;
        Some(Self {
            header,
            started: true,
            ..Self::new(options)
        })
    }

    /// Adds text as a marker, in the place where python-can puts it.
    pub(crate) fn event(&mut self, out: &mut Vec<u8>, time: Timestamp, text: &str) {
        const MARKER: &[u8] = b"rust-can";
        let small = |n: usize| u32::try_from(n).unwrap_or(u32::MAX).to_le_bytes();
        let mut body = Vec::with_capacity(48 + text.len() + MARKER.len());
        // The type of the event that it belongs to, then the colours of text and background.
        body.extend(0u32.to_le_bytes());
        body.extend(0x00FF_FFFFu32.to_le_bytes());
        body.extend(0x00FF_3300u32.to_le_bytes());
        // Whether it can be moved.
        body.extend([0; 4]);
        // The group's name, the marker's name, and a description.
        body.extend(small(text.len()));
        body.extend(small(MARKER.len()));
        body.extend(small(0));
        body.extend([0; 12]);
        body.extend(text.as_bytes());
        body.extend(MARKER);
        self.object(out, GLOBAL_MARKER, time, &body);
    }

    /// Adds a message, and to `out` what is ready to be written.
    pub(crate) fn message(&mut self, out: &mut Vec<u8>, msg: &Message) -> Result<(), &'static str> {
        let channel = self.options.number(msg.channel.as_ref());
        let channel = u16::try_from(channel).unwrap_or(u16::MAX).to_le_bytes();
        let (id, extended) = raw_id(&msg.frame);
        let id = (id | if extended { ID_EXTENDED } else { 0 }).to_le_bytes();
        let mut flags = match msg.direction {
            Direction::Rx => 0,
            Direction::Tx => FLAG_TX,
        };
        // Large enough for each of them.
        let mut body = [0; 84];
        body[..2].copy_from_slice(&channel);
        let (kind, size) = match &msg.frame {
            Frame::Data(_) | Frame::Remote(_) => {
                if matches!(msg.frame, Frame::Remote(_)) {
                    flags |= FLAG_REMOTE;
                }
                body[2] = flags;
                body[3] = msg.frame.dlc().unwrap_or_default();
                body[4..8].copy_from_slice(&id);
                let data = msg.frame.data();
                body[8..8 + data.len()].copy_from_slice(data);
                (CAN_MESSAGE, 16)
            }
            Frame::Fd(f) => {
                body[2] = flags;
                body[3] = f.dlc();
                body[4..8].copy_from_slice(&id);
                body[13] =
                    FD_EDL | if f.brs() { FD_BRS } else { 0 } | if f.esi() { FD_ESI } else { 0 };
                body[14] = u8::try_from(f.len()).unwrap_or(64);
                body[20..20 + f.len()].copy_from_slice(f.data());
                (CAN_FD_MESSAGE, 84)
            }
            Frame::Xl(f) => {
                let number = u8::try_from(u16::from_le_bytes(channel)).unwrap_or(u8::MAX);
                let body = encode_xl(f, number, msg.direction);
                self.object(out, CAN_XL, msg.timestamp, &body);
                return Ok(());
            }
            Frame::Error(_) => (CAN_ERROR_EXT, 32),
            _ => return Err("BLF files here can't hold this kind of frame"),
        };
        self.object(out, kind, msg.timestamp, &body[..size]);
        Ok(())
    }

    /// The same for a LIN message.
    pub(crate) fn lin_message(
        &mut self,
        out: &mut Vec<u8>,
        msg: &LinMessage,
    ) -> Result<(), &'static str> {
        let channel = self.options.number(msg.channel.as_ref());
        let channel = u16::try_from(channel).unwrap_or(u16::MAX);
        let (kind, body) = super::lin::encode(msg, channel)?;
        self.object(out, kind, msg.timestamp, &body);
        Ok(())
    }

    fn object(&mut self, out: &mut Vec<u8>, kind: u32, time: Timestamp, body: &[u8]) {
        let time = self.relative_time(time);
        self.pending.extend(OBJECT_SIGNATURE);
        self.put_u16(OBJECT_HEADER_SIZE);
        self.put_u16(1); // the header's version
        self.put_u32(OBJECT_HEADER_SIZE + body.len());
        self.pending.extend(kind.to_le_bytes());
        self.pending.extend(TIME_NANOS.to_le_bytes());
        self.pending.extend([0; 4]);
        self.pending.extend(time.to_le_bytes());
        self.pending.extend(body);
        // As in `container`.
        let padding = body.len() % 4;
        self.pending.resize(self.pending.len() + padding, 0);
        self.header.objects = self.header.objects.saturating_add(1);
        while self.pending.len() >= CONTAINER {
            self.container(out);
        }
    }

    /// Nanoseconds since the start, which the first message sets.
    fn relative_time(&mut self, time: Timestamp) -> u64 {
        let nanos = time.as_nanos();
        let start = *self.header.start.get_or_insert_with(|| {
            // The header has whole milliseconds, and no early dates.
            let start = nanos - nanos % 1_000_000;
            let start = if start < EARLIEST { 0 } else { start };
            Timestamp::from_nanos(start, TimestampSource::Unknown)
        });
        if self.header.end.is_none_or(|end| end.as_nanos() < nanos) {
            self.header.end = Some(time);
        }
        nanos.saturating_sub(start.as_nanos())
    }

    fn put_u16(&mut self, n: usize) {
        let n = u16::try_from(n).unwrap_or(u16::MAX);
        self.pending.extend(n.to_le_bytes());
    }

    fn put_u32(&mut self, n: usize) {
        let n = u32::try_from(n).unwrap_or(u32::MAX);
        self.pending.extend(n.to_le_bytes());
    }

    /// Puts out a container with the first of the pending bytes.
    fn container(&mut self, out: &mut Vec<u8>) {
        self.start(out);
        let level = self.options.level();
        let contents = &self.pending[..self.pending.len().min(CONTAINER)];
        let size = contents.len();
        let at = out.len();
        out.extend([0; BASE_HEADER_SIZE + 16]);
        let method = if level == Compression::none() {
            out.extend(contents);
            NOT_COMPRESSED
        } else {
            let mut encoder = ZlibEncoder::new(&mut *out, level);
            // Writing to memory doesn't fail.
            let _ = encoder.write_all(contents);
            let _ = encoder.finish();
            ZLIB
        };
        let total = out.len() - at;
        let small = |n: usize| u32::try_from(n).unwrap_or(u32::MAX).to_le_bytes();
        let header = &mut out[at..];
        header[..4].copy_from_slice(OBJECT_SIGNATURE);
        header[4] = 16; // the header's size
        header[6] = 1; // and version
        header[8..12].copy_from_slice(&small(total));
        header[12..16].copy_from_slice(&LOG_CONTAINER.to_le_bytes());
        header[16..18].copy_from_slice(&method.to_le_bytes());
        header[24..28].copy_from_slice(&small(size));
        // Not up to a multiple of 4, but this is what readers expect.
        out.resize(out.len() + total % 4, 0);
        self.pending.drain(..size);
        self.header.uncompressed_size += (BASE_HEADER_SIZE + 16 + size) as u64;
        self.header.file_size += (out.len() - at) as u64;
    }

    /// Puts out the header, if that was not done. It has the start time already, so that a
    /// file whose writer crashes can be read.
    fn start(&mut self, out: &mut Vec<u8>) {
        if !std::mem::replace(&mut self.started, true) {
            out.extend(self.header.encode());
        }
    }

    /// Adds the end of the file to `out`, and returns what to replace its header with.
    pub(crate) fn finish(&mut self, out: &mut Vec<u8>) -> [u8; FILE_HEADER_SIZE as usize] {
        if self.pending.is_empty() {
            self.start(out);
        } else {
            self.container(out);
        }
        self.header.encode()
    }

    /// How many bytes wait to be put out.
    pub(crate) fn pending(&self) -> usize {
        self.pending.len()
    }
}

/// The object for a CAN XL frame, without its header. What only the bus knows, such as
/// checksums and durations, is 0.
fn encode_xl(frame: &XlFrame, channel: u8, direction: Direction) -> Vec<u8> {
    let len = u16::try_from(frame.data().len()).unwrap_or(0);
    let flags =
        XL_XLF | if frame.sec() { XL_SEC } else { 0 } | if frame.rrs() { XL_RRS } else { 0 };
    let mut body = vec![0; XL_SIZE];
    body[0] = channel;
    body[2] = u8::from(direction == Direction::Tx);
    body[12..16].copy_from_slice(&u32::from(frame.priority()).to_le_bytes());
    body[16] = frame.sdt();
    // The DLC of CAN XL is one less than the length.
    body[18..20].copy_from_slice(&len.saturating_sub(1).to_le_bytes());
    body[20..22].copy_from_slice(&len.to_le_bytes());
    body[26] = frame.vcid();
    body[28..32].copy_from_slice(&frame.af().to_le_bytes());
    body[48..52].copy_from_slice(&flags.to_le_bytes());
    body.extend(frame.data());
    body
}
