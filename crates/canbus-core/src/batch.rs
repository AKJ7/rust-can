//! [`FrameBatch`]: many messages as columns.

use alloc::vec::Vec;
use core::ops::Range;

use crate::error_frame::ErrorFrame;
use crate::frame::{CLASSIC_MAX_LEN, DataFrame, FD_MAX_LEN, FdFrame, Frame, RemoteFrame, XlFrame};
use crate::id::{self, IdExt as _};
use crate::message::{Channel, Direction, Message, Timestamp, TimestampSource};

/// The bits of [`FrameBatch::flags`].
pub mod flags {
    /// The identifier is an extended one.
    pub const EXTENDED: u8 = 1 << 0;
    /// Received from another node, not sent by this bus.
    pub const RX: u8 = 1 << 1;
    /// A CAN FD frame.
    pub const FD: u8 = 1 << 2;
    /// A CAN FD frame with a faster data phase.
    pub const BRS: u8 = 1 << 3;
    /// A CAN FD frame whose sender was error passive.
    pub const ESI: u8 = 1 << 4;
    /// A remote frame.
    pub const REMOTE: u8 = 1 << 5;
    /// An error frame.
    pub const ERROR: u8 = 1 << 6;
    /// A CAN XL frame.
    pub const XL: u8 = 1 << 7;
}

/// Set in the identifier of every CAN XL frame.
const XL_ID: u32 = 1 << 31;
const XL_VCID_SHIFT: u32 = 11;
/// The bits of [`XlFields::flags`], as Linux has them.
const XL_SEC: u8 = 0x01;
const XL_RRS: u8 = 0x02;
const XL_XLF: u8 = 0x80;

/// What a CAN XL frame has besides an identifier and data.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct XlFields {
    /// The SDU type.
    pub sdt: u8,
    /// `0x80`, with `0x01` for SEC and `0x02` for RRS.
    pub flags: u8,
    /// The acceptance field.
    pub af: u32,
}

/// Messages as columns: a row for each, and a slice for each field.
///
/// A program that counts, plots or stores hundreds of thousands of frames per second can work
/// on whole columns, and hand them to others without a copy. The layout is that of
/// `CANExplorer`'s `FrameBatch`:
///
/// | Column | |
/// | --- | --- |
/// | [`timestamps`](Self::timestamps) | seconds since 1970 |
/// | [`ids`](Self::ids) | the identifier; for CAN XL bit 31, the VCID from bit 11 on, and the priority; for an error frame its Linux class (`CAN_ERR_*`) |
/// | [`flags`](Self::flags) | the bits in [`flags`] |
/// | [`dlcs`](Self::dlcs) | the DLC as a length: what a remote frame asks for, and 0 for CAN XL |
/// | [`lengths`](Self::lengths) | how many bytes of data there are |
/// | [`data`](Self::data) | [`width`](Self::width) bytes for each row, followed by zeros |
///
/// All rows are as wide as the longest frame needs: 8 bytes, 64, or for CAN XL its length.
///
/// ```
/// use canbus_core::{DataFrame, FrameBatch, Message, Timestamp, batch::flags, id};
///
/// let frame = DataFrame::new(id::standard(0x123)?, &[1, 2])?;
/// let mut batch = FrameBatch::new();
/// batch.push(&Message::new(frame.into(), Timestamp::ZERO));
/// assert_eq!(batch.ids(), [0x123]);
/// assert_eq!(batch.flags(), [flags::RX]);
/// assert_eq!(batch.row(0), [1, 2]);
/// # Ok::<(), canbus_core::FrameError>(())
/// ```
#[derive(Debug, Clone, PartialEq, Default)]
pub struct FrameBatch {
    timestamps: Vec<f64>,
    ids: Vec<u32>,
    flags: Vec<u8>,
    dlcs: Vec<u8>,
    lengths: Vec<u16>,
    /// 0 as long as there is no row.
    width: usize,
    data: Vec<u8>,
    /// Empty unless there is a CAN XL frame.
    xl: Vec<XlFields>,
    /// That of every row, unless `channels` has one for each.
    channel: Option<Channel>,
    channels: Vec<Option<Channel>>,
}

/// The columns of a [`FrameBatch`] on their own, from [`FrameBatch::into_columns`].
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct Columns {
    /// [`FrameBatch::timestamps`].
    pub timestamps: Vec<f64>,
    /// [`FrameBatch::ids`].
    pub ids: Vec<u32>,
    /// [`FrameBatch::flags`].
    pub flags: Vec<u8>,
    /// [`FrameBatch::dlcs`].
    pub dlcs: Vec<u8>,
    /// [`FrameBatch::lengths`].
    pub lengths: Vec<u16>,
    /// [`FrameBatch::width`].
    pub width: usize,
    /// [`FrameBatch::data`].
    pub data: Vec<u8>,
    /// [`FrameBatch::xl`].
    pub xl: Option<Vec<XlFields>>,
    /// The channel that all rows share, if `channels` is `None`.
    pub channel: Option<Channel>,
    /// The channel of each row, if they differ.
    pub channels: Option<Vec<Option<Channel>>>,
}

/// How wide the rows are if the longest frame has this many bytes.
fn width_for(longest: usize) -> usize {
    match longest {
        0..=CLASSIC_MAX_LEN => CLASSIC_MAX_LEN,
        9..=FD_MAX_LEN => FD_MAX_LEN,
        _ => longest,
    }
}

impl FrameBatch {
    /// A batch without rows.
    pub fn new() -> Self {
        Self::default()
    }

    /// A batch without rows, but with room for some of classic CAN.
    pub fn with_capacity(rows: usize) -> Self {
        Self {
            timestamps: Vec::with_capacity(rows),
            ids: Vec::with_capacity(rows),
            flags: Vec::with_capacity(rows),
            dlcs: Vec::with_capacity(rows),
            lengths: Vec::with_capacity(rows),
            data: Vec::with_capacity(rows * CLASSIC_MAX_LEN),
            ..Self::default()
        }
    }

    /// How many rows there are.
    pub fn len(&self) -> usize {
        self.ids.len()
    }

    /// Whether there are none.
    pub fn is_empty(&self) -> bool {
        self.ids.is_empty()
    }

    /// Removes all rows, but keeps the memory for new ones.
    pub fn clear(&mut self) {
        self.timestamps.clear();
        self.ids.clear();
        self.flags.clear();
        self.dlcs.clear();
        self.lengths.clear();
        self.width = 0;
        self.data.clear();
        self.xl.clear();
        self.channel = None;
        self.channels.clear();
    }

    /// Adds a message as the last row.
    #[allow(clippy::cast_possible_truncation)] // lengths are at most 2048, DLCs at most 64
    pub fn push(&mut self, msg: &Message) {
        let mut flags = match msg.direction {
            Direction::Rx => flags::RX,
            Direction::Tx => 0,
        };
        let mut xl = None;
        let error;
        let mut data = msg.frame.data();
        let mut dlc = data.len() as u8;
        let mut id = msg.frame.id().map_or(0, |id| {
            if id.is_extended() {
                flags |= flags::EXTENDED;
            }
            id.as_raw()
        });
        match &msg.frame {
            Frame::Data(_) => {}
            Frame::Remote(f) => {
                flags |= flags::REMOTE;
                dlc = f.dlc();
            }
            Frame::Fd(f) => {
                flags |= flags::FD;
                flags |= if f.brs() { flags::BRS } else { 0 };
                flags |= if f.esi() { flags::ESI } else { 0 };
            }
            Frame::Xl(f) => {
                flags |= flags::XL;
                dlc = 0;
                id = XL_ID | u32::from(f.vcid()) << XL_VCID_SHIFT | u32::from(f.priority());
                let sec = if f.sec() { XL_SEC } else { 0 };
                let rrs = if f.rrs() { XL_RRS } else { 0 };
                xl = Some(XlFields {
                    sdt: f.sdt(),
                    flags: XL_XLF | sec | rrs,
                    af: f.af(),
                });
            }
            Frame::Error(f) => {
                flags |= flags::ERROR;
                (id, error) = f.to_linux();
                data = &error;
                dlc = data.len() as u8;
            }
        }
        self.push_channel(msg.channel.as_ref());
        if xl.is_some() && self.xl.is_empty() {
            self.xl.resize(self.len(), XlFields::default());
        }
        if xl.is_some() || !self.xl.is_empty() {
            self.xl.push(xl.unwrap_or_default());
        }
        self.widen(width_for(data.len()));
        self.data.extend_from_slice(data);
        self.data.resize((self.len() + 1) * self.width, 0);
        self.timestamps.push(msg.timestamp.as_secs_f64());
        self.ids.push(id);
        self.flags.push(flags);
        self.dlcs.push(dlc);
        self.lengths.push(data.len() as u16);
    }

    fn push_channel(&mut self, channel: Option<&Channel>) {
        if self.is_empty() {
            self.channel = channel.cloned();
        } else if self.channels.is_empty() && self.channel.as_ref() != channel {
            self.channels.resize(self.len(), self.channel.take());
        }
        if !self.channels.is_empty() {
            self.channels.push(channel.cloned());
        }
    }

    /// Makes every row at least this wide.
    fn widen(&mut self, width: usize) {
        if width <= self.width {
            return;
        }
        let old = core::mem::replace(&mut self.width, width);
        if self.is_empty() {
            return;
        }
        let mut data = Vec::with_capacity((self.len() + 1) * width);
        for row in self.data.chunks_exact(old) {
            data.extend_from_slice(row);
            data.resize(data.len() + width - old, 0);
        }
        self.data = data;
    }

    /// When each frame was seen, in seconds since 1970. An `f64` resolves about 0.24 µs.
    pub fn timestamps(&self) -> &[f64] {
        &self.timestamps
    }

    /// The identifiers. See [`FrameBatch`] for those of CAN XL and error frames.
    pub fn ids(&self) -> &[u32] {
        &self.ids
    }

    /// What kind of frame each is: the bits in [`flags`].
    pub fn flags(&self) -> &[u8] {
        &self.flags
    }

    /// The DLCs, as lengths in bytes. 0 for CAN XL frames.
    pub fn dlcs(&self) -> &[u8] {
        &self.dlcs
    }

    /// How many bytes of data each has.
    pub fn lengths(&self) -> &[u16] {
        &self.lengths
    }

    /// How many bytes each row of [`FrameBatch::data`] has: 8 if there is none.
    pub fn width(&self) -> usize {
        self.width.max(CLASSIC_MAX_LEN)
    }

    /// The data of all rows, one after another.
    pub fn data(&self) -> &[u8] {
        &self.data
    }

    /// The other fields of CAN XL frames, with zeros in the rows of others. `None` if there
    /// is no CAN XL frame.
    pub fn xl(&self) -> Option<&[XlFields]> {
        (!self.xl.is_empty()).then_some(self.xl.as_slice())
    }

    /// The data of one row, without the zeros after it.
    ///
    /// # Panics
    ///
    /// If there is no such row.
    pub fn row(&self, row: usize) -> &[u8] {
        let start = row * self.width;
        &self.data[start..start + usize::from(self.lengths[row])]
    }

    /// The channel of one row.
    ///
    /// # Panics
    ///
    /// If there is no such row.
    pub fn channel(&self, row: usize) -> Option<&Channel> {
        assert!(row < self.len(), "there is no row {row}");
        match self.channels.get(row) {
            Some(channel) => channel.as_ref(),
            None => self.channel.as_ref(),
        }
    }

    /// One row as a message again. Its timestamp has the precision of an `f64`, and no source.
    ///
    /// `None` if there is no such row.
    pub fn message(&self, row: usize) -> Option<Message> {
        let flags = *self.flags.get(row)?;
        let has = |bit| flags & bit != 0;
        let data = self.row(row);
        let raw = self.ids[row];
        let id = || {
            if has(flags::EXTENDED) {
                id::extended(raw).ok()
            } else {
                id::standard(u16::try_from(raw).ok()?).ok()
            }
        };
        let frame: Frame = if has(flags::XL) {
            let xl = self.xl[row];
            let vcid = (raw >> XL_VCID_SHIFT & 0xFF) as u8;
            let priority = (raw & 0x7FF) as u16;
            let frame = XlFrame::new(priority, data).ok()?;
            frame
                .with_vcid(vcid)
                .with_sdt(xl.sdt)
                .with_af(xl.af)
                .with_sec(xl.flags & XL_SEC != 0)
                .with_rrs(xl.flags & XL_RRS != 0)
                .into()
        } else if has(flags::ERROR) {
            ErrorFrame::from_linux(raw, data.try_into().ok()?).into()
        } else if has(flags::REMOTE) {
            RemoteFrame::new(id()?, self.dlcs[row]).ok()?.into()
        } else if has(flags::FD) {
            let frame = FdFrame::new(id()?, data).ok()?;
            let frame = frame.with_brs(has(flags::BRS));
            frame.with_esi(has(flags::ESI)).into()
        } else {
            DataFrame::new(id()?, data).ok()?.into()
        };
        let time = Timestamp::from_secs_f64(self.timestamps[row], TimestampSource::Unknown);
        let direction = if has(flags::RX) {
            Direction::Rx
        } else {
            Direction::Tx
        };
        let mut msg = Message::new(frame, time).with_direction(direction);
        msg.channel = self.channel(row).cloned();
        Some(msg)
    }

    /// All rows as messages. See [`FrameBatch::message`].
    pub fn messages(&self) -> impl Iterator<Item = Message> + '_ {
        let rows: Range<usize> = 0..self.len();
        rows.filter_map(|row| self.message(row))
    }

    /// The columns on their own, without a copy.
    pub fn into_columns(self) -> Columns {
        Columns {
            width: self.width(),
            timestamps: self.timestamps,
            ids: self.ids,
            flags: self.flags,
            dlcs: self.dlcs,
            lengths: self.lengths,
            data: self.data,
            xl: (!self.xl.is_empty()).then_some(self.xl),
            channel: self.channel,
            channels: (!self.channels.is_empty()).then_some(self.channels),
        }
    }
}

impl<'a> Extend<&'a Message> for FrameBatch {
    fn extend<I: IntoIterator<Item = &'a Message>>(&mut self, messages: I) {
        for msg in messages {
            self.push(msg);
        }
    }
}

impl Extend<Message> for FrameBatch {
    fn extend<I: IntoIterator<Item = Message>>(&mut self, messages: I) {
        for msg in messages {
            self.push(&msg);
        }
    }
}

impl<'a> FromIterator<&'a Message> for FrameBatch {
    fn from_iter<I: IntoIterator<Item = &'a Message>>(messages: I) -> Self {
        let messages = messages.into_iter();
        let mut batch = Self::with_capacity(messages.size_hint().0);
        batch.extend(messages);
        batch
    }
}

impl From<&[Message]> for FrameBatch {
    fn from(messages: &[Message]) -> Self {
        messages.iter().collect()
    }
}

#[cfg(test)]
mod tests {
    use alloc::vec;

    use super::*;
    use crate::error_frame::{ControllerState, ErrorClass};

    fn message(frame: impl Into<Frame>, millis: u64) -> Message {
        let nanos = 1_700_000_000_000_000_000 + millis * 1_000_000;
        Message::new(
            frame.into(),
            Timestamp::from_nanos(nanos, TimestampSource::Unknown),
        )
    }

    fn everything() -> Vec<Message> {
        let (std, ext) = (id::standard(0x7FF).unwrap(), id::extended(0x7FF).unwrap());
        let state = ErrorFrame::new(ErrorClass::CONTROLLER)
            .with_controller_state(ControllerState::Passive)
            .with_error_counts(1, 2);
        vec![
            message(DataFrame::new(std, &[1, 2, 3]).unwrap(), 0),
            message(RemoteFrame::new(ext, 5).unwrap(), 250).with_channel("can0"),
            message(state, 500).with_channel(3),
            message(FdFrame::new(ext, &[7; 12]).unwrap().with_brs(true), 750),
            message(FdFrame::new(std, &[8; 64]).unwrap().with_esi(true), 1000)
                .with_direction(Direction::Tx),
            message(
                XlFrame::new(0x123, &[9; 100])
                    .unwrap()
                    .with_vcid(0xFE)
                    .with_sdt(3)
                    .with_af(0xDEAD_BEEF)
                    .with_sec(true)
                    .with_rrs(true),
                1250,
            ),
            message(DataFrame::new(ext, &[]).unwrap(), 1500),
        ]
    }

    #[test]
    fn messages_round_trip() {
        let messages = everything();
        // Also when the wide ones come first, and in a batch that was used before.
        let mut batch = FrameBatch::new();
        for order in [messages.clone(), messages.into_iter().rev().collect()] {
            batch.clear();
            batch.extend(&order);
            assert_eq!(batch.messages().collect::<Vec<_>>(), order);
        }
        assert_eq!(batch.message(7), None);
    }

    #[test]
    fn rows_are_as_wide_as_needed() {
        let messages = everything();
        for (count, width) in [(0, 8), (3, 8), (4, 64), (5, 64), (6, 100), (7, 100)] {
            let batch = FrameBatch::from(&messages[..count]);
            assert_eq!(batch.width(), width);
            assert_eq!(batch.data().len(), count * width);
            assert_eq!(batch.xl().is_some(), count > 5);
        }
    }

    #[test]
    fn columns() {
        let columns = FrameBatch::from(&everything()[..]).into_columns();
        assert_eq!(columns.ids[..2], [0x7FF, 0x7FF]);
        assert_eq!(columns.ids[5], 0x8007_F123);
        assert_eq!(columns.flags[..2], [0b10, 0b10_0011]);
        assert_eq!(columns.flags[3..5], [0b1111, 0b1_0100]);
        assert_eq!(columns.dlcs, [3, 5, 8, 12, 64, 0, 0]);
        assert_eq!(columns.lengths, [3, 0, 8, 12, 64, 100, 0]);
        let xl = columns.xl.unwrap();
        assert_eq!((xl[5].flags, xl[0]), (0x83, XlFields::default()));
        assert_eq!(columns.channel, None);
        assert_eq!(columns.channels.unwrap()[1], Some("can0".into()));

        let same = everything().into_iter().map(|m| m.with_channel(1));
        let same = same.collect::<Vec<_>>();
        let columns = FrameBatch::from(&same[..]).into_columns();
        assert_eq!((columns.channel, columns.channels), (Some(1.into()), None));
    }
}
