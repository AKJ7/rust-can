//! SDO transfers between others.

use alloc::vec::Vec;

use canbus_core::Channel;
use canbus_core::decoder::{Limits, Preview, Transfers};

use super::{Bytes, SEGMENT_LEN, block, expedited_data, number, object, segment_data};
use crate::{AbortCode, NodeId};

type Key = (Option<Channel>, NodeId);
type Object = (u16, u8);

/// Which way the data goes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Way {
    /// To the device.
    Write,
    /// From the device.
    Read,
}

/// What a frame says.
#[derive(Debug)]
pub(crate) enum SdoFrame {
    /// A transfer starts, or is accepted. With the length of the data, if it is said.
    Start(Way, Object, Option<u32>),
    Accepted(Way, Object),
    /// A part of the data, with how much there was so far.
    Part(Way, Object, usize),
    /// A part of a transfer whose start wasn't seen.
    UnknownPart,
    /// The last part, or all in one frame.
    Data(Way, Object, usize, Preview),
    /// Something is missing in what was heard.
    Incomplete(Object),
    /// Asks for the next part, or says that a part arrived.
    Continue,
    End,
    Abort(Object, AbortCode),
    Unknown(u8),
}

#[derive(Debug)]
struct Unfinished {
    object: Object,
    way: Way,
    /// The bit that the next segment has.
    toggle: bool,
    size: Option<usize>,
    block: Option<Block>,
}

/// Where a transfer in blocks is.
#[derive(Debug, Clone, Copy)]
struct Block {
    /// Whether segments are on their way, which don't start with a command.
    sending: bool,
    size: u8,
    /// How much there was before this block.
    start: usize,
    /// How many segments of it were heard in order.
    received: u8,
    /// Whether the last of all was heard.
    last: bool,
}

#[derive(Debug)]
pub(crate) struct Listener {
    transfers: Transfers<Key, Unfinished>,
}

impl Listener {
    pub(crate) fn new(limits: Limits) -> Self {
        Self {
            transfers: Transfers::new(limits),
        }
    }

    pub(crate) fn clear(&mut self) {
        self.transfers.clear();
    }

    pub(crate) fn len(&self) -> usize {
        self.transfers.len()
    }

    /// Takes a frame to a device or from it. Returns the data of an object if it is complete.
    pub(crate) fn feed(
        &mut self,
        channel: Option<&Channel>,
        node: NodeId,
        is_request: bool,
        frame: Bytes,
    ) -> (SdoFrame, Option<Vec<u8>>) {
        let key = (channel.cloned(), node);
        // The side that has the data
        let way = if is_request { Way::Write } else { Way::Read };
        if frame[0] == 0x80 {
            self.transfers.remove(&key);
            let code = AbortCode(number(frame));
            return (SdoFrame::Abort(object(frame), code), None);
        }
        if let Some((transfer, _)) = self.transfers.get(&key) {
            if transfer.way == way && transfer.block.is_some_and(|b| b.sending) {
                return (self.block_segment(&key, frame), None);
            }
        }
        let said = |flag| (frame[0] & flag != 0).then(|| number(frame));
        let sub = frame[0] & 3;
        match (is_request, frame[0] >> 5) {
            (true, 1) | (false, 2) => self.first(key, way, frame),
            (true | false, 0) => self.segment(&key, way, frame),
            (true, 2) => {
                self.transfers.remove(&key);
                (SdoFrame::Start(Way::Read, object(frame), None), None)
            }
            (false, 3) => (SdoFrame::Accepted(Way::Write, object(frame)), None),
            (true, 3) | (false, 1) => (SdoFrame::Continue, None),
            // Blocks to the device
            (true, 6) if frame[0] & 1 == 0 => {
                let size = said(2);
                self.start_blocks(key, way, frame, size, 0);
                (SdoFrame::Start(way, object(frame), size), None)
            }
            (false, 5) if sub == 0 => {
                self.send_block(&key, Way::Write, Some(frame[4]));
                (SdoFrame::Accepted(Way::Write, object(frame)), None)
            }
            // Blocks from the device
            (true, 5) if sub == 0 => {
                self.start_blocks(key, Way::Read, frame, None, frame[4]);
                (SdoFrame::Start(Way::Read, object(frame), None), None)
            }
            (false, 6) if frame[0] & 1 == 0 => {
                let size = said(2);
                if let Some((transfer, _)) = self.transfers.get(&key) {
                    transfer.size = size.and_then(|s| usize::try_from(s).ok());
                }
                (SdoFrame::Start(way, object(frame), size), None)
            }
            (true, 5) if sub == 3 => {
                self.send_block(&key, Way::Read, None);
                (SdoFrame::Continue, None)
            }
            // Both
            (true | false, 5) if sub == 2 => (self.confirm_block(&key, frame[1], frame[2]), None),
            (true | false, 6) => self.end_blocks(&key, frame),
            (true | false, 5) if sub == 1 => (SdoFrame::End, None),
            _ => (SdoFrame::Unknown(frame[0]), None),
        }
    }

    /// The first frame of data that isn't in blocks.
    fn first(&mut self, key: Key, way: Way, frame: Bytes) -> (SdoFrame, Option<Vec<u8>>) {
        let object = object(frame);
        if frame[0] & 2 != 0 {
            self.transfers.remove(&key);
            let (data, _) = expedited_data(&frame);
            let text = SdoFrame::Data(way, object, data.len(), Preview::new(data));
            return (text, Some(data.to_vec()));
        }
        let size = (frame[0] & 1 != 0).then(|| number(frame));
        let transfer = Unfinished {
            object,
            way,
            toggle: false,
            size: size.and_then(|s| usize::try_from(s).ok()),
            block: None,
        };
        self.transfers.start(key, transfer);
        (SdoFrame::Start(way, object, size), None)
    }

    fn segment(&mut self, key: &Key, way: Way, frame: Bytes) -> (SdoFrame, Option<Vec<u8>>) {
        let Some((transfer, received)) = self.transfers.get(key) else {
            return (SdoFrame::UnknownPart, None);
        };
        if transfer.way != way || transfer.block.is_some() {
            return (SdoFrame::UnknownPart, None);
        }
        let (object, received) = (transfer.object, received.len());
        let toggle = frame[0] & 0x10 != 0;
        if toggle != transfer.toggle {
            self.transfers.remove(key);
            return (SdoFrame::Incomplete(object), None);
        }
        transfer.toggle = !toggle;
        let data = segment_data(&frame);
        if !self.transfers.append(key, data) {
            return (SdoFrame::Incomplete(object), None);
        }
        if frame[0] & 1 == 0 {
            let part = SdoFrame::Part(way, object, received + data.len());
            return (part, None);
        }
        self.finish(key, 0, None)
    }

    fn finish(
        &mut self,
        key: &Key,
        unused: u8,
        checksum: Option<u16>,
    ) -> (SdoFrame, Option<Vec<u8>>) {
        let Some((transfer, mut data)) = self.transfers.remove(key) else {
            return (SdoFrame::End, None);
        };
        let Unfinished {
            object, way, size, ..
        } = transfer;
        if block::finish(&mut data, unused, size, checksum).is_err() {
            return (SdoFrame::Incomplete(object), None);
        }
        let text = SdoFrame::Data(way, object, data.len(), Preview::new(&data));
        (text, Some(data))
    }

    fn start_blocks(
        &mut self,
        key: Key,
        way: Way,
        frame: Bytes,
        size: Option<u32>,
        block_size: u8,
    ) {
        let transfer = Unfinished {
            object: object(frame),
            way,
            toggle: false,
            size: size.and_then(|s| usize::try_from(s).ok()),
            block: Some(Block {
                sending: false,
                size: block_size,
                start: 0,
                received: 0,
                last: false,
            }),
        };
        self.transfers.start(key, transfer);
    }

    /// The first block may be sent.
    fn send_block(&mut self, key: &Key, way: Way, size: Option<u8>) {
        if let Some((transfer, _)) = self.transfers.get(key) {
            if let Some(block) = transfer.block.as_mut().filter(|_| transfer.way == way) {
                block.size = size.unwrap_or(block.size);
                block.sending = true;
            }
        }
    }

    fn block_segment(&mut self, key: &Key, frame: Bytes) -> SdoFrame {
        let Some((transfer, received)) = self.transfers.get(key) else {
            return SdoFrame::UnknownPart;
        };
        let (object, way) = (transfer.object, transfer.way);
        let mut received = received.len();
        let Some(block) = &mut transfer.block else {
            return SdoFrame::UnknownPart;
        };
        let (number, last) = (frame[0] & 0x7F, frame[0] & 0x80 != 0);
        // After it, the other side has to answer. It may have missed what was heard here.
        if last || number >= block.size {
            block.sending = false;
        }
        if number == block.received + 1 {
            block.received = number;
            block.last = last;
            if !self.transfers.append(key, &frame[1..]) {
                return SdoFrame::Incomplete(object);
            }
            received += SEGMENT_LEN;
        }
        SdoFrame::Part(way, object, received)
    }

    /// The other side says how many segments of the block arrived. The rest is sent again.
    fn confirm_block(&mut self, key: &Key, segments: u8, next_size: u8) -> SdoFrame {
        let Some((transfer, _)) = self.transfers.get(key) else {
            return SdoFrame::Continue;
        };
        let object = transfer.object;
        let Some(block) = &mut transfer.block else {
            return SdoFrame::Continue;
        };
        if segments > block.received {
            // It got what wasn't heard here.
            self.transfers.remove(key);
            return SdoFrame::Incomplete(object);
        }
        let last = block.last && segments == block.received;
        let start = block.start + usize::from(segments) * SEGMENT_LEN;
        *block = Block {
            sending: !last,
            size: next_size,
            start,
            received: 0,
            last,
        };
        self.transfers.truncate(key, start);
        SdoFrame::Continue
    }

    fn end_blocks(&mut self, key: &Key, frame: Bytes) -> (SdoFrame, Option<Vec<u8>>) {
        let Some((transfer, _)) = self.transfers.get(key) else {
            return (SdoFrame::End, None);
        };
        let object = transfer.object;
        if !transfer.block.is_some_and(|b| b.last) {
            self.transfers.remove(key);
            return (SdoFrame::Incomplete(object), None);
        }
        let checksum = u16::from_le_bytes([frame[1], frame[2]]);
        // Devices without checksums send 0.
        let checksum = (checksum != 0).then_some(checksum);
        self.finish(key, frame[0] >> 2 & 7, checksum)
    }
}
