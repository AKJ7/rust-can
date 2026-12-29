//! The client's side of one transfer.

use alloc::collections::VecDeque;
use alloc::vec::Vec;
use core::time::Duration;

use super::block::{self, BlockReceiver, BlockSender};
use super::{
    Bytes, MAX_BLOCK, SdoMode, abort, after, command, expedited_data, length, number, object,
    segment, segment_data,
};
use crate::{AbortCode, CanOpenError};

/// The longest object to receive.
const MAX_LEN: usize = 1 << 28;

#[derive(Debug)]
enum State {
    Upload,
    UploadSegments,
    Download,
    /// And whether the last segment was sent.
    DownloadSegments(bool),
    BlockUpload,
    BlockUploadSegments(BlockReceiver),
    BlockUploadEnd,
    BlockDownload,
    BlockDownloadSegments(BlockSender),
    BlockDownloadEnd,
}

pub(crate) type Outcome = Result<Vec<u8>, CanOpenError>;

/// Reads or writes one object.
#[derive(Debug)]
pub(crate) struct Transfer {
    object: (u16, u8),
    state: State,
    data: Vec<u8>,
    /// How much of the data was sent.
    sent: usize,
    toggle: bool,
    /// The length that the server announced.
    size: Option<usize>,
    /// Whether both sides use checksums.
    checksum: bool,
    out: VecDeque<Bytes>,
    timeout: Duration,
    /// From the last frame sent or received.
    deadline: Option<Duration>,
    pub(crate) outcome: Option<Outcome>,
}

impl Transfer {
    pub(crate) fn read(object: (u16, u8), mode: SdoMode, timeout: Duration) -> Self {
        let (state, request) = match mode {
            SdoMode::Normal => (State::Upload, command(0x40, object, [0; 4])),
            SdoMode::Block => {
                let request = command(0xA4, object, [MAX_BLOCK, 0, 0, 0]);
                (State::BlockUpload, request)
            }
        };
        Self::new(object, state, Vec::new(), request, timeout)
    }

    #[allow(clippy::cast_possible_truncation)] // at most 4
    pub(crate) fn write(
        object: (u16, u8),
        data: Vec<u8>,
        mode: SdoMode,
        timeout: Duration,
    ) -> Self {
        let (state, request) = match (mode, data.len()) {
            (SdoMode::Block, len) => (State::BlockDownload, command(0xC6, object, length(len))),
            (SdoMode::Normal, len @ 1..=4) => {
                let mut bytes = [0; 4];
                bytes[..len].copy_from_slice(&data);
                let request = command(0x23 | (4 - len as u8) << 2, object, bytes);
                (State::Download, request)
            }
            (SdoMode::Normal, len) => (State::Download, command(0x21, object, length(len))),
        };
        Self::new(object, state, data, request, timeout)
    }

    fn new(
        object: (u16, u8),
        state: State,
        data: Vec<u8>,
        request: Bytes,
        timeout: Duration,
    ) -> Self {
        Self {
            object,
            state,
            data,
            sent: 0,
            toggle: false,
            size: None,
            checksum: false,
            out: [request].into(),
            timeout,
            deadline: None,
            outcome: None,
        }
    }

    pub(crate) fn poll_transmit(&mut self, now: Duration) -> Option<Bytes> {
        let frame = self.out.pop_front().or_else(|| match &mut self.state {
            State::BlockDownloadSegments(sender) if self.outcome.is_none() => {
                sender.next(&self.data)
            }
            _ => None,
        })?;
        self.deadline = Some(after(now, self.timeout));
        Some(frame)
    }

    /// When there is something to do. [`Duration::ZERO`] is at once.
    pub(crate) fn next_wakeup(&self) -> Option<Duration> {
        let sending =
            matches!(&self.state, State::BlockDownloadSegments(sender) if !sender.is_waiting());
        if !self.out.is_empty() || sending {
            return Some(Duration::ZERO);
        }
        self.deadline
    }

    pub(crate) fn on_timeout(&mut self, now: Duration) {
        if self.outcome.is_none() && self.deadline.is_some_and(|d| d <= now) {
            self.out.push_back(abort(self.object, AbortCode::TIMEOUT));
            self.outcome = Some(Err(CanOpenError::Timeout));
        }
    }

    pub(crate) fn on_frame(&mut self, frame: Bytes, now: Duration) {
        if self.outcome.is_some() || self.deadline.is_none() {
            return; // not even asked yet
        }
        if frame[0] == 0x80 {
            let (index, subindex) = self.object;
            self.outcome = Some(Err(CanOpenError::Aborted {
                index,
                subindex,
                code: AbortCode(number(frame)),
            }));
            return;
        }
        self.deadline = Some(after(now, self.timeout));
        if let Err(code) = self.answer(frame) {
            self.out.push_back(abort(self.object, code));
            self.outcome = Some(Err(CanOpenError::InvalidResponse(code)));
        }
    }

    fn done(&mut self) {
        self.outcome = Some(Ok(core::mem::take(&mut self.data)));
    }

    #[allow(clippy::too_many_lines)] // one case for each answer
    fn answer(&mut self, frame: Bytes) -> Result<(), AbortCode> {
        let kind = frame[0] >> 5;
        // A late answer to an earlier request isn't an error.
        let other_object = object(frame) != self.object;
        match &mut self.state {
            State::Upload | State::BlockUpload if kind == 2 => {
                if other_object {
                    return Ok(());
                }
                if frame[0] & 2 != 0 {
                    self.data = expedited_data(&frame).0.to_vec();
                    self.done();
                    return Ok(());
                }
                self.size = (frame[0] & 1 != 0).then_some(number(frame) as usize);
                self.state = State::UploadSegments;
                self.out.push_back(command(0x60, (0, 0), [0; 4]));
            }
            State::UploadSegments if kind == 0 => {
                if (frame[0] & 0x10 != 0) != self.toggle {
                    return Err(AbortCode::TOGGLE_BIT);
                }
                self.data.extend(segment_data(&frame));
                let len = self.data.len();
                if self.size.is_some_and(|size| len > size) {
                    return Err(AbortCode::LENGTH);
                }
                if len > MAX_LEN {
                    return Err(AbortCode::OUT_OF_MEMORY);
                }
                if frame[0] & 1 != 0 {
                    if self.size.is_some_and(|size| len != size) {
                        return Err(AbortCode::LENGTH);
                    }
                    self.done();
                    return Ok(());
                }
                self.toggle = !self.toggle;
                let request = 0x60 | u8::from(self.toggle) << 4;
                self.out.push_back(command(request, (0, 0), [0; 4]));
            }
            State::Download if kind == 3 => {
                if other_object {
                    return Ok(());
                }
                if (1..=4).contains(&self.data.len()) {
                    self.done();
                } else {
                    self.send_segment();
                }
            }
            State::DownloadSegments(last) if kind == 1 => {
                if (frame[0] & 0x10 != 0) != self.toggle {
                    return Err(AbortCode::TOGGLE_BIT);
                }
                if *last {
                    self.done();
                } else {
                    self.toggle = !self.toggle;
                    self.send_segment();
                }
            }
            State::BlockUpload if kind == 6 && frame[0] & 1 == 0 => {
                if other_object {
                    return Ok(());
                }
                self.checksum = frame[0] & 4 != 0;
                self.size = (frame[0] & 2 != 0).then_some(number(frame) as usize);
                self.state = State::BlockUploadSegments(BlockReceiver::default());
                self.out.push_back(command(0xA3, (0, 0), [0; 4]));
            }
            State::BlockUploadSegments(receiver) => {
                let confirm = receiver.segment(frame, &mut self.data);
                let complete = receiver.complete;
                if self.data.len() > MAX_LEN {
                    return Err(AbortCode::OUT_OF_MEMORY);
                }
                if let Some(segments) = confirm {
                    self.out
                        .push_back([0xA2, segments, MAX_BLOCK, 0, 0, 0, 0, 0]);
                    if complete {
                        self.state = State::BlockUploadEnd;
                    }
                }
            }
            State::BlockUploadEnd if kind == 6 && frame[0] & 3 == 1 => {
                let checksum = u16::from_le_bytes([frame[1], frame[2]]);
                let checksum = self.checksum.then_some(checksum);
                block::finish(&mut self.data, frame[0] >> 2 & 7, self.size, checksum)?;
                self.out.push_back(command(0xA1, (0, 0), [0; 4]));
                self.done();
            }
            State::BlockDownload if kind == 5 && matches!(frame[0] & 3, 0) => {
                if other_object {
                    return Ok(());
                }
                self.checksum = frame[0] & 4 != 0;
                self.state = State::BlockDownloadSegments(BlockSender::new(frame[4])?);
            }
            State::BlockDownloadSegments(sender) if kind == 5 && frame[0] & 3 == 2 => {
                let len = self.data.len();
                if sender.confirmed(frame[1], frame[2], len)? {
                    let checksum = if self.checksum {
                        block::crc(&self.data)
                    } else {
                        0
                    };
                    let [low, high] = checksum.to_le_bytes();
                    let end = 0xC1 | block::unused(len) << 2;
                    self.out.push_back([end, low, high, 0, 0, 0, 0, 0]);
                    self.state = State::BlockDownloadEnd;
                }
            }
            State::BlockDownloadEnd if kind == 5 && frame[0] & 3 == 1 => self.done(),
            _ => return Err(AbortCode::UNKNOWN_COMMAND),
        }
        Ok(())
    }

    fn send_segment(&mut self) {
        let (frame, len) = segment(0, self.toggle, &self.data[self.sent..]);
        self.sent += len;
        self.state = State::DownloadSegments(frame[0] & 1 != 0);
        self.out.push_back(frame);
    }
}
