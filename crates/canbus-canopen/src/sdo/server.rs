//! The server's side: answers one client at a time.

use alloc::collections::VecDeque;
use alloc::vec::Vec;
use core::time::Duration;

use super::block::{self, BlockReceiver, BlockSender};
use super::{
    Bytes, MAX_BLOCK, SdoChannel, abort, after, command, expedited_data, length, number, object,
    segment, segment_data,
};
use crate::AbortCode;

/// The objects that a server gives access to.
pub(crate) trait Target {
    fn read(&mut self, index: u16, subindex: u8) -> Result<Vec<u8>, AbortCode>;
    /// Whether an object can be written, before its data is transferred. Returns its
    /// length, unless that varies.
    fn can_write(&mut self, index: u16, subindex: u8) -> Result<Option<usize>, AbortCode>;
    fn write(&mut self, index: u16, subindex: u8, data: &[u8]) -> Result<(), AbortCode>;
}

#[derive(Debug)]
enum State {
    Idle,
    /// How much of the data was sent, and the toggle bit of the next segment.
    Upload(usize, bool),
    /// The toggle bit of the next segment.
    Download(bool),
    /// Waits for the client to say that it is ready.
    BlockUploadStart(BlockSender),
    BlockUpload(BlockSender),
    BlockUploadEnd,
    BlockDownload(BlockReceiver),
    BlockDownloadEnd,
}

#[derive(Debug)]
pub(crate) struct Server {
    pub(crate) channel: SdoChannel,
    timeout: Duration,
    max_len: usize,
    state: State,
    object: (u16, u8),
    data: Vec<u8>,
    /// The most that the client may still send.
    limit: usize,
    /// The length that it announced.
    size: Option<usize>,
    checksum: bool,
    out: VecDeque<Bytes>,
    deadline: Duration,
}

impl Server {
    pub(crate) fn new(channel: SdoChannel, timeout: Duration, max_len: usize) -> Self {
        Self {
            channel,
            timeout,
            max_len,
            state: State::Idle,
            object: (0, 0),
            data: Vec::new(),
            limit: 0,
            size: None,
            checksum: false,
            out: VecDeque::new(),
            deadline: Duration::ZERO,
        }
    }

    pub(crate) fn poll_transmit(&mut self, now: Duration) -> Option<Bytes> {
        let frame = self.out.pop_front().or_else(|| match &mut self.state {
            State::BlockUpload(sender) => sender.next(&self.data),
            _ => None,
        })?;
        self.deadline = after(now, self.timeout);
        Some(frame)
    }

    pub(crate) fn next_wakeup(&self) -> Option<Duration> {
        let sending = matches!(&self.state, State::BlockUpload(sender) if !sender.is_waiting());
        if !self.out.is_empty() || sending {
            return Some(Duration::ZERO);
        }
        (!matches!(self.state, State::Idle)).then_some(self.deadline)
    }

    pub(crate) fn on_timeout(&mut self, now: Duration) {
        if !matches!(self.state, State::Idle) && self.deadline <= now {
            self.give_up(AbortCode::TIMEOUT);
        }
    }

    /// Forgets everything, without telling the client.
    pub(crate) fn reset(&mut self) {
        self.out.clear();
        self.finish();
    }

    fn give_up(&mut self, code: AbortCode) {
        self.out.push_back(abort(self.object, code));
        self.finish();
    }

    fn finish(&mut self) {
        self.state = State::Idle;
        self.data = Vec::new();
    }

    pub(crate) fn on_frame(&mut self, frame: Bytes, target: &mut dyn Target, now: Duration) {
        if frame[0] == 0x80 {
            self.reset();
            return;
        }
        self.deadline = after(now, self.timeout);
        if let Err(code) = self.answer(frame, target) {
            self.give_up(code);
        }
    }

    fn answer(&mut self, frame: Bytes, target: &mut dyn Target) -> Result<(), AbortCode> {
        // The segments of a block have no command.
        if let State::BlockDownload(receiver) = &mut self.state {
            let confirm = receiver.segment(frame, &mut self.data);
            let complete = receiver.complete;
            // The last segment may have unused bytes.
            if self.data.len() > self.limit.saturating_add(6) {
                return Err(self.too_long());
            }
            if let Some(segments) = confirm {
                self.out
                    .push_back([0xA2, segments, MAX_BLOCK, 0, 0, 0, 0, 0]);
                if complete {
                    self.state = State::BlockDownloadEnd;
                }
            }
            return Ok(());
        }
        match (frame[0] >> 5, frame[0] & 3) {
            (0, _) => self.download_segment(frame, target),
            (1, _) => self.download(frame, target),
            (2, _) => {
                self.start(frame);
                self.data = target.read(self.object.0, self.object.1)?;
                self.upload();
                Ok(())
            }
            (3, _) => self.upload_segment(frame),
            (5, 0) => self.block_upload(frame, target),
            (5, 3) => match core::mem::replace(&mut self.state, State::Idle) {
                State::BlockUploadStart(sender) => {
                    self.state = State::BlockUpload(sender);
                    Ok(())
                }
                _ => Err(AbortCode::UNKNOWN_COMMAND),
            },
            (5, 2) => {
                let State::BlockUpload(sender) = &mut self.state else {
                    return Err(AbortCode::UNKNOWN_COMMAND);
                };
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
                    self.state = State::BlockUploadEnd;
                }
                Ok(())
            }
            (5, 1) if matches!(self.state, State::BlockUploadEnd) => {
                self.finish();
                Ok(())
            }
            (6, 0 | 2) => {
                self.start(frame);
                self.checksum = frame[0] & 4 != 0;
                self.start_download(frame[0] & 2 != 0, frame, target)?;
                self.state = State::BlockDownload(BlockReceiver::default());
                let answer = command(0xA4, self.object, [MAX_BLOCK, 0, 0, 0]);
                self.out.push_back(answer);
                Ok(())
            }
            (6, 1) if matches!(self.state, State::BlockDownloadEnd) => {
                let checksum = u16::from_le_bytes([frame[1], frame[2]]);
                let checksum = self.checksum.then_some(checksum);
                block::finish(&mut self.data, frame[0] >> 2 & 7, self.size, checksum)?;
                target.write(self.object.0, self.object.1, &self.data)?;
                self.out.push_back(command(0xA1, (0, 0), [0; 4]));
                self.finish();
                Ok(())
            }
            _ => Err(AbortCode::UNKNOWN_COMMAND),
        }
    }

    /// A new transfer, which ends the one before.
    fn start(&mut self, frame: Bytes) {
        self.reset();
        self.object = object(frame);
        self.size = None;
    }

    /// Checks whether the object can be written with data of the announced length.
    fn start_download(
        &mut self,
        has_size: bool,
        frame: Bytes,
        target: &mut dyn Target,
    ) -> Result<(), AbortCode> {
        let fixed = target.can_write(self.object.0, self.object.1)?;
        self.size = has_size.then_some(number(frame) as usize);
        self.limit = fixed.unwrap_or(self.max_len);
        match (self.size, fixed) {
            (Some(size), Some(fixed)) if size < fixed => Err(AbortCode::TOO_SHORT),
            (Some(size), _) if size > self.limit => Err(self.too_long()),
            _ => Ok(()),
        }
    }

    fn too_long(&self) -> AbortCode {
        if self.limit == self.max_len {
            AbortCode::OUT_OF_MEMORY
        } else {
            AbortCode::TOO_LONG
        }
    }

    fn download(&mut self, frame: Bytes, target: &mut dyn Target) -> Result<(), AbortCode> {
        self.start(frame);
        let (index, subindex) = self.object;
        if frame[0] & 2 != 0 {
            let fixed = target.can_write(index, subindex)?;
            let (mut data, has_size) = expedited_data(&frame);
            if let (false, Some(fixed)) = (has_size, fixed) {
                data = &data[..fixed.min(data.len())];
            }
            target.write(index, subindex, data)?;
        } else {
            self.start_download(frame[0] & 1 != 0, frame, target)?;
            self.state = State::Download(false);
        }
        self.out.push_back(command(0x60, self.object, [0; 4]));
        Ok(())
    }

    fn download_segment(&mut self, frame: Bytes, target: &mut dyn Target) -> Result<(), AbortCode> {
        let State::Download(toggle) = self.state else {
            return Err(AbortCode::UNKNOWN_COMMAND);
        };
        if (frame[0] & 0x10 != 0) != toggle {
            return Err(AbortCode::TOGGLE_BIT);
        }
        self.data.extend(segment_data(&frame));
        if self.data.len() > self.limit {
            return Err(self.too_long());
        }
        if frame[0] & 1 == 0 {
            self.state = State::Download(!toggle);
        } else {
            if self.size.is_some_and(|size| size != self.data.len()) {
                return Err(AbortCode::LENGTH);
            }
            target.write(self.object.0, self.object.1, &self.data)?;
            self.finish();
        }
        let answer = 0x20 | u8::from(toggle) << 4;
        self.out.push_back(command(answer, (0, 0), [0; 4]));
        Ok(())
    }

    /// Answers with the data if it fits, otherwise with its length.
    #[allow(clippy::cast_possible_truncation)] // at most 4
    fn upload(&mut self) {
        let len = self.data.len();
        if (1..=4).contains(&len) {
            let mut bytes = [0; 4];
            bytes[..len].copy_from_slice(&self.data);
            let answer = 0x43 | (4 - len as u8) << 2;
            self.out.push_back(command(answer, self.object, bytes));
            self.finish();
        } else {
            self.out.push_back(command(0x41, self.object, length(len)));
            self.state = State::Upload(0, false);
        }
    }

    fn upload_segment(&mut self, frame: Bytes) -> Result<(), AbortCode> {
        let State::Upload(sent, toggle) = self.state else {
            return Err(AbortCode::UNKNOWN_COMMAND);
        };
        if (frame[0] & 0x10 != 0) != toggle {
            return Err(AbortCode::TOGGLE_BIT);
        }
        let (answer, len) = segment(0, toggle, &self.data[sent..]);
        self.out.push_back(answer);
        if answer[0] & 1 == 0 {
            self.state = State::Upload(sent + len, !toggle);
        } else {
            self.finish();
        }
        Ok(())
    }

    fn block_upload(&mut self, frame: Bytes, target: &mut dyn Target) -> Result<(), AbortCode> {
        self.start(frame);
        self.checksum = frame[0] & 4 != 0;
        let sender = BlockSender::new(frame[4])?;
        self.data = target.read(self.object.0, self.object.1)?;
        // Up to this length, the client would rather have a normal transfer.
        let threshold = usize::from(frame[5]);
        let len = self.data.len();
        if threshold > 0 && len <= threshold {
            self.upload();
            return Ok(());
        }
        self.state = State::BlockUploadStart(sender);
        self.out.push_back(command(0xC6, self.object, length(len)));
        Ok(())
    }
}
