//! What frames on a channel say, for those who take part and those who listen.

use alloc::vec::Vec;

const PARAMETERS: u8 = 0xA0;
const PARAMETERS_ANSWER: u8 = 0xA1;
const TEST: u8 = 0xA3;
const BREAK: u8 = 0xA4;
const DISCONNECT: u8 = 0xA8;
/// The upper half of the first byte of data, unless it is to be confirmed.
pub(super) const MORE: u8 = 2;
/// The bit for the last packet of a message.
pub(super) const LAST: u8 = 1;
const NOT_READY: u8 = 9;
pub(super) const READY: u8 = 0xB;

/// A frame on an open channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Packet<'a> {
    Parameters {
        is_answer: bool,
        /// The block size and T3, unless they are missing.
        values: Option<(u8, u8)>,
    },
    Test,
    Break,
    Disconnect,
    Confirmation {
        ready: bool,
        /// Of the next packet.
        number: u8,
    },
    Data {
        number: u8,
        last: bool,
        confirm: bool,
        data: &'a [u8],
    },
}

impl<'a> Packet<'a> {
    /// `None` for what is unknown.
    pub(super) fn parse(data: &'a [u8]) -> Option<Self> {
        let (&first, rest) = data.split_first()?;
        let number = first & 0x0F;
        Some(match (first, first >> 4) {
            (PARAMETERS | PARAMETERS_ANSWER, _) => Self::Parameters {
                is_answer: first == PARAMETERS_ANSWER,
                values: match *data {
                    [_, block_size, _, _, t3, ..] => Some((block_size, t3)),
                    _ => None,
                },
            },
            (TEST, _) => Self::Test,
            (BREAK, _) => Self::Break,
            (DISCONNECT, _) => Self::Disconnect,
            (_, kind @ (READY | NOT_READY)) => Self::Confirmation {
                ready: kind == READY,
                number,
            },
            (_, kind @ 0..=3) => Self::Data {
                number,
                last: kind & LAST != 0,
                confirm: kind & MORE == 0,
                data: rest,
            },
            _ => return None,
        })
    }
}

/// Asks for the parameters, or answers with them.
pub(super) const fn parameters(is_answer: bool) -> u8 {
    if is_answer {
        PARAMETERS_ANSWER
    } else {
        PARAMETERS
    }
}

pub(super) const fn test() -> u8 {
    TEST
}

pub(super) const fn disconnect() -> u8 {
    DISCONNECT
}

#[derive(Debug, Default)]
enum Message {
    #[default]
    Idle,
    Started {
        len: usize,
        data: Vec<u8>,
    },
    /// The rest of a message of which a part was lost.
    Skipping,
}

/// Puts the messages of one direction together.
#[derive(Debug, Default)]
pub(super) struct Assembler {
    message: Message,
    /// The number that the next packet should have.
    next: Option<u8>,
}

/// What came of a packet.
#[derive(Debug, PartialEq, Eq)]
pub(super) enum Outcome {
    Part,
    /// The same as the last one, as its confirmation was lost.
    Repeated,
    /// It has a part of a message that is incomplete.
    Lost,
    Complete(Vec<u8>),
}

impl Assembler {
    /// The number that the next packet should have, once there was one.
    pub(super) const fn next(&self) -> Option<u8> {
        self.next
    }

    /// Forgets the message that was started.
    pub(super) fn interrupt(&mut self) {
        self.message = Message::Idle;
    }

    pub(super) fn packet(&mut self, number: u8, last: bool, data: &[u8]) -> Outcome {
        let after = (number + 1) & 0x0F;
        if self.next == Some(after) {
            return Outcome::Repeated;
        }
        let expected = self.next.is_none_or(|n| n == number);
        self.next = Some(after);
        let mut outcome = Outcome::Part;
        if !expected {
            if !matches!(self.message, Message::Skipping) {
                outcome = Outcome::Lost;
            }
            self.message = Message::Skipping;
        }
        match &mut self.message {
            Message::Idle => {
                if let [high, low, data @ ..] = data {
                    let len = usize::from(u16::from_be_bytes([*high, *low]));
                    let data = data[..data.len().min(len)].to_vec();
                    self.message = Message::Started { len, data };
                }
            }
            Message::Started { len, data: all } => {
                let missing = *len - all.len();
                all.extend_from_slice(&data[..data.len().min(missing)]);
            }
            Message::Skipping => {}
        }
        if last {
            match core::mem::take(&mut self.message) {
                Message::Started { len, data } if data.len() == len && len > 0 => {
                    outcome = Outcome::Complete(data);
                }
                Message::Started { .. } => outcome = Outcome::Lost,
                Message::Idle | Message::Skipping => {}
            }
        }
        outcome
    }
}
