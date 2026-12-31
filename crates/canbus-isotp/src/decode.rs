//! [`IsoTpDecoder`]: ISO-TP between others.

use alloc::vec::Vec;
use core::fmt;

use canbus_core::decoder::{
    Confidence, Decoder, Description, Field, Info, Limits, PayloadDecoder, PayloadDecoders,
    Preview, Transfers,
};
use canbus_core::{Channel, Frame, Id, Message};

use crate::pdu::{FlowStatus, Pdu};

const NAME: &str = "ISO-TP";

type Key = (Option<Channel>, Id, Option<u8>);

/// What is known about a message of which a part is missing.
#[derive(Debug)]
struct Unfinished {
    len: usize,
    /// The number of the next frame.
    next: u8,
}

/// Decodes ISO-TP between others, and puts the messages together.
///
/// Nearly every frame could be ISO-TP, as only its first bytes are special. So the
/// [`Confidence`] is low, except for the parts of a message whose start was seen. Use
/// [`Decoders::with_ids`](canbus_core::Decoders::with_ids) if you know the identifiers.
///
/// Ported from `CANExplorer`, with these differences: frames that the standard says to ignore
/// are not decoded, and memory is limited.
///
/// ```
/// use canbus_core::{DataFrame, Decoder as _, Message, Timestamp, id};
/// use canbus_isotp::IsoTpDecoder;
///
/// let mut decoder = IsoTpDecoder::new();
/// let frame = DataFrame::new(id::standard(0x7E0)?, &[0x03, 0x22, 0xF1, 0x90])?;
/// let info = decoder.feed(&Message::new(frame.into(), Timestamp::ZERO)).unwrap();
/// assert_eq!(info.to_string(), "ISO-TP SF (3 B): 22 F1 90");
/// assert_eq!(info.payload.unwrap(), [0x22, 0xF1, 0x90]);
/// # Ok::<(), canbus_core::FrameError>(())
/// ```
#[derive(Debug)]
pub struct IsoTpDecoder {
    has_address: bool,
    transfers: Transfers<Key, Unfinished>,
    above: PayloadDecoders,
}

impl Default for IsoTpDecoder {
    fn default() -> Self {
        Self::new()
    }
}

impl IsoTpDecoder {
    /// For normal addressing, also with fixed identifiers.
    pub fn new() -> Self {
        Self::with_limits(Limits::default())
    }

    /// The same, but it remembers more or less.
    pub fn with_limits(limits: Limits) -> Self {
        Self {
            has_address: false,
            transfers: Transfers::new(limits),
            above: PayloadDecoders::new(),
        }
    }

    /// For extended and mixed addressing, where the first byte of each frame is an address.
    #[must_use]
    pub fn with_address_byte(mut self) -> Self {
        self.has_address = true;
        self
    }

    /// Adds a protocol that the messages can have, such as UDS.
    #[must_use]
    pub fn carrying(mut self, decoder: impl PayloadDecoder + 'static) -> Self {
        self.above.push(decoder);
        self
    }

    /// How many messages are unfinished.
    pub fn unfinished(&self) -> usize {
        self.transfers.len()
    }

    fn consecutive(&mut self, key: &Key, sequence: u8, data: &[u8]) -> (Part, Option<Vec<u8>>) {
        let part = |state| Part::Consecutive { sequence, state };
        let Some((transfer, received)) = self.transfers.get(key) else {
            return (part(Progress::Unknown), None);
        };
        let (len, expected) = (transfer.len, transfer.next);
        if sequence != expected {
            self.transfers.remove(key);
            return (part(Progress::Lost { expected }), None);
        }
        transfer.next = (sequence + 1) & 0x0F;
        let data = &data[..data.len().min(len - received.len())];
        let received = received.len() + data.len();
        if !self.transfers.append(key, data) {
            return (part(Progress::TooLong), None);
        }
        if received < len {
            return (part(Progress::Going { received, len }), None);
        }
        let message = self.transfers.remove(key).map(|(_, data)| data);
        let preview = Preview::new(message.as_deref().unwrap_or_default());
        (Part::Complete { len, preview }, message)
    }
}

impl Decoder for IsoTpDecoder {
    fn name(&self) -> &'static str {
        NAME
    }

    fn feed(&mut self, msg: &Message) -> Option<Info> {
        let (Frame::Data(_) | Frame::Fd(_)) = &msg.frame else {
            return None;
        };
        let (address, data) = if self.has_address {
            let (address, data) = msg.frame.data().split_first()?;
            (Some(*address), data)
        } else {
            (None, msg.frame.data())
        };
        let key = (msg.channel.clone(), msg.frame.id()?, address);
        let mut message = None;
        let part = match Pdu::parse(data, usize::from(self.has_address))? {
            Pdu::Single(data) => {
                self.transfers.remove(&key);
                message = Some(data.to_vec());
                Part::Single {
                    len: data.len(),
                    preview: Preview::new(data),
                }
            }
            Pdu::First { len, data } => {
                let limits = self.transfers.limits();
                let too_long = len > limits.transfer_bytes.min(limits.total_bytes);
                if too_long {
                    self.transfers.remove(&key);
                } else {
                    self.transfers
                        .start(key.clone(), Unfinished { len, next: 1 });
                    self.transfers.append(&key, data);
                }
                Part::First { len, too_long }
            }
            Pdu::Consecutive { sequence, data } => {
                let part;
                (part, message) = self.consecutive(&key, sequence, data);
                part
            }
            Pdu::FlowControl {
                status: FlowStatus::Unknown(_),
                ..
            } => return None,
            Pdu::FlowControl {
                status, block_size, ..
            } => Part::FlowControl {
                status,
                block_size,
                separation_time: *data.get(2)?,
            },
        };
        let confidence = match part {
            Part::Complete { .. }
            | Part::Consecutive {
                state: Progress::Going { .. },
                ..
            } => Confidence::High,
            _ => Confidence::Low,
        };
        let info = Info::new(NAME, confidence, FrameText { address, part });
        Some(match message {
            Some(message) => info.with_payload(message, &mut self.above),
            None => info,
        })
    }

    fn reset(&mut self) {
        self.transfers.clear();
    }
}

#[derive(Debug)]
struct FrameText {
    address: Option<u8>,
    part: Part,
}

#[derive(Debug)]
enum Part {
    Single {
        len: usize,
        preview: Preview,
    },
    First {
        len: usize,
        too_long: bool,
    },
    Consecutive {
        sequence: u8,
        state: Progress,
    },
    /// With the last frame.
    Complete {
        len: usize,
        preview: Preview,
    },
    FlowControl {
        status: FlowStatus,
        block_size: u8,
        separation_time: u8,
    },
}

#[derive(Debug)]
enum Progress {
    Going { received: usize, len: usize },
    Unknown,
    Lost { expected: u8 },
    TooLong,
}

fn status_name(status: FlowStatus) -> &'static str {
    match status {
        FlowStatus::Continue => "CTS",
        FlowStatus::Wait => "WAIT",
        FlowStatus::Overflow => "OVFLW",
        FlowStatus::Unknown(_) => "unknown",
    }
}

impl fmt::Display for FrameText {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if let Some(address) = self.address {
            write!(f, "[{address:02X}] ")?;
        }
        match &self.part {
            Part::Single { len, preview } => write!(f, "SF ({len} B): {preview}"),
            Part::First { len, too_long } => {
                write!(f, "FF (total {len} B")?;
                f.write_str(if *too_long { ", too long)" } else { ")" })
            }
            Part::Consecutive { sequence, state } => {
                write!(f, "CF sn={sequence} ")?;
                match state {
                    Progress::Going { received, len } => write!(f, "({received}/{len} B)"),
                    Progress::Unknown => f.write_str("(no transfer in progress)"),
                    Progress::Lost { expected } => {
                        write!(f, "(expected {expected}, transfer aborted)")
                    }
                    Progress::TooLong => f.write_str("(too long, transfer aborted)"),
                }
            }
            Part::Complete { len, preview } => write!(f, "complete ({len} B): {preview}"),
            Part::FlowControl {
                status,
                block_size,
                separation_time,
            } => write!(
                f,
                "FC {} BS={block_size} STmin={separation_time:#04x}",
                status_name(*status)
            ),
        }
    }
}

impl Description for FrameText {
    fn fields(&self) -> Vec<Field> {
        let mut fields = Vec::new();
        fields.extend(self.address.map(|a| Field::new("address", a)));
        let mut add = |name, value: canbus_core::decoder::FieldValue| {
            fields.push(Field::new(name, value));
        };
        match &self.part {
            Part::Single { len, .. } => {
                add("type", "SF".into());
                add("length", (*len).into());
            }
            Part::First { len, .. } => {
                add("type", "FF".into());
                add("length", (*len).into());
            }
            Part::Complete { len, .. } => {
                add("type", "CF".into());
                add("length", (*len).into());
            }
            Part::Consecutive { sequence, state } => {
                add("type", "CF".into());
                add("sequence", (*sequence).into());
                if let Progress::Going { received, len } = state {
                    add("received", (*received).into());
                    add("length", (*len).into());
                }
            }
            Part::FlowControl {
                status,
                block_size,
                separation_time,
            } => {
                add("type", "FC".into());
                add("status", status_name(*status).into());
                add("block_size", (*block_size).into());
                add("separation_time", (*separation_time).into());
            }
        }
        fields
    }
}
