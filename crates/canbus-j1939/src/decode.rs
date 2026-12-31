//! [`J1939Decoder`]: J1939 between others.

use alloc::string::String;
use alloc::vec::Vec;
use core::fmt;

use canbus_core::decoder::{
    Confidence, Decoder, Description, Field, Info, Limits, Preview, Transfers,
};
use canbus_core::{Channel, Frame, Message};

use crate::transport::{Control, MAX_LEN, PACKET_LEN, packet_count};
use crate::{GLOBAL_ADDRESS, J1939Id, Name, Pgn};

const NAME: &str = "J1939";
/// Active and earlier fault codes: DM1 and DM2.
const FAULT_CODES: [u32; 2] = [0xFECA, 0xFECB];
/// Software, component and vehicle identification.
const TEXTS: [u32; 3] = [0xFEDA, 0xFEEB, 0xFEEC];
/// Of the fault codes in one message, the ones that are described.
const MAX_FAULTS: usize = 20;

/// The channel, the sender and the receiver.
type Key = (Option<Channel>, u8, u8);

#[derive(Debug)]
struct Unfinished {
    pgn: Pgn,
    len: usize,
    packets: u8,
    /// The number of the next packet.
    next: u8,
}

/// Decodes J1939 between others: identifiers, requests, address claims, fault codes (DM1 and
/// DM2), and the transport protocol, whose messages it puts together.
///
/// Every frame with an extended identifier could be J1939, so the [`Confidence`] is low where
/// only the identifier speaks for it.
///
/// Ported from `CANExplorer`, with these differences: a packet that is missing doesn't end a
/// transfer to a single node, as the receiver can ask for it again, and memory is limited. The
/// extended transport protocol and J1939-22 are not decoded.
///
/// ```
/// use canbus_core::{DataFrame, Decoder as _, Message, Timestamp, id};
/// use canbus_j1939::J1939Decoder;
///
/// let mut decoder = J1939Decoder::new();
/// let frame = DataFrame::new(id::extended(0x18EA_FF80)?, &[0xEC, 0xFE, 0x00])?;
/// let info = decoder.feed(&Message::new(frame.into(), Timestamp::ZERO)).unwrap();
/// assert_eq!(
///     info.to_string(),
///     "J1939 EA00 Request 80 to all, P6: FEEC Vehicle Identification"
/// );
/// # Ok::<(), canbus_core::FrameError>(())
/// ```
#[derive(Debug)]
pub struct J1939Decoder {
    transfers: Transfers<Key, Unfinished>,
}

impl Default for J1939Decoder {
    fn default() -> Self {
        Self::new()
    }
}

impl J1939Decoder {
    /// Decodes all parameter groups.
    pub fn new() -> Self {
        Self::with_limits(Limits::default())
    }

    /// The same, but it remembers more or less.
    pub fn with_limits(limits: Limits) -> Self {
        Self {
            transfers: Transfers::new(limits),
        }
    }

    /// How many messages are unfinished.
    pub fn unfinished(&self) -> usize {
        self.transfers.len()
    }

    fn control(&mut self, channel: Option<&Channel>, id: J1939Id, data: &[u8]) -> Option<Content> {
        let (control, pgn) = Control::decode(data)?;
        let to = id.destination().unwrap_or(GLOBAL_ADDRESS);
        let key = (channel.cloned(), id.source(), to);
        let reverse = || (channel.cloned(), to, id.source());
        match control {
            Control::RequestToSend { len, packets, .. } | Control::Broadcast { len, packets } => {
                let len = len.into();
                // Others are not what they say.
                if (9..=MAX_LEN).contains(&len) && packets == packet_count(len) {
                    let transfer = Unfinished {
                        pgn,
                        len,
                        packets,
                        next: 1,
                    };
                    self.transfers.start(key, transfer);
                } else {
                    self.transfers.remove(&key);
                }
            }
            Control::ClearToSend { packets, next } => {
                let key = reverse();
                if let Some((transfer, _)) = self.transfers.get(&key) {
                    // It can only ask again for what was heard.
                    if packets > 0 && (1..transfer.next).contains(&next) {
                        transfer.next = next;
                        let len = usize::from(next - 1) * PACKET_LEN;
                        self.transfers.truncate(&key, len);
                    }
                }
            }
            Control::EndOfMessage { .. } => {
                self.transfers.remove(&reverse());
            }
            Control::Abort(_) => {
                self.transfers.remove(&key);
                self.transfers.remove(&reverse());
            }
        }
        Some(Content::Control(control, pgn))
    }

    /// Returns a whole message with its last packet.
    fn data(
        &mut self,
        channel: Option<&Channel>,
        id: J1939Id,
        data: &[u8],
    ) -> Option<(Content, Option<Vec<u8>>)> {
        let (&number, data) = data.split_first()?;
        let to = id.destination().unwrap_or(GLOBAL_ADDRESS);
        let key = (channel.cloned(), id.source(), to);
        let packet = |state| (Content::Packet { number, state }, None);
        let Some((transfer, received)) = self.transfers.get(&key) else {
            return Some(packet(Progress::Unknown));
        };
        let (expected, packets, pgn, len) =
            (transfer.next, transfer.packets, transfer.pgn, transfer.len);
        let missing = (len - received.len()).min(PACKET_LEN);
        if number != expected || data.len() < missing {
            // Nobody can ask a broadcast for it again.
            if id.destination().is_none() {
                self.transfers.remove(&key);
            }
            return Some(packet(Progress::Lost { expected }));
        }
        // At most 255 packets, and after the last one it is over.
        transfer.next = number.saturating_add(1);
        self.transfers.append(&key, &data[..missing]);
        if number < packets {
            return Some(packet(Progress::Going { packets }));
        }
        let message = self.transfers.remove(&key).map(|(_, data)| data);
        let content = Content::Complete {
            number,
            pgn,
            len,
            meaning: Meaning::of(pgn, message.as_deref().unwrap_or_default()),
        };
        Some((content, message))
    }
}

impl Decoder for J1939Decoder {
    fn name(&self) -> &'static str {
        NAME
    }

    fn feed(&mut self, msg: &Message) -> Option<Info> {
        let Frame::Data(frame) = &msg.frame else {
            return None;
        };
        let id = J1939Id::from_id(frame.id())?;
        let (channel, data) = (msg.channel.as_ref(), frame.data());
        let mut message = None;
        let content = match id.pgn() {
            Pgn::TRANSPORT_CONTROL => self.control(channel, id, data),
            Pgn::TRANSPORT_DATA => self.data(channel, id, data).map(|(content, whole)| {
                message = whole;
                content
            }),
            pgn => Some(Content::Group(Meaning::of(pgn, data))),
        };
        let confidence = match &content {
            Some(
                Content::Complete { .. }
                | Content::Packet {
                    state: Progress::Going { .. },
                    ..
                },
            ) => Confidence::High,
            Some(Content::Control(..)) => Confidence::Medium,
            Some(Content::Group(meaning)) if !matches!(meaning, Meaning::Unknown(_)) => {
                Confidence::Medium
            }
            _ => Confidence::Low,
        };
        // Data that breaks the rules of the transport protocol
        let content =
            content.unwrap_or_else(|| Content::Group(Meaning::Unknown(Preview::new(data))));
        let mut info = Info::new(NAME, confidence, Text { id, content });
        info.payload = message;
        Some(info)
    }

    fn reset(&mut self) {
        self.transfers.clear();
    }
}

#[derive(Debug)]
struct Text {
    id: J1939Id,
    content: Content,
}

#[derive(Debug)]
enum Content {
    /// A parameter group in one frame.
    Group(Meaning),
    Control(Control, Pgn),
    Packet {
        number: u8,
        state: Progress,
    },
    /// With the last packet.
    Complete {
        number: u8,
        pgn: Pgn,
        len: usize,
        meaning: Meaning,
    },
}

#[derive(Debug)]
enum Progress {
    Going { packets: u8 },
    Unknown,
    Lost { expected: u8 },
}

/// What the data of a parameter group says.
#[derive(Debug)]
enum Meaning {
    Request(Pgn),
    Acknowledgment {
        control: u8,
        pgn: Pgn,
    },
    /// Of a claim.
    Name(Name),
    Command(Name, u8),
    Faults {
        lamps: u8,
        faults: Vec<Fault>,
        more: usize,
    },
    Text(String),
    Unknown(Preview),
}

/// A fault code, as in the current version of the standard.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Fault {
    /// What is faulty: a suspect parameter number.
    spn: u32,
    /// In what way.
    failure_mode: u8,
    count: u8,
}

impl Fault {
    fn from_bytes([a, b, c, d]: [u8; 4]) -> Self {
        Self {
            spn: u32::from_le_bytes([a, b, c >> 5, 0]),
            failure_mode: c & 0x1F,
            count: d & 0x7F,
        }
    }
}

impl Meaning {
    fn of(pgn: Pgn, data: &[u8]) -> Self {
        Self::known(pgn, data).unwrap_or_else(|| Self::Unknown(Preview::new(data)))
    }

    fn known(pgn: Pgn, data: &[u8]) -> Option<Self> {
        let name = || Some(Name::from_raw(u64::from_le_bytes(*data.first_chunk()?)));
        match pgn {
            Pgn::REQUEST => Pgn::from_bytes(*data.first_chunk()?).map(Self::Request),
            Pgn::ACKNOWLEDGMENT => {
                let &[control, _, _, _, _, a, b, c] = data else {
                    return None;
                };
                let pgn = Pgn::from_bytes([a, b, c])?;
                Some(Self::Acknowledgment { control, pgn })
            }
            Pgn::ADDRESS_CLAIMED => name().map(Self::Name),
            Pgn::COMMANDED_ADDRESS => Some(Self::Command(name()?, *data.get(8)?)),
            _ if FAULT_CODES.contains(&pgn.as_raw()) => {
                let [lamps, _, codes @ ..] = data else {
                    return None;
                };
                let codes = codes.chunks_exact(4);
                let mut faults: Vec<_> = codes
                    .map(|c| Fault::from_bytes([c[0], c[1], c[2], c[3]]))
                    // There is none, which some send as zeros and some as ones.
                    .filter(|fault| {
                        !matches!((fault.spn, fault.failure_mode), (0, 0) | (0x7_FFFF, 31))
                    })
                    .collect();
                let more = faults.len().saturating_sub(MAX_FAULTS);
                faults.truncate(MAX_FAULTS);
                Some(Self::Faults {
                    lamps: *lamps,
                    faults,
                    more,
                })
            }
            _ if TEXTS.contains(&pgn.as_raw()) && data.len() > 8 => {
                let text = data.iter().map(|byte| match byte {
                    0x20..=0x7E => char::from(*byte),
                    _ => '.',
                });
                Some(Self::Text(text.collect()))
            }
            _ => None,
        }
    }
}

/// The name of a parameter group, for a few that this crate has something to do with.
fn group_name(pgn: Pgn) -> Option<&'static str> {
    Some(match pgn.as_raw() {
        0xE800 => "Acknowledgment",
        0xEA00 => "Request",
        0xEB00 => "TP.DT",
        0xEC00 => "TP.CM",
        0xEE00 => "Address Claimed",
        0xFECA => "DM1",
        0xFECB => "DM2",
        0xFED8 => "Commanded Address",
        0xFEDA => "Software Identification",
        0xFEEB => "Component Identification",
        0xFEEC => "Vehicle Identification",
        _ => return None,
    })
}

struct Group(Pgn);

impl fmt::Display for Group {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}", self.0)?;
        match group_name(self.0) {
            Some(name) => write!(f, " {name}"),
            None => Ok(()),
        }
    }
}

fn acknowledgment(control: u8) -> &'static str {
    match control {
        0 => "ACK",
        1 => "NACK",
        2 => "access denied",
        3 => "cannot respond",
        _ => "unknown answer",
    }
}

/// The lamps that are on.
fn lamps(byte: u8) -> impl Iterator<Item = &'static str> {
    let lamps = [
        (6_u8, "malfunction"),
        (4, "red stop"),
        (2, "amber warning"),
        (0, "protect"),
    ];
    let is_on = move |(shift, name): (u8, _)| (byte >> shift & 3 == 1).then_some(name);
    lamps.into_iter().filter_map(is_on)
}

impl fmt::Display for Meaning {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Request(pgn) => write!(f, "{}", Group(*pgn)),
            Self::Acknowledgment { control, pgn } => {
                write!(f, "{} for {}", acknowledgment(*control), Group(*pgn))
            }
            Self::Name(name) => write!(f, "NAME {name}"),
            Self::Command(name, address) => write!(f, "NAME {name} takes {address:02X}"),
            Self::Faults {
                lamps: byte,
                faults,
                more,
            } => {
                for (index, lamp) in lamps(*byte).enumerate() {
                    write!(f, "{}{lamp}", if index == 0 { "lamps " } else { "+" })?;
                }
                if lamps(*byte).next().is_some() {
                    f.write_str(", ")?;
                }
                if faults.is_empty() {
                    f.write_str("no faults")?;
                }
                for (index, fault) in faults.iter().enumerate() {
                    let comma = if index == 0 { "" } else { ", " };
                    let Fault {
                        spn,
                        failure_mode,
                        count,
                    } = fault;
                    write!(f, "{comma}SPN {spn} FMI {failure_mode} ({count}x)")?;
                }
                if *more > 0 {
                    write!(f, " and {more} more")?;
                }
                Ok(())
            }
            Self::Text(text) => write!(f, "\"{text}\""),
            Self::Unknown(data) => write!(f, "{data}"),
        }
    }
}

impl fmt::Display for Text {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let id = &self.id;
        write!(f, "{} {:02X} to ", Group(id.pgn()), id.source())?;
        match id.destination() {
            Some(address) => write!(f, "{address:02X}")?,
            None => f.write_str("all")?,
        }
        write!(f, ", P{}", id.priority())?;
        match &self.content {
            Content::Group(Meaning::Unknown(data)) if data.is_empty() => Ok(()),
            Content::Group(meaning) => write!(f, ": {meaning}"),
            Content::Control(control, pgn) => {
                f.write_str(": ")?;
                match control {
                    Control::RequestToSend { len, packets, .. } => {
                        write!(f, "RTS {len} B in {packets} packets")
                    }
                    Control::ClearToSend { packets: 0, .. } => f.write_str("CTS wait"),
                    Control::ClearToSend { packets, next } => {
                        write!(f, "CTS {packets} packets from #{next}")
                    }
                    Control::EndOfMessage { len, packets } => {
                        write!(f, "EndOfMsgAck {len} B in {packets} packets")
                    }
                    Control::Broadcast { len, packets } => {
                        write!(f, "BAM {len} B in {packets} packets")
                    }
                    Control::Abort(reason) => write!(f, "abort ({reason})"),
                }?;
                write!(f, " for {}", Group(*pgn))
            }
            Content::Packet { number, state } => {
                write!(f, ": #{number}")?;
                match state {
                    Progress::Going { packets } => write!(f, "/{packets}"),
                    Progress::Unknown => f.write_str(" (no transfer in progress)"),
                    Progress::Lost { expected } => write!(f, " (expected #{expected})"),
                }
            }
            Content::Complete {
                number,
                pgn,
                len,
                meaning,
            } => write!(
                f,
                ": #{number}, complete {} ({len} B): {meaning}",
                Group(*pgn)
            ),
        }
    }
}

impl Description for Text {
    fn fields(&self) -> Vec<Field> {
        let id = &self.id;
        let (pgn, meaning) = match &self.content {
            Content::Group(meaning) => (id.pgn(), Some(meaning)),
            Content::Complete { pgn, meaning, .. } => (*pgn, Some(meaning)),
            Content::Control(_, pgn) => (*pgn, None),
            Content::Packet { .. } => (id.pgn(), None),
        };
        let mut fields = Vec::from([
            Field::new("pgn", pgn.as_raw()),
            Field::new("source", id.source()),
            Field::new("priority", id.priority()),
        ]);
        fields.extend(id.destination().map(|to| Field::new("destination", to)));
        match meaning {
            Some(Meaning::Request(pgn)) => fields.push(Field::new("requested", pgn.as_raw())),
            Some(Meaning::Acknowledgment { control, pgn }) => {
                fields.push(Field::new("answer", acknowledgment(*control)));
                fields.push(Field::new("requested", pgn.as_raw()));
            }
            Some(Meaning::Name(name)) => fields.push(Field::new("name", name.as_raw())),
            Some(Meaning::Command(name, address)) => {
                fields.push(Field::new("name", name.as_raw()));
                fields.push(Field::new("address", *address));
            }
            Some(Meaning::Faults { faults, .. }) => {
                for fault in faults {
                    fields.push(Field::new("spn", fault.spn));
                    fields.push(Field::new("fmi", fault.failure_mode));
                    fields.push(Field::new("count", fault.count));
                }
            }
            Some(Meaning::Text(text)) => fields.push(Field::new("text", text.as_str())),
            Some(Meaning::Unknown(_)) | None => {}
        }
        fields
    }
}
