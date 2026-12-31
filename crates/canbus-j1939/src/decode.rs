//! [`J1939Decoder`]: J1939 between others.

use alloc::collections::BTreeSet;
use alloc::string::String;
use alloc::vec::Vec;
use core::fmt;

use canbus_core::decoder::{
    Confidence, Decoder, Description, Field, Info, Limits, Preview, Transfers,
};
use canbus_core::{Channel, Frame, Message};

use crate::fast::{self, Step};
use crate::transport::{Control, Kind};
use crate::{DiagnosticMessage, GLOBAL_ADDRESS, J1939Id, Name, Pgn, fd};

const NAME: &str = "J1939";
/// Software, component and vehicle identification.
const TEXTS: [u32; 3] = [0xFEDA, 0xFEEB, 0xFEEC];

/// The channel, the sender, the receiver, the protocol and its session.
type Key = (Option<Channel>, u8, u8, Kind, u8);
/// The channel, the sender, the receiver and the parameter group.
type FastKey = (Option<Channel>, u8, u8, Pgn);
/// Finds the name of a parameter group.
type Names = fn(Pgn) -> Option<&'static str>;

#[derive(Debug)]
struct Unfinished {
    pgn: Pgn,
    len: usize,
    packets: u32,
    /// The number of the next packet.
    next: u32,
    /// Where the extended protocol counts from.
    offset: u32,
}

/// Decodes J1939 between others: identifiers, requests, address claims, fault codes (DM1 and
/// DM2), several parameter groups in a CAN FD frame, and the transport protocols, whose messages
/// it puts together: the one for up to 1785 bytes, the extended one, and that of J1939-22.
///
/// Every frame with an extended identifier could be J1939, so the [`Confidence`] is low where
/// only the identifier speaks for it.
///
/// Ported from `CANExplorer`, with these differences: a packet that is missing doesn't end a
/// transfer to a single node, as the receiver can ask for it again, and memory is limited:
/// with the default [`Limits`], messages of more than 1 MiB are not put together.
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
    fast: Transfers<FastKey, Option<fast::Unfinished>>,
    fast_packets: BTreeSet<Pgn>,
    names: Names,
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
            fast: Transfers::new(limits),
            fast_packets: BTreeSet::new(),
            names: |_| None,
        }
    }

    /// Puts together fast packets with these parameter groups, as in NMEA 2000. The feature
    /// `nmea2000` has a list.
    #[must_use]
    pub fn with_fast_packets(mut self, fast_packets: impl IntoIterator<Item = Pgn>) -> Self {
        self.fast_packets.extend(fast_packets);
        self
    }

    /// Finds the names of parameter groups with this, except for a few that the decoder knows.
    /// The features `nmea2000` and `rvc` have such a function.
    #[must_use]
    pub fn with_names(mut self, names: fn(Pgn) -> Option<&'static str>) -> Self {
        self.names = names;
        self
    }

    /// How many messages are unfinished.
    pub fn unfinished(&self) -> usize {
        self.transfers.len() + self.fast.len()
    }

    fn control(
        &mut self,
        channel: Option<&Channel>,
        id: J1939Id,
        kind: Kind,
        data: &[u8],
    ) -> Option<Content> {
        let (control, session, pgn) = Control::decode(kind, data)?;
        let to = id.destination().unwrap_or(GLOBAL_ADDRESS);
        let key = (channel.cloned(), id.source(), to, kind, session);
        let reverse = || (channel.cloned(), to, id.source(), kind, session);
        match control {
            Control::RequestToSend { len, packets, .. } | Control::Broadcast { len, packets } => {
                let len = usize::try_from(len).unwrap_or(usize::MAX);
                // Others are not what they say.
                if kind.packet_count(len) == Some(packets) {
                    let transfer = Unfinished {
                        pgn,
                        len,
                        packets,
                        next: 1,
                        offset: 0,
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
                        let whole = usize::try_from(next - 1).unwrap_or(usize::MAX);
                        let len = whole.saturating_mul(kind.packet_len());
                        self.transfers.truncate(&key, len);
                    }
                }
            }
            Control::Offset { offset, .. } => {
                if let Some((transfer, _)) = self.transfers.get(&key) {
                    transfer.offset = offset;
                }
            }
            // The receiver may still ask for some of it again.
            Control::Finished { .. } => {}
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
        kind: Kind,
        data: &[u8],
    ) -> Option<(Content, Option<Vec<u8>>)> {
        let (session, number, data) = kind.split_packet(data)?;
        let to = id.destination().unwrap_or(GLOBAL_ADDRESS);
        let key = (channel.cloned(), id.source(), to, kind, session);
        let packet = |number, state| (Content::Packet { number, state }, None);
        let Some((transfer, received)) = self.transfers.get(&key) else {
            return Some(packet(number, Progress::Unknown));
        };
        let number = number.saturating_add(transfer.offset);
        let (expected, packets, pgn, len) =
            (transfer.next, transfer.packets, transfer.pgn, transfer.len);
        let missing = (len - received.len()).min(kind.packet_len());
        if number != expected || data.len() < missing {
            // Nobody can ask a broadcast for it again.
            if id.destination().is_none() {
                self.transfers.remove(&key);
            }
            return Some(packet(number, Progress::Lost { expected }));
        }
        transfer.next = number + 1; // there are at most 2²⁴
        if !self.transfers.append(&key, &data[..missing]) {
            return Some(packet(number, Progress::GivenUp));
        }
        if number < packets {
            return Some(packet(number, Progress::Going { packets }));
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

    /// The same for a frame of a fast packet.
    fn fast(
        &mut self,
        channel: Option<&Channel>,
        id: J1939Id,
        data: &[u8],
    ) -> Option<(Content, Option<Vec<u8>>)> {
        let number = u32::from(data.first()? & 0x1F);
        let to = id.destination().unwrap_or(GLOBAL_ADDRESS);
        let key = (channel.cloned(), id.source(), to, id.pgn());
        if number == 0 {
            self.fast.start(key.clone(), None);
        }
        let mut unknown = None;
        let state = self.fast.get(&key).map(|(state, _)| state);
        let (step, lost) = fast::Unfinished::feed(state.unwrap_or(&mut unknown), data);
        if step != Step::Going {
            self.fast.remove(&key);
        }
        let state = match step {
            Step::Going => Progress::Fast,
            Step::Unknown if lost => Progress::OutOfOrder,
            Step::Unknown => Progress::Unknown,
            Step::Complete(message) => {
                let content = Content::Complete {
                    number,
                    pgn: id.pgn(),
                    len: message.len(),
                    meaning: Meaning::of(id.pgn(), &message),
                };
                return Some((content, Some(message)));
            }
        };
        Some((Content::Packet { number, state }, None))
    }
}

impl Decoder for J1939Decoder {
    fn name(&self) -> &'static str {
        NAME
    }

    fn feed(&mut self, msg: &Message) -> Option<Info> {
        let (raw, data, is_fd) = match &msg.frame {
            Frame::Data(frame) => (frame.id(), frame.data(), false),
            Frame::Fd(frame) => (frame.id(), frame.data(), true),
            _ => return None,
        };
        let id = J1939Id::from_id(raw)?;
        let channel = msg.channel.as_ref();
        let (content, message) = match Kind::of(id.pgn(), is_fd) {
            Some((kind, false)) => (self.control(channel, id, kind, data), None),
            Some((kind, true)) => self.data(channel, id, kind, data).unzip(),
            None if is_fd && id.pgn() == Pgn::CONTAINER => {
                let groups = fd::split(data).into_iter().map(|group| GroupInFrame {
                    pgn: group.pgn,
                    meaning: Meaning::of(group.pgn, &group.data),
                    is_assured: group.assurance.is_some(),
                });
                let groups: Vec<_> = groups.collect();
                (
                    (!groups.is_empty()).then_some(Content::Groups(groups)),
                    None,
                )
            }
            None if self.fast_packets.contains(&id.pgn()) => self.fast(channel, id, data).unzip(),
            None => (Some(Content::Group(Meaning::of(id.pgn(), data))), None),
        };
        let confidence = match &content {
            Some(
                Content::Complete { .. }
                | Content::Packet {
                    state: Progress::Going { .. } | Progress::GivenUp,
                    ..
                },
            ) => Confidence::High,
            Some(
                Content::Control(..)
                | Content::Groups(_)
                | Content::Packet {
                    state: Progress::Fast,
                    ..
                },
            ) => Confidence::Medium,
            Some(Content::Group(meaning)) if !matches!(meaning, Meaning::Unknown(_)) => {
                Confidence::Medium
            }
            _ => Confidence::Low,
        };
        // Data that breaks the rules of the transport protocol
        let content =
            content.unwrap_or_else(|| Content::Group(Meaning::Unknown(Preview::new(data))));
        let names = self.names;
        let mut info = Info::new(NAME, confidence, Text { id, content, names });
        info.payload = message.flatten();
        Some(info)
    }

    fn reset(&mut self) {
        self.transfers.clear();
        self.fast.clear();
    }
}

#[derive(Debug)]
struct Text {
    id: J1939Id,
    content: Content,
    names: Names,
}

#[derive(Debug)]
enum Content {
    /// A parameter group in one frame.
    Group(Meaning),
    /// Several in a CAN FD frame.
    Groups(Vec<GroupInFrame>),
    Control(Control, Pgn),
    Packet {
        number: u32,
        state: Progress,
    },
    /// With the last packet.
    Complete {
        number: u32,
        pgn: Pgn,
        len: usize,
        meaning: Meaning,
    },
}

#[derive(Debug)]
struct GroupInFrame {
    pgn: Pgn,
    meaning: Meaning,
    is_assured: bool,
}

#[derive(Debug)]
enum Progress {
    Going {
        packets: u32,
    },
    Unknown,
    Lost {
        expected: u32,
    },
    /// Of a message that is too long to remember.
    GivenUp,
    /// Of a fast packet that goes on.
    Fast,
    /// Of a fast packet from which a frame is missing.
    OutOfOrder,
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
    Faults(DiagnosticMessage),
    Text(String),
    Unknown(Preview),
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
            DiagnosticMessage::ACTIVE | DiagnosticMessage::EARLIER => {
                DiagnosticMessage::decode(data).map(Self::Faults)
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
        0x2500 => "Multi-PG",
        0x4D00 => "FD.TP.CM",
        0x4E00 => "FD.TP.DT",
        0xC700 => "ETP.DT",
        0xC800 => "ETP.CM",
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

struct Group(Pgn, Names);

impl fmt::Display for Group {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}", self.0)?;
        match group_name(self.0).or_else(|| (self.1)(self.0)) {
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

struct MeaningText<'a>(&'a Meaning, Names);

impl fmt::Display for MeaningText<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.0 {
            Meaning::Request(pgn) => write!(f, "{}", Group(*pgn, self.1)),
            Meaning::Acknowledgment { control, pgn } => {
                write!(
                    f,
                    "{} for {}",
                    acknowledgment(*control),
                    Group(*pgn, self.1)
                )
            }
            Meaning::Name(name) => write!(f, "NAME {name}"),
            Meaning::Command(name, address) => write!(f, "NAME {name} takes {address:02X}"),
            Meaning::Faults(faults) => write!(f, "{faults}"),
            Meaning::Text(text) => write!(f, "\"{text}\""),
            Meaning::Unknown(data) => write!(f, "{data}"),
        }
    }
}

impl fmt::Display for Text {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let id = &self.id;
        let group = |pgn| Group(pgn, self.names);
        write!(f, "{} {:02X} to ", group(id.pgn()), id.source())?;
        match id.destination() {
            Some(address) => write!(f, "{address:02X}")?,
            None => f.write_str("all")?,
        }
        write!(f, ", P{}", id.priority())?;
        match &self.content {
            Content::Group(Meaning::Unknown(data)) if data.is_empty() => Ok(()),
            Content::Group(meaning) => write!(f, ": {}", MeaningText(meaning, self.names)),
            Content::Groups(groups) => {
                for (index, part) in groups.iter().enumerate() {
                    let before = if index == 0 { ": " } else { "; " };
                    write!(f, "{before}{}", group(part.pgn))?;
                    if part.is_assured {
                        f.write_str(" (with assurance data)")?;
                    }
                    write!(f, ": {}", MeaningText(&part.meaning, self.names))?;
                }
                Ok(())
            }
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
                    Control::Offset { packets, offset } => {
                        write!(f, "DPO {packets} packets after #{offset}")
                    }
                    Control::Finished { len, packets } => {
                        write!(f, "EndOfMsgStatus {len} B in {packets} packets")
                    }
                    Control::EndOfMessage { len, packets } => {
                        write!(f, "EndOfMsgAck {len} B in {packets} packets")
                    }
                    Control::Broadcast { len, packets } => {
                        write!(f, "BAM {len} B in {packets} packets")
                    }
                    Control::Abort(reason) => write!(f, "abort ({reason})"),
                }?;
                write!(f, " for {}", group(*pgn))
            }
            Content::Packet { number, state } => {
                write!(f, ": #{number}")?;
                match state {
                    Progress::Going { packets } => write!(f, "/{packets}"),
                    Progress::Unknown => f.write_str(" (no transfer in progress)"),
                    Progress::GivenUp => f.write_str(" (too long to put together)"),
                    Progress::Fast => f.write_str(" of a fast packet"),
                    Progress::OutOfOrder => f.write_str(" (a frame is missing)"),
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
                ": #{number}, complete {} ({len} B): {}",
                group(*pgn),
                MeaningText(meaning, self.names)
            ),
        }
    }
}

impl Description for Text {
    fn fields(&self) -> Vec<Field> {
        let id = &self.id;
        let pgn = match &self.content {
            Content::Complete { pgn, .. } | Content::Control(_, pgn) => *pgn,
            _ => id.pgn(),
        };
        let mut fields = Vec::from([
            Field::new("pgn", pgn.as_raw()),
            Field::new("source", id.source()),
            Field::new("priority", id.priority()),
        ]);
        fields.extend(id.destination().map(|to| Field::new("destination", to)));
        match &self.content {
            Content::Group(meaning) | Content::Complete { meaning, .. } => {
                meaning.add_to(&mut fields);
            }
            Content::Groups(groups) => {
                for group in groups {
                    fields.push(Field::new("group", group.pgn.as_raw()));
                    group.meaning.add_to(&mut fields);
                }
            }
            Content::Control(..) | Content::Packet { .. } => {}
        }
        fields
    }
}

impl Meaning {
    fn add_to(&self, fields: &mut Vec<Field>) {
        match self {
            Self::Request(pgn) => fields.push(Field::new("requested", pgn.as_raw())),
            Self::Acknowledgment { control, pgn } => {
                fields.push(Field::new("answer", acknowledgment(*control)));
                fields.push(Field::new("requested", pgn.as_raw()));
            }
            Self::Name(name) => fields.push(Field::new("name", name.as_raw())),
            Self::Command(name, address) => {
                fields.push(Field::new("name", name.as_raw()));
                fields.push(Field::new("address", *address));
            }
            Self::Faults(message) => {
                for fault in &message.faults {
                    fields.push(Field::new("spn", fault.spn));
                    fields.push(Field::new("fmi", fault.failure_mode));
                    fields.push(Field::new("count", fault.count));
                }
            }
            Self::Text(text) => fields.push(Field::new("text", text.as_str())),
            Self::Unknown(_) => {}
        }
    }
}
