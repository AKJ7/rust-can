//! [`Tp20Decoder`]: TP 2.0 between others.

use alloc::collections::BTreeMap;
use alloc::vec::Vec;
use core::fmt;

use canbus_core::decoder::{
    Confidence, Decoder, Description, Field, Info, PayloadDecoder, PayloadDecoders, Preview,
};
use canbus_core::{Frame, Id, Message};

use super::packet::{Assembler, Outcome, Packet};
use super::{ACCEPTED, REFUSED, SETUP, SETUP_ID};

const NAME: &str = "TP 2.0";
/// The channels that are remembered. Each can have two messages of 64 KiB.
const MAX_CHANNELS: usize = 64;

type Key = (Option<canbus_core::Channel>, u16);

/// One direction of an open channel.
#[derive(Debug)]
struct Direction {
    module: u8,
    to_module: bool,
    assembler: Assembler,
    used: u64,
}

/// Decodes TP 2.0 between others, and puts the messages together.
///
/// A module chooses the identifiers of a channel when it opens it. So only channels whose
/// opening was heard are decoded, and broadcasts not at all.
#[derive(Debug, Default)]
pub struct Tp20Decoder {
    channels: BTreeMap<Key, Direction>,
    clock: u64,
    above: PayloadDecoders,
}

impl Tp20Decoder {
    /// Knows no channels yet.
    pub fn new() -> Self {
        Self::default()
    }

    /// Adds a protocol that the messages can have. That is KWP2000 for nearly all modules.
    #[must_use]
    pub fn carrying(mut self, decoder: impl PayloadDecoder + 'static) -> Self {
        self.above.push(decoder);
        self
    }

    fn setup(&mut self, msg: &Message, id: u16, data: &[u8]) -> Option<Text> {
        let &[first, code, low, high, transmit_low, transmit_high, _] = data else {
            return None;
        };
        if id == SETUP_ID {
            return (code == SETUP).then_some(Text::Setup { module: first });
        }
        let module = id
            .checked_sub(SETUP_ID)
            .and_then(|m| u8::try_from(m).ok())?;
        if first != 0 {
            return None;
        }
        if REFUSED.contains(&code) {
            return Some(Text::Refused { module, code });
        }
        // Their upper half says whether they are valid.
        if code != ACCEPTED || high > 7 || transmit_high > 7 {
            return None;
        }
        // As the tester sees it
        let receive = u16::from_be_bytes([high, low]);
        let transmit = u16::from_be_bytes([transmit_high, transmit_low]);
        for (id, to_module) in [(receive, false), (transmit, true)] {
            self.clock += 1;
            let direction = Direction {
                module,
                to_module,
                assembler: Assembler::default(),
                used: self.clock,
            };
            self.channels.insert((msg.channel.clone(), id), direction);
        }
        while self.channels.len() > 2 * MAX_CHANNELS {
            let oldest = self.channels.iter().min_by_key(|(_, d)| d.used);
            let oldest = oldest.map(|(key, _)| key.clone())?;
            self.channels.remove(&oldest);
        }
        Some(Text::Accepted {
            module,
            receive,
            transmit,
        })
    }
}

impl Decoder for Tp20Decoder {
    fn name(&self) -> &'static str {
        NAME
    }

    fn feed(&mut self, msg: &Message) -> Option<Info> {
        let Frame::Data(frame) = &msg.frame else {
            return None;
        };
        let Id::Standard(id) = frame.id() else {
            return None;
        };
        let (id, data) = (id.as_raw(), frame.data());
        let key = (msg.channel.clone(), id);
        let Some(direction) = self.channels.get_mut(&key) else {
            let text = self.setup(msg, id, data)?;
            return Some(Info::new(NAME, Confidence::Medium, text));
        };
        self.clock += 1;
        direction.used = self.clock;
        let (module, to_module) = (direction.module, direction.to_module);
        let mut message = None;
        let content = match Packet::parse(data) {
            None => Content::Unknown(Preview::new(data)),
            Some(Packet::Parameters { is_answer, .. }) => Content::Parameters { is_answer },
            Some(Packet::Test) => Content::Test,
            Some(Packet::Break) => {
                // Who sends it starts again.
                direction.assembler.interrupt();
                Content::Break
            }
            Some(Packet::Disconnect) => Content::Disconnect,
            Some(Packet::Confirmation { ready, number }) => Content::Confirmation { ready, number },
            Some(Packet::Data {
                number, last, data, ..
            }) => match direction.assembler.packet(number, last, data) {
                Outcome::Part => Content::Part(number),
                Outcome::Repeated => Content::Repeated(number),
                Outcome::Lost => Content::Lost(number),
                Outcome::Complete(whole) => {
                    let content = Content::Message(whole.len(), Preview::new(&whole));
                    message = Some(whole);
                    content
                }
            },
        };
        let text = Text::Channel {
            module,
            to_module,
            content,
        };
        let info = Info::new(NAME, Confidence::High, text);
        Some(match message {
            Some(message) => info.with_payload(message, &mut self.above),
            None => info,
        })
    }

    fn reset(&mut self) {
        self.channels.clear();
    }
}

#[derive(Debug)]
enum Text {
    Setup {
        module: u8,
    },
    Accepted {
        module: u8,
        receive: u16,
        transmit: u16,
    },
    Refused {
        module: u8,
        code: u8,
    },
    Channel {
        module: u8,
        to_module: bool,
        content: Content,
    },
}

#[derive(Debug)]
enum Content {
    Parameters { is_answer: bool },
    Test,
    Break,
    Disconnect,
    Confirmation { ready: bool, number: u8 },
    Part(u8),
    Repeated(u8),
    Lost(u8),
    Message(usize, Preview),
    Unknown(Preview),
}

impl fmt::Display for Text {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let (module, to_module, content) = match self {
            Self::Setup { module } => return write!(f, "channel to module {module:02X}?"),
            Self::Accepted {
                module,
                receive,
                transmit,
            } => {
                return write!(
                    f,
                    "channel to module {module:02X}: {transmit:03X}, and back {receive:03X}"
                );
            }
            Self::Refused { module, code } => {
                return write!(f, "module {module:02X} refused a channel: {code:02X}");
            }
            Self::Channel {
                module,
                to_module,
                content,
            } => (module, to_module, content),
        };
        let side = if *to_module { "to" } else { "from" };
        write!(f, "{side} module {module:02X}: ")?;
        match content {
            Content::Parameters { is_answer: false } => f.write_str("parameters?"),
            Content::Parameters { is_answer: true } => f.write_str("parameters"),
            Content::Test => f.write_str("test"),
            Content::Break => f.write_str("break"),
            Content::Disconnect => f.write_str("disconnect"),
            Content::Confirmation { ready, number } => {
                let kind = if *ready { "confirmed" } else { "not ready" };
                write!(f, "{kind}, next #{number}")
            }
            Content::Part(number) => write!(f, "#{number}"),
            Content::Repeated(number) => write!(f, "#{number} again"),
            Content::Lost(number) => write!(f, "#{number} (message incomplete)"),
            Content::Message(len, data) => write!(f, "message ({len} B): {data}"),
            Content::Unknown(data) => write!(f, "unknown: {data}"),
        }
    }
}

impl Description for Text {
    fn fields(&self) -> Vec<Field> {
        let (Self::Setup { module }
        | Self::Accepted { module, .. }
        | Self::Refused { module, .. }
        | Self::Channel { module, .. }) = self;
        let mut fields = Vec::from([Field::new("module", *module)]);
        match self {
            Self::Accepted {
                receive, transmit, ..
            } => {
                fields.push(Field::new("receive_id", *receive));
                fields.push(Field::new("transmit_id", *transmit));
            }
            Self::Refused { code, .. } => fields.push(Field::new("code", *code)),
            Self::Channel {
                to_module, content, ..
            } => {
                fields.push(Field::new("to_module", *to_module));
                if let Content::Message(len, _) = content {
                    fields.push(Field::new("length", *len));
                }
            }
            Self::Setup { .. } => {}
        }
        fields
    }
}
