//! [`Kw1281Decoder`]: KW1281 between others.

use alloc::string::String;
use alloc::vec::Vec;
use core::fmt;

use canbus_core::decoder::{Confidence, Decoder, Description, Field, Info, Preview};
use canbus_core::{Frame, Id, Message};

use super::{AFTER_WAKE_UP, BASE, Fault, MeasuredValue, Title, faults, text};

/// Decodes the blocks of KW1281, as rust-can's interface `kline_raw` has them, with texts, fault
/// codes and measured values.
#[derive(Debug, Clone, Copy, Default)]
pub struct Kw1281Decoder;

impl Kw1281Decoder {
    /// Decodes all blocks.
    pub const fn new() -> Self {
        Self
    }
}

impl Decoder for Kw1281Decoder {
    fn name(&self) -> &'static str {
        "KW1281"
    }

    fn feed(&mut self, msg: &Message) -> Option<Info> {
        let (Frame::Data(_) | Frame::Fd(_)) = &msg.frame else {
            return None;
        };
        let Some(Id::Extended(id)) = msg.frame.id() else {
            return None;
        };
        let id = id.as_raw();
        if id & !(AFTER_WAKE_UP | 0xFF) != BASE {
            return None;
        }
        let (&title, data) = msg.frame.data().split_first()?;
        let title = Title(title);
        let content = match title {
            Title::TEXT if data.first() != Some(&0) => Content::Text(text(data)),
            Title::FAULTS => Content::Faults(faults(data)),
            Title::GROUP => Content::Values(MeasuredValue::all(data)),
            _ => Content::Other(Preview::new(data)),
        };
        let block = BlockText {
            module: id.to_le_bytes()[0],
            title,
            content,
        };
        Some(Info::new("KW1281", Confidence::High, block))
    }

    fn reset(&mut self) {}
}

#[derive(Debug)]
struct BlockText {
    module: u8,
    title: Title,
    content: Content,
}

#[derive(Debug)]
enum Content {
    Text(String),
    Faults(Vec<Fault>),
    Values(Vec<MeasuredValue>),
    Other(Preview),
}

impl fmt::Display for BlockText {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "module {:02X}: {}", self.module, self.title)?;
        let separator = |index| if index == 0 { ": " } else { ", " };
        match &self.content {
            Content::Text(text) => write!(f, ": {text}"),
            Content::Faults(faults) if faults.is_empty() => f.write_str(": none"),
            Content::Faults(faults) => {
                for (index, fault) in faults.iter().enumerate() {
                    let before = separator(index);
                    write!(f, "{before}{fault} status {:02X}", fault.status)?;
                }
                Ok(())
            }
            Content::Values(values) => {
                for (index, value) in values.iter().enumerate() {
                    write!(f, "{}{value}", separator(index))?;
                }
                Ok(())
            }
            Content::Other(data) if data.is_empty() => Ok(()),
            Content::Other(data) => write!(f, ": {data}"),
        }
    }
}

impl Description for BlockText {
    fn fields(&self) -> Vec<Field> {
        let mut fields = Vec::from([
            Field::new("module", self.module),
            Field::new("title", self.title.0),
        ]);
        match &self.content {
            Content::Text(text) => fields.push(Field::new("text", text.as_str())),
            Content::Faults(faults) => {
                fields.extend(faults.iter().map(|f| Field::new("fault_code", f.code)));
            }
            Content::Values(values) => {
                let values = values.iter().map(|v| alloc::format!("{v}"));
                fields.extend(values.map(|value| Field::new("value", value)));
            }
            Content::Other(_) => {}
        }
        fields
    }
}
