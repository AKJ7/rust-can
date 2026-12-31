//! [`KwpDecoder`] and [`KLineDecoder`]: KWP2000 between others.

use core::fmt;

use canbus_core::decoder::{
    Confidence, Decoder, Description, Field, Info, PayloadDecoder, PayloadDecoders, Preview,
};
use canbus_core::{Frame, Id, Message};

use super::{Nrc, Service, k_line_len};
use crate::decode::{Detail, Names, ServiceText};

const NAMES: Names = Names {
    service: |service| Service(service).name(),
    code: |code| Nrc(code).name(),
    detail: |service| match Service(service) {
        Service::READ_COMMON | Service::WRITE_COMMON | Service::IO_CONTROL_COMMON => Detail::Id(2),
        Service::READ_LOCAL
        | Service::WRITE_LOCAL
        | Service::IO_CONTROL_LOCAL
        | Service::READ_IDENTIFICATION
        | Service::START_SESSION
        | Service::START_ROUTINE
        | Service::STOP_ROUTINE
        | Service::ROUTINE_RESULTS => Detail::Id(1),
        _ => Detail::None,
    },
};

/// Decodes KWP2000 between others, which ISO-TP, TP 2.0 or a K-Line carries: use `carrying` of
/// [`IsoTpDecoder`](canbus_isotp::IsoTpDecoder), `Tp20Decoder` or [`KLineDecoder`].
#[derive(Debug, Clone, Copy, Default)]
pub struct KwpDecoder;

impl KwpDecoder {
    /// Decodes all services that [`Service`] has a name for.
    pub const fn new() -> Self {
        Self
    }
}

impl PayloadDecoder for KwpDecoder {
    fn name(&self) -> &'static str {
        "KWP2000"
    }

    fn decode(&mut self, payload: &[u8]) -> Option<Info> {
        let text = ServiceText::parse(NAMES, payload)?;
        Some(Info::new("KWP2000", Confidence::Medium, text))
    }
}

/// Decodes a K-Line between others, as rust-can's interfaces `elm327_kline` and `kline_raw`
/// have it: each frame is a whole message, and the identifier has its header.
///
/// Other buses can have the same identifiers, so the [`Confidence`] is low unless one of the
/// protocols that it carries knows the message.
#[derive(Debug, Default)]
pub struct KLineDecoder {
    above: PayloadDecoders,
}

impl KLineDecoder {
    /// Only says who sends to whom.
    pub fn new() -> Self {
        Self::default()
    }

    /// Adds a protocol that the messages can have, such as KWP2000 or OBD-II.
    #[must_use]
    pub fn carrying(mut self, decoder: impl PayloadDecoder + 'static) -> Self {
        self.above.push(decoder);
        self
    }
}

impl Decoder for KLineDecoder {
    fn name(&self) -> &'static str {
        "K-Line"
    }

    fn feed(&mut self, msg: &Message) -> Option<Info> {
        let (Frame::Data(_) | Frame::Fd(_)) = &msg.frame else {
            return None;
        };
        let Some(Id::Extended(id)) = msg.frame.id() else {
            return None;
        };
        let [0, format, target, source] = id.as_raw().to_be_bytes() else {
            return None;
        };
        let data = msg.frame.data();
        let data = &data[..k_line_len(format, data.len())];
        if data.is_empty() {
            return None;
        }
        let text = KLineText {
            target,
            source,
            data: Preview::new(data),
        };
        let info = Info::new("K-Line", Confidence::Low, text);
        Some(info.with_payload(data.to_vec(), &mut self.above))
    }

    fn reset(&mut self) {}
}

#[derive(Debug)]
struct KLineText {
    target: u8,
    source: u8,
    data: Preview,
}

impl fmt::Display for KLineText {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "{:02X} to {:02X}: {}",
            self.source, self.target, self.data
        )
    }
}

impl Description for KLineText {
    fn fields(&self) -> alloc::vec::Vec<Field> {
        alloc::vec![
            Field::new("source", self.source),
            Field::new("target", self.target),
        ]
    }
}
