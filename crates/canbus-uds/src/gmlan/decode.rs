//! [`GmlanDecoder`]: GMLAN diagnostics between others.

use alloc::vec::Vec;
use core::fmt;

use canbus_core::decoder::{
    Confidence, Decoder, Decoders, Description, Field, Info, PayloadDecoder, Preview,
};
use canbus_core::{Frame, Id, Message, StandardId};
use canbus_isotp::IsoTpDecoder;

use super::{FUNCTIONAL, GmlanAddress, GmlanDtc, Nrc, Service};
use crate::decode::{Detail, Names, ServiceText};

const NAME: &str = "GMLAN";

const NAMES: Names = Names {
    service: |service| Service(service).name(),
    code: |code| Nrc(code).name(),
    detail: |service| match Service(service) {
        Service::READ_DATA | Service::WRITE_DATA | Service::DEVICE_CONTROL => Detail::Id(1),
        Service::READ_PARAMETER => Detail::Id(2),
        _ => Detail::None,
    },
};

/// The messages, which ISO-TP carries.
#[derive(Debug)]
struct Services;

impl PayloadDecoder for Services {
    fn name(&self) -> &'static str {
        NAME
    }

    fn decode(&mut self, payload: &[u8]) -> Option<Info> {
        let text = ServiceText::parse(NAMES, payload)?;
        Some(Info::new(NAME, Confidence::Medium, text))
    }
}

/// Decodes GMLAN diagnostics between others: the messages in ISO-TP, and the packets without it.
/// Only the identifiers say what is what, so it needs those of the control units.
#[derive(Debug)]
pub struct GmlanDecoder {
    messages: Decoders,
    packets: Vec<StandardId>,
}

impl GmlanDecoder {
    /// Decodes what these control units send and receive, and what is for all of them.
    pub fn new(addresses: impl IntoIterator<Item = GmlanAddress>) -> Self {
        let addresses: Vec<_> = addresses.into_iter().collect();
        let ids = addresses.iter().flat_map(|a| [a.request(), a.response()]);
        let functional = StandardId::new(FUNCTIONAL).map(Id::Standard);
        Self {
            messages: Decoders::new()
                .with_ids(
                    ids.map(Id::Standard),
                    IsoTpDecoder::new().carrying(Services),
                )
                .with_ids(
                    functional,
                    IsoTpDecoder::new().with_address_byte().carrying(Services),
                ),
            packets: addresses.iter().map(GmlanAddress::packets).collect(),
        }
    }

    /// Decodes the control units that most vehicles have: `241` to `25F`, and `7E0` to `7E7`.
    pub fn usual() -> Self {
        let body = (0x241..=0x25F).filter_map(|id| GmlanAddress::from_request(id).ok());
        let powertrain = (0..8).filter_map(|n| GmlanAddress::powertrain(n).ok());
        Self::new(body.chain(powertrain))
    }
}

impl Decoder for GmlanDecoder {
    fn name(&self) -> &'static str {
        NAME
    }

    fn feed(&mut self, msg: &Message) -> Option<Info> {
        if let Frame::Data(frame) = &msg.frame {
            let is_packet = |id| matches!(id, Id::Standard(id) if self.packets.contains(&id));
            if is_packet(frame.id()) {
                let text = Packet::parse(frame.data())?;
                return Some(Info::new(NAME, Confidence::Low, text));
            }
        }
        self.messages.feed(msg)
    }

    fn reset(&mut self) {
        self.messages.reset();
    }
}

/// What comes without ISO-TP.
#[derive(Debug)]
enum Packet {
    /// `None` is the end of the list.
    Fault(Option<GmlanDtc>),
    Data(u8, Preview),
}

impl Packet {
    fn parse(data: &[u8]) -> Option<Self> {
        if let Ok(fault) = GmlanDtc::from_packet(data) {
            return Some(Self::Fault(fault));
        }
        let (number, data) = data.split_first()?;
        Some(Self::Data(*number, Preview::new(data)))
    }
}

impl fmt::Display for Packet {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Fault(Some(dtc)) => {
                write!(f, "fault code {dtc}, status {:02X}", dtc.status.bits())
            }
            Self::Fault(None) => f.write_str("end of fault codes"),
            Self::Data(number, data) => write!(f, "packet {number:02X}: {data}"),
        }
    }
}

impl Description for Packet {
    fn fields(&self) -> Vec<Field> {
        match self {
            Self::Fault(Some(dtc)) => Vec::from([
                Field::new("fault_code", alloc::format!("{dtc}")),
                Field::new("status", dtc.status.bits()),
            ]),
            Self::Fault(None) => Vec::new(),
            Self::Data(number, _) => Vec::from([Field::new("packet", *number)]),
        }
    }
}
