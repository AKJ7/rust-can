//! [`UdsDecoder`], and what the decoders of similar protocols share.

use alloc::vec::Vec;
use core::fmt;

use canbus_core::decoder::{Confidence, Description, Field, Info, PayloadDecoder, Preview};

use crate::message::Request;
use crate::service::{Nrc, Reset, RoutineControl, Service, Session};

const NEGATIVE: u8 = 0x7F;
const SUPPRESS: u8 = 0x80;

/// The names in a protocol whose messages are built like those of UDS.
#[derive(Clone, Copy)]
pub(crate) struct Names {
    pub(crate) service: fn(u8) -> Option<&'static str>,
    pub(crate) code: fn(u8) -> Option<&'static str>,
    /// How many bytes the identifier behind a service has, and how it is called if it is a
    /// sub-function.
    pub(crate) detail: fn(u8) -> Detail,
}

/// What comes after the first byte of requests and answers.
#[derive(Debug, Clone, Copy)]
pub(crate) enum Detail {
    None,
    /// An identifier with this many bytes.
    Id(usize),
    /// A sub-function with a name.
    #[allow(clippy::type_complexity)]
    Sub(fn(u8) -> Option<&'static str>),
    /// A sub-function, and an identifier of two bytes.
    SubAndId(fn(u8) -> Option<&'static str>),
}

/// A message of such a protocol.
pub(crate) struct ServiceText {
    names: Names,
    kind: Kind,
    service: u8,
    data: Preview,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Kind {
    Request,
    Answer,
    Refusal(u8),
}

impl ServiceText {
    /// `None` if the service has no name.
    pub(crate) fn parse(names: Names, message: &[u8]) -> Option<Self> {
        let (&first, data) = message.split_first()?;
        let (kind, service, data) = if first == NEGATIVE {
            let &[service, code, ref data @ ..] = data else {
                return None;
            };
            (Kind::Refusal(code), service, data)
        } else if (names.service)(first).is_some() {
            (Kind::Request, first, data)
        } else {
            (Kind::Answer, first ^ 0x40, data)
        };
        // Bit 6 is only set in answers.
        (names.service)(service).filter(|_| service & 0x40 == 0)?;
        Some(Self {
            names,
            kind,
            service,
            data: Preview::new(data),
        })
    }

    pub(crate) fn is_request(&self) -> bool {
        self.kind == Kind::Request
    }

    fn detail(&self) -> Detail {
        match self.kind {
            Kind::Refusal(_) => Detail::None,
            _ => (self.names.detail)(self.service),
        }
    }
}

impl fmt::Debug for ServiceText {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "ServiceText({self})")
    }
}

impl fmt::Display for ServiceText {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str((self.names.service)(self.service).unwrap_or_default())?;
        match self.kind {
            Kind::Request => {}
            Kind::Answer => f.write_str(" answer")?,
            Kind::Refusal(code) => {
                f.write_str(" refused: ")?;
                return match (self.names.code)(code) {
                    Some(name) => f.write_str(name),
                    None => write!(f, "code {code:02X}"),
                };
            }
        }
        let data = self.data.as_bytes();
        let sub = |f: &mut fmt::Formatter<'_>, name: fn(u8) -> Option<&'static str>, sub: u8| {
            // The highest bit asks for no answer.
            match name(sub & !SUPPRESS) {
                Some(name) => write!(f, " {name}"),
                None => write!(f, " {:02X}", sub & !SUPPRESS),
            }
        };
        let rest = match (self.detail(), data) {
            (Detail::Sub(name), [first, rest @ ..]) => {
                sub(f, name, *first)?;
                rest
            }
            (Detail::SubAndId(name), [first, high, low, rest @ ..]) => {
                sub(f, name, *first)?;
                write!(f, " {high:02X}{low:02X}")?;
                rest
            }
            (Detail::Id(len), data) if data.len() >= len => {
                let (id, rest) = data.split_at(len);
                f.write_str(" ")?;
                id.iter().try_for_each(|byte| write!(f, "{byte:02X}"))?;
                rest
            }
            _ => data,
        };
        if rest.is_empty() {
            return Ok(());
        }
        // The whole one says whether there is more.
        let more = if self.data.is_cut() { " …" } else { "" };
        write!(f, ": {}{more}", Preview::whole(rest))
    }
}

impl Description for ServiceText {
    fn fields(&self) -> Vec<Field> {
        let kind = match self.kind {
            Kind::Request => "request",
            Kind::Answer => "answer",
            Kind::Refusal(_) => "refusal",
        };
        let mut fields = Vec::from([
            Field::new("type", kind),
            Field::new("service", self.service),
        ]);
        let name = (self.names.service)(self.service);
        fields.extend(name.map(|name| Field::new("name", name)));
        if let Kind::Refusal(code) = self.kind {
            fields.push(Field::new("code", code));
        }
        let number = |bytes: &[u8]| bytes.iter().fold(0, |n, b| n << 8 | u64::from(*b));
        match (self.detail(), self.data.as_bytes()) {
            (Detail::Sub(_), [sub, ..]) => fields.push(Field::new("sub_function", *sub)),
            (Detail::SubAndId(_), [sub, high, low, ..]) => {
                fields.push(Field::new("sub_function", *sub));
                fields.push(Field::new("identifier", number(&[*high, *low])));
            }
            (Detail::Id(len), data) if data.len() >= len => {
                fields.push(Field::new("identifier", number(&data[..len])));
            }
            _ => {}
        }
        fields
    }
}

/// Decodes UDS between others. An [`IsoTpDecoder`](canbus_isotp::IsoTpDecoder) takes it with
/// [`carrying`](canbus_isotp::IsoTpDecoder::carrying).
///
/// It only sees single messages. So it doesn't know which identifiers an answer has besides the
/// first one, whose length only the manufacturer knows.
///
/// ```
/// use canbus_core::{DataFrame, Decoder as _, Message, Timestamp, id};
/// use canbus_isotp::IsoTpDecoder;
/// use canbus_uds::UdsDecoder;
///
/// let mut decoder = IsoTpDecoder::new().carrying(UdsDecoder::new());
/// let frame = DataFrame::new(id::standard(0x7E0)?, &[0x03, 0x22, 0xF1, 0x90])?;
/// let info = decoder.feed(&Message::new(frame.into(), Timestamp::ZERO)).unwrap();
/// assert_eq!(
///     info.to_string(),
///     "ISO-TP SF (3 B): 22 F1 90 | UDS ReadDataByIdentifier F190"
/// );
/// # Ok::<(), canbus_core::FrameError>(())
/// ```
#[derive(Debug, Clone, Copy, Default)]
pub struct UdsDecoder;

impl UdsDecoder {
    /// Decodes all services that [`Service`] has a name for.
    pub const fn new() -> Self {
        Self
    }
}

const NAMES: Names = Names {
    service: |service| Service(service).name(),
    code: |code| Nrc(code).name(),
    detail: |service| match Service(service) {
        Service::SESSION_CONTROL => Detail::Sub(|sub| Session(sub).name()),
        Service::ECU_RESET => Detail::Sub(|sub| Reset(sub).name()),
        Service::ROUTINE_CONTROL => Detail::SubAndId(|sub| RoutineControl(sub).name()),
        Service::READ_DATA | Service::READ_SCALING | Service::WRITE_DATA | Service::IO_CONTROL => {
            Detail::Id(2)
        }
        service if service.has_sub_function() => Detail::Sub(|_| None),
        _ => Detail::None,
    },
};

impl PayloadDecoder for UdsDecoder {
    fn name(&self) -> &'static str {
        "UDS"
    }

    fn decode(&mut self, payload: &[u8]) -> Option<Info> {
        let text = ServiceText::parse(NAMES, payload)?;
        // Of requests, the form is known.
        let confidence = if text.is_request() && Request::decode(payload).is_err() {
            Confidence::Low
        } else {
            Confidence::Medium
        };
        Some(Info::new("UDS", confidence, text))
    }
}

#[cfg(test)]
mod tests {
    use alloc::string::ToString as _;

    use super::*;

    #[test]
    fn texts() {
        for (message, expected) in [
            (&[0x22, 0xF1, 0x90][..], "ReadDataByIdentifier F190"),
            (
                &[0x62, 0xF1, 0x90, 0x57, 0x56],
                "ReadDataByIdentifier answer F190: 57 56",
            ),
            (
                &[0x7F, 0x22, 0x31],
                "ReadDataByIdentifier refused: requestOutOfRange",
            ),
            (&[0x7F, 0x22, 0x01], "ReadDataByIdentifier refused: code 01"),
            (&[0x10, 0x83], "DiagnosticSessionControl extended session"),
            (&[0x31, 1, 0xFF, 0], "RoutineControl start FF00"),
            (&[0x27, 1], "SecurityAccess 01"),
            (&[0x3E, 0x80], "TesterPresent 00"),
            (&[0x54], "ClearDiagnosticInformation answer"),
            (&[0xC5, 2], "ControlDTCSetting answer 02"),
        ] {
            let info = UdsDecoder::new().decode(message).unwrap();
            assert_eq!(info.description().to_string(), expected);
            assert_eq!(info.confidence, Confidence::Medium);
        }
        for unknown in [&[][..], &[0x01, 0x0C], &[0x7F, 0x22], &[0x7F, 0x62, 0x31]] {
            assert!(
                UdsDecoder::new().decode(unknown).is_none(),
                "{unknown:02X?}"
            );
        }
        // Not a request that anybody sends
        let info = UdsDecoder::new().decode(&[0x22, 0xF1]).unwrap();
        assert_eq!(info.confidence, Confidence::Low);
        let long = [&[0x36, 1][..], &[0; 40]].concat();
        assert!(
            UdsDecoder::new()
                .decode(&long)
                .unwrap()
                .to_string()
                .ends_with("00 …")
        );
    }

    #[test]
    fn fields() {
        let info = UdsDecoder::new().decode(&[0x71, 1, 0x02, 0x03, 9]).unwrap();
        assert_eq!(info.field("type"), Some("answer".into()));
        assert_eq!(info.field("service"), Some(0x31_u8.into()));
        assert_eq!(info.field("sub_function"), Some(1_u8.into()));
        assert_eq!(info.field("identifier"), Some(0x0203_u16.into()));
        let info = UdsDecoder::new().decode(&[0x7F, 0x31, 0x22]).unwrap();
        assert_eq!(info.field("code"), Some(0x22_u8.into()));
    }
}
