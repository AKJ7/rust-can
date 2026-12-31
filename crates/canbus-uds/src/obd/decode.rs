//! [`ObdDecoder`]: OBD-II between others.

use alloc::string::String;
use alloc::vec::Vec;
use core::fmt;

use canbus_core::decoder::{
    Confidence, Description, Field, FieldValue, Info, PayloadDecoder, Preview,
};

use super::{Pid, Quantity, SaeCode, Status, Value};
use crate::service::Nrc;

/// Decodes OBD-II between others, as in cars before J1979-2: requests, values, fault codes and
/// the vehicle's number. An [`IsoTpDecoder`](canbus_isotp::IsoTpDecoder) takes it with
/// [`carrying`](canbus_isotp::IsoTpDecoder::carrying).
///
/// An answer with several parameters is only decoded up to the first one, as their lengths
/// aren't in it.
///
/// ```
/// use canbus_core::decoder::PayloadDecoder as _;
/// use canbus_uds::obd::ObdDecoder;
///
/// let info = ObdDecoder::new().decode(&[0x41, 0x0C, 0x27, 0x10]).unwrap();
/// assert_eq!(info.to_string(), "OBD-II current values: Engine speed: 2500 /min");
/// ```
#[derive(Debug, Clone, Copy, Default)]
pub struct ObdDecoder;

impl ObdDecoder {
    /// Decodes the services 1 to 10.
    pub const fn new() -> Self {
        Self
    }
}

fn service_name(service: u8) -> Option<&'static str> {
    Some(match service {
        0x01 => "current values",
        0x02 => "freeze frame",
        0x03 => "stored fault codes",
        0x04 => "clear fault codes",
        0x05 => "oxygen sensor tests",
        0x06 => "tests",
        0x07 => "pending fault codes",
        0x08 => "control",
        0x09 => "vehicle information",
        0x0A => "permanent fault codes",
        _ => return None,
    })
}

fn information_name(number: u8) -> Option<&'static str> {
    Some(match number {
        0x02 => "vehicle's number",
        0x04 => "calibrations",
        0x06 => "calibration checksums",
        0x0A => "name of the control unit",
        _ => return None,
    })
}

impl PayloadDecoder for ObdDecoder {
    fn name(&self) -> &'static str {
        "OBD-II"
    }

    fn decode(&mut self, payload: &[u8]) -> Option<Info> {
        let (&first, data) = payload.split_first()?;
        let (service, content) = match first {
            0x7F => {
                let &[service, code] = data else {
                    return None;
                };
                (service, Content::Refused(Nrc(code)))
            }
            0x41..=0x4A => (first - 0x40, Content::answer(first - 0x40, data)),
            _ => (first, Content::request(first, data)?),
        };
        service_name(service)?;
        let text = Text { service, content };
        Some(Info::new("OBD-II", Confidence::Medium, text))
    }
}

#[derive(Debug)]
struct Text {
    service: u8,
    content: Content,
}

#[derive(Debug)]
enum Content {
    /// For parameters, or without any.
    Request(Vec<Pid>),
    /// For something else by its number.
    RequestOther(Preview),
    Refused(Nrc),
    Values(Pid, Vec<Value>, Preview),
    Status(Status),
    Codes(Vec<SaeCode>),
    Text(u8, String),
    Other(Preview),
}

impl Content {
    /// `None` if it is too long, or has data where there is none.
    fn request(service: u8, data: &[u8]) -> Option<Self> {
        Some(match (service, data) {
            (0x01, [_, ..]) if data.len() <= 6 => {
                Self::Request(data.iter().copied().map(Pid).collect())
            }
            // Each with the number of the frame
            (0x02, [_, ..]) if data.len() <= 6 => {
                Self::Request(data.iter().step_by(2).copied().map(Pid).collect())
            }
            (0x03 | 0x04 | 0x07 | 0x0A, []) => Self::Request(Vec::new()),
            (0x05 | 0x06 | 0x08 | 0x09, [_, ..]) if data.len() <= 6 => {
                Self::RequestOther(Preview::new(data))
            }
            _ => return None,
        })
    }

    fn answer(service: u8, data: &[u8]) -> Self {
        match (service, data) {
            (0x01, [pid @ (0x01 | 0x41), data @ ..]) => match Status::from_data(data) {
                Some(status) => Self::Status(status),
                None => Self::Values(Pid(*pid), Vec::new(), Preview::new(data)),
            },
            (0x01, [pid, data @ ..]) | (0x02, [pid, _, data @ ..]) => {
                let pid = Pid(*pid);
                Self::Values(pid, pid.values(data), Preview::new(data))
            }
            (0x03 | 0x07 | 0x0A, data) => {
                // On CAN, there is their number first. Before, there always are three.
                let codes = if data.len() % 2 == 1 {
                    &data[1..]
                } else {
                    data
                };
                let codes = codes.chunks_exact(2).filter(|c| *c != [0, 0]);
                let codes = codes.map(|c| SaeCode(u16::from_be_bytes([c[0], c[1]])));
                Self::Codes(codes.collect())
            }
            (0x09, [number @ (0x02 | 0x04 | 0x0A), _, data @ ..]) if data.len() > 4 => {
                let text = data.iter().filter(|c| c.is_ascii_graphic() || **c == b' ');
                Self::Text(*number, text.copied().map(char::from).collect())
            }
            _ => Self::Other(Preview::new(data)),
        }
    }
}

impl fmt::Display for Text {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(service_name(self.service).unwrap_or_default())?;
        let comma = |index| if index == 0 { "" } else { ", " };
        match &self.content {
            Content::Request(pids) => {
                f.write_str("?")?;
                for (index, pid) in pids.iter().enumerate() {
                    write!(f, "{} {pid}", if index == 0 { "" } else { "," })?;
                }
                Ok(())
            }
            Content::RequestOther(data) => match data.as_bytes() {
                [number] if self.service == 9 && information_name(*number).is_some() => {
                    write!(f, "? {}", information_name(*number).unwrap_or_default())
                }
                _ => write!(f, "? {data}"),
            },
            Content::Refused(code) => write!(f, " refused: {code}"),
            Content::Values(pid, values, data) if values.is_empty() => {
                write!(f, ": {pid}: {data}")
            }
            Content::Values(_, values, _) => {
                f.write_str(": ")?;
                for (index, value) in values.iter().enumerate() {
                    write!(f, "{}{value}", comma(index))?;
                }
                Ok(())
            }
            Content::Status(status) => {
                let lamp = if status.warning_lamp { "on" } else { "off" };
                write!(f, ": warning lamp {lamp}, {} fault codes", status.codes)
            }
            Content::Codes(codes) if codes.is_empty() => f.write_str(": none"),
            Content::Codes(codes) => {
                f.write_str(": ")?;
                for (index, code) in codes.iter().enumerate() {
                    write!(f, "{}{code}", comma(index))?;
                }
                Ok(())
            }
            Content::Text(number, text) => {
                let name = information_name(*number).unwrap_or_default();
                write!(f, ": {name}: {text}")
            }
            Content::Other(data) if data.is_empty() => f.write_str(" answer"),
            Content::Other(data) => write!(f, ": {data}"),
        }
    }
}

impl Description for Text {
    fn fields(&self) -> Vec<Field> {
        let kind = match &self.content {
            Content::Request(_) | Content::RequestOther(_) => "request",
            Content::Refused(_) => "refusal",
            _ => "answer",
        };
        let mut fields = Vec::from([
            Field::new("type", kind),
            Field::new("service", self.service),
        ]);
        match &self.content {
            Content::Request(pids) => {
                fields.extend(pids.iter().map(|pid| Field::new("pid", pid.0)));
            }
            Content::Refused(code) => fields.push(Field::new("code", code.0)),
            Content::Values(pid, values, _) => {
                fields.push(Field::new("pid", pid.0));
                fields.extend(values.iter().map(|value| {
                    let quantity: FieldValue = match value.quantity {
                        Quantity::Number(number, _) => number.into(),
                        Quantity::State(state) => state.into(),
                        Quantity::Code(code) => alloc::format!("{code}").into(),
                    };
                    Field::new(value.name, quantity)
                }));
            }
            Content::Status(status) => {
                fields.push(Field::new("warning_lamp", status.warning_lamp));
                fields.push(Field::new("codes", status.codes));
            }
            Content::Codes(codes) => {
                let codes = codes.iter().map(|code| alloc::format!("{code}"));
                fields.extend(codes.map(|code| Field::new("fault_code", code)));
            }
            Content::Text(_, text) => fields.push(Field::new("text", text.as_str())),
            Content::RequestOther(_) | Content::Other(_) => {}
        }
        fields
    }
}

#[cfg(test)]
mod tests {
    use alloc::string::ToString as _;

    use super::*;

    #[test]
    fn texts() {
        for (message, expected) in [
            (
                &[0x01, 0x0C, 0x05][..],
                "current values? Engine speed, Coolant temperature",
            ),
            (&[0x03], "stored fault codes?"),
            (&[0x09, 0x02], "vehicle information? vehicle's number"),
            (
                &[0x41, 0x05, 0x7B],
                "current values: Coolant temperature: 83 °C",
            ),
            (
                &[0x41, 0x00, 1, 2, 3, 4],
                "current values: PID 00: 01 02 03 04",
            ),
            (
                &[0x41, 0x01, 0x82, 7, 0xFF, 0],
                "current values: warning lamp on, 2 fault codes",
            ),
            (&[0x43, 1, 0x04, 0x20], "stored fault codes: P0420"),
            (&[0x43, 0x04, 0x20, 0, 0, 0, 0], "stored fault codes: P0420"),
            (&[0x47, 0], "pending fault codes: none"),
            (&[0x44], "clear fault codes answer"),
            (
                &[0x49, 2, 1, b'W', b'V', b'W', b'Z', b'Z'],
                "vehicle information: vehicle's number: WVWZZ",
            ),
            (
                &[0x7F, 0x01, 0x12],
                "current values refused: subFunctionNotSupported",
            ),
        ] {
            let info = ObdDecoder::new().decode(message).unwrap();
            assert_eq!(info.description().to_string(), expected);
        }
        for unknown in [
            &[][..],
            &[0x03, 1],
            &[0x01],
            &[0x22, 0xF1, 0x90],
            &[0x7F, 0x22, 0x11],
        ] {
            assert!(
                ObdDecoder::new().decode(unknown).is_none(),
                "{unknown:02X?}"
            );
        }
    }
}
