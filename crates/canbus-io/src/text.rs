//! What the text formats have in common.

use std::borrow::Cow;

use canbus_core::lin::LinMessage;
use canbus_core::{Direction, Error, Frame, Id, IdExt as _, Message, id};

use crate::Entry;

/// Why a line gave no message.
#[derive(Debug)]
pub(crate) enum LineError {
    /// It is malformed. Reading goes on after it.
    Skip(Cow<'static, str>),
    /// The rest of the file can't be read either.
    Fatal(Error),
}

impl From<&'static str> for LineError {
    fn from(why: &'static str) -> Self {
        Self::Skip(why.into())
    }
}

impl From<canbus_core::FrameError> for LineError {
    fn from(e: canbus_core::FrameError) -> Self {
        Self::Skip(e.to_string().into())
    }
}

/// What a line holds. `None` for lines that are no messages, such as comments.
pub(crate) type Line = Result<Option<Entry>, LineError>;

pub(crate) const NO_LIN: &str = "only ASC, BLF, MF4, pcap and pcapng files hold LIN messages";

/// Reads one format, line by line.
pub(crate) trait Decoder: Send {
    /// Reads a line, which has no line break and no spaces around it, and is not empty.
    fn line(&mut self, line: &str) -> Line;

    /// When the recording started, in nanoseconds since the Unix epoch. 0 if the lines so
    /// far don't tell.
    fn start(&self) -> u64 {
        0
    }

    /// Whether lines can be passed over once the first message was read, as the meaning of a
    /// line doesn't depend on those between them.
    fn can_jump(&self) -> bool {
        false
    }
}

/// Writes one format.
pub(crate) trait Encoder: Send {
    /// Adds a message, unless the format can't hold it: then the error says why.
    fn message(&mut self, out: &mut String, msg: &Message) -> Result<(), &'static str>;

    /// The same for a LIN message.
    fn lin_message(&mut self, out: &mut String, msg: &LinMessage) -> Result<(), &'static str> {
        let _ = (out, msg);
        Err(NO_LIN)
    }

    /// Adds text that is no message.
    fn event(&mut self, out: &mut String, time: u64, text: &str) -> Result<(), &'static str> {
        let _ = (out, time, text);
        Err("only ASC and BLF files hold events")
    }

    /// Adds what comes before the first message.
    fn header(&mut self, out: &mut String, start: Option<u64>) {
        let _ = (out, start);
    }

    /// Adds what comes after the last message.
    fn footer(&mut self, out: &mut String) {
        let _ = out;
    }
}

/// A decimal number of seconds in nanoseconds. Further digits are cut off.
pub(crate) fn seconds(text: &str) -> Option<u64> {
    let (whole, fraction) = text.split_once('.').unwrap_or((text, ""));
    let digits = |s: &str| s.bytes().all(|b| b.is_ascii_digit());
    if !matches!(text, "" | ".") && digits(whole) && digits(fraction) {
        let whole: u64 = if whole.is_empty() {
            0
        } else {
            whole.parse().ok()?
        };
        let nanos = fraction
            .bytes()
            .chain(std::iter::repeat(b'0'))
            .take(9)
            .fold(0, |n, b| n * 10 + u64::from(b - b'0'));
        return whole.checked_mul(1_000_000_000)?.checked_add(nanos);
    }
    // Such as 5e-05, which Python writes.
    if !text.starts_with(|c: char| c.is_ascii_digit()) {
        return None;
    }
    let value: f64 = text.parse().ok()?;
    let nanos = value * 1e9;
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)] // checked
    (0.0..1e19).contains(&nanos).then_some(nanos as u64)
}

/// The nearest whole microsecond.
pub(crate) fn micros(nanos: u64) -> u64 {
    nanos.saturating_add(500) / 1000
}

pub(crate) fn number(text: &str, base: u32) -> Option<u32> {
    // `from_str_radix` also takes a sign.
    let valid = text.bytes().all(|b| b.is_ascii_alphanumeric());
    valid.then(|| u32::from_str_radix(text, base).ok())?
}

pub(crate) fn make_id(raw: u32, extended: bool) -> Result<Id, LineError> {
    Ok(if extended {
        id::extended(raw)?
    } else {
        id::standard(u16::try_from(raw).unwrap_or(u16::MAX))?
    })
}

/// The first `len` of some data bytes, each written as a number.
pub(crate) fn data(tokens: &[&str], len: usize, base: u32) -> Result<Vec<u8>, LineError> {
    let tokens = tokens.get(..len).ok_or("there is less data than it says")?;
    let byte = |t: &&str| number(t, base).and_then(|n| u8::try_from(n).ok());
    let bytes: Option<Vec<u8>> = tokens.iter().map(byte).collect();
    bytes.ok_or_else(|| "a data byte is malformed".into())
}

/// Bytes as hex pairs with something between them.
pub(crate) fn hex(data: &[u8], separator: &str) -> String {
    let pairs: Vec<String> = data.iter().map(|b| format!("{b:02X}")).collect();
    pairs.join(separator)
}

pub(crate) fn raw_id(frame: &Frame) -> (u32, bool) {
    frame
        .id()
        .map_or((0, false), |id| (id.as_raw(), id.is_extended()))
}

pub(crate) fn direction(direction: Direction) -> &'static str {
    match direction {
        Direction::Rx => "Rx",
        Direction::Tx => "Tx",
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn numbers_of_seconds() {
        assert_eq!(
            seconds("1436509052.249713"),
            Some(1_436_509_052_249_713_000)
        );
        assert_eq!(seconds("0.1234567899"), Some(123_456_789));
        assert_eq!(seconds("7"), Some(7_000_000_000));
        assert_eq!(seconds("5e-05"), Some(50_000));
        for bad in ["", ".", "x", "-1.0", "+1.0", "1.-5", "nan", "inf", "1e300"] {
            assert_eq!(seconds(bad), None, "{bad}");
        }
        assert_eq!(seconds("99999999999999999999"), None);
    }

    #[test]
    fn numbers() {
        assert_eq!(number("1F", 16), Some(31));
        assert_eq!(number("31", 10), Some(31));
        assert_eq!(number("+1", 16), None);
        assert_eq!(number("", 16), None);
        assert_eq!(number("1F", 10), None);
    }
}
