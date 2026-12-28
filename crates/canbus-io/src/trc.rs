//! PEAK's trace files. Versions differ in their columns; 2.x files list theirs.

use std::fmt::Write as _;

use canbus_core::{
    Channel, DataFrame, Direction, Error, ErrorKind, FdFrame, Frame, Message, RemoteFrame,
    Timestamp, TimestampSource, frame::dlc_to_len,
};
use chrono::{DateTime, Utc};

use crate::WriteOptions;
use crate::text::{
    Decoder, Encoder, Line, LineError, data, direction, hex, make_id, micros, number, raw_id,
    seconds,
};

const MICROS_PER_DAY: u64 = 86_400_000_000;
/// 1 January 1970, in days since 30 December 1899, from which these files count.
const UNIX_EPOCH: u32 = 25_569;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Version {
    V1_0,
    V1_1,
    V1_3,
    V2,
}

pub(crate) struct Reader {
    version: Version,
    /// In nanoseconds since the Unix epoch.
    start: u64,
    /// The letters of the columns in a 2.x file.
    columns: Vec<String>,
}

impl Default for Reader {
    fn default() -> Self {
        Self {
            // The only one that doesn't say its version.
            version: Version::V1_0,
            start: 0,
            columns: Vec::new(),
        }
    }
}

fn fatal(kind: ErrorKind, message: String) -> LineError {
    LineError::Fatal(Error::new(kind, message))
}

impl Decoder for Reader {
    fn line(&mut self, line: &str) -> Line {
        if let Some(comment) = line.strip_prefix(';') {
            return self.comment(comment).map(|()| None);
        }
        let tokens: Vec<&str> = line.split_whitespace().collect();
        match self.version {
            Version::V1_0 => self.message_v1(&tokens, 2, None, None),
            Version::V1_1 => self.message_v1(&tokens, 3, None, Some(2)),
            Version::V1_3 => self.message_v1(&tokens, 4, Some(2), Some(3)),
            Version::V2 => self.message_v2(&tokens),
        }
    }

    fn start(&self) -> u64 {
        self.start
    }
}

impl Reader {
    fn comment(&mut self, comment: &str) -> Result<(), LineError> {
        let Some((key, value)) = comment.split_once('=') else {
            return Ok(());
        };
        let value = value.trim();
        match key.trim() {
            "$FILEVERSION" => {
                self.version = match value {
                    "1.0" => Version::V1_0,
                    "1.1" => Version::V1_1,
                    "1.3" => Version::V1_3,
                    "2.0" | "2.1" => Version::V2,
                    _ => {
                        return Err(fatal(
                            ErrorKind::Unsupported,
                            format!("TRC version {value} can't be read"),
                        ));
                    }
                };
            }
            "$STARTTIME" => {
                self.start = parse_days(value).ok_or("its start time is malformed")?;
            }
            "$COLUMNS" => self.columns = value.split(',').map(|c| c.trim().to_owned()).collect(),
            _ => {}
        }
        Ok(())
    }

    /// A time in milliseconds since the start.
    fn time(&self, text: &str) -> Result<Timestamp, LineError> {
        let time = millis(text).ok_or("its time is malformed")?;
        let time = self.start.saturating_add(time);
        Ok(Timestamp::from_nanos(time, TimestampSource::Unknown))
    }

    /// `number) time [bus] [direction] id [reserved] dlc data`, with the columns given.
    fn message_v1(
        &self,
        tokens: &[&str],
        id: usize,
        bus: Option<usize>,
        direction: Option<usize>,
    ) -> Line {
        let get = |i: usize| tokens.get(i).copied().ok_or("it is too short");
        let direction = match direction.map(get).transpose()? {
            None => Direction::Rx,
            Some(text) => match parse_direction(text) {
                Some(direction) => direction,
                // Warnings, errors and events.
                None => return Ok(None),
            },
        };
        // 1.3 has a reserved column after the identifier.
        let dlc = if bus.is_some() { id + 2 } else { id + 1 };
        let id = get(id)?;
        if id == "FFFFFFFF" {
            // The state of the bus.
            return Ok(None);
        }
        let rest = tokens.get(dlc + 1..).unwrap_or_default();
        let len = parse_dlc(get(dlc)?)?.min(8);
        let id = parse_id(id)?;
        let frame = if rest.first() == Some(&"RTR") {
            RemoteFrame::new(id, len)?.into()
        } else {
            DataFrame::new(id, &data(rest, len.into(), 16)?)?.into()
        };
        let msg = Message::new(frame, self.time(get(1)?)?).with_direction(direction);
        let bus = bus.map(get).transpose()?;
        Ok(Some(with_bus(msg, bus)?))
    }

    fn message_v2(&self, tokens: &[&str]) -> Line {
        if self.columns.is_empty() {
            return Err(fatal(
                ErrorKind::InvalidInput,
                "it doesn't say its columns, as TRC files of version 2 must".to_owned(),
            ));
        }
        let position = |letter: &str| self.columns.iter().position(|c| c == letter);
        let get = |letter: &str| position(letter).and_then(|i| tokens.get(i).copied());
        let need = |letter: &str| get(letter).ok_or("it lacks a column");

        let kind = need("T")?;
        if !matches!(kind, "DT" | "FD" | "FB" | "FE" | "BI" | "RR") {
            // Errors, states and events.
            return Ok(None);
        }
        let id = parse_id(need("I")?)?;
        // Either the length or the DLC.
        let (dlc, len) = if let Some(len) = get("l") {
            let len = number(len, 10).ok_or("its length is malformed")?;
            (u8::try_from(len).unwrap_or(u8::MAX), len as usize)
        } else {
            let dlc = parse_dlc(need("L")?)?;
            (dlc, dlc_to_len(dlc).unwrap_or(0))
        };
        let bytes = position("D").and_then(|i| tokens.get(i..));
        let bytes = bytes.unwrap_or_default();
        let frame = match kind {
            "RR" => RemoteFrame::new(id, dlc.min(8))?.into(),
            "DT" => DataFrame::new(id, &data(bytes, len.min(8), 16)?)?.into(),
            _ => FdFrame::new(id, &data(bytes, len, 16)?)?
                .with_brs(matches!(kind, "FB" | "FE"))
                .with_esi(matches!(kind, "FE" | "BI"))
                .into(),
        };
        let direction = get("d").and_then(parse_direction).unwrap_or_default();
        let msg = Message::new(frame, self.time(need("O")?)?).with_direction(direction);
        Ok(Some(with_bus(msg, get("B"))?))
    }
}

/// A decimal number of milliseconds in nanoseconds.
fn millis(text: &str) -> Option<u64> {
    // Without its last three digits, the whole part is in seconds.
    let (whole, fraction) = text.split_once('.').unwrap_or((text, ""));
    match whole.len().checked_sub(3) {
        Some(end) if whole.is_ascii() => {
            seconds(&format!("{}.{}{fraction}", &whole[..end], &whole[end..]))
        }
        // Read as seconds, it is 1000 times too much.
        _ => Some(seconds(text)? / 1000),
    }
}

/// Buses count from 1. Files without them have one.
fn with_bus(mut msg: Message, bus: Option<&str>) -> Result<Message, LineError> {
    let bus = number(bus.unwrap_or("1"), 10).ok_or("its bus is malformed")?;
    msg.channel = bus.checked_sub(1).map(Channel::Index);
    Ok(msg)
}

fn parse_direction(text: &str) -> Option<Direction> {
    match text {
        "Rx" => Some(Direction::Rx),
        "Tx" => Some(Direction::Tx),
        _ => None,
    }
}

fn parse_id(text: &str) -> Result<canbus_core::Id, LineError> {
    let raw = number(text, 16).ok_or("its identifier is malformed")?;
    make_id(raw, text.len() > 4)
}

fn parse_dlc(text: &str) -> Result<u8, LineError> {
    number(text, 10)
        .and_then(|n| u8::try_from(n).ok())
        .filter(|&n| n < 16)
        .ok_or_else(|| "its DLC is malformed".into())
}

/// Days since 30 December 1899 as nanoseconds since the Unix epoch, to the microsecond:
/// the number is hardly more precise.
#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    clippy::cast_precision_loss
)]
fn parse_days(text: &str) -> Option<u64> {
    let days: f64 = text.parse().ok()?;
    let days = days - f64::from(UNIX_EPOCH);
    if !(0.0..100_000.0).contains(&days) {
        return None;
    }
    let micros = (days.fract() * MICROS_PER_DAY as f64).round() as u64;
    (days as u64 * MICROS_PER_DAY + micros).checked_mul(1000)
}

#[allow(clippy::cast_precision_loss)]
fn format_days(micros: u64) -> String {
    let fraction = (micros % MICROS_PER_DAY) as f64 / MICROS_PER_DAY as f64;
    let days = (micros / MICROS_PER_DAY) as f64 + f64::from(UNIX_EPOCH) + fraction;
    // As few digits as tell this number from others.
    days.to_string()
}

pub(crate) struct Writer {
    options: WriteOptions,
    /// In microseconds since the Unix epoch.
    start: u64,
    messages: u64,
}

impl Writer {
    pub(crate) fn new(options: WriteOptions) -> Self {
        Self {
            options,
            start: 0,
            messages: 0,
        }
    }
}

impl Encoder for Writer {
    fn header(&mut self, out: &mut String, start: Option<u64>) {
        const LINE: &str =
            "-------------------------------------------------------------------------------";
        self.start = micros(start.unwrap_or_else(|| Timestamp::now().as_nanos()));
        let start = i64::try_from(self.start)
            .ok()
            .and_then(DateTime::<Utc>::from_timestamp_micros)
            .unwrap_or_default();
        for line in [
            "$FILEVERSION=2.1",
            &format!("$STARTTIME={}", format_days(self.start)),
            "$COLUMNS=N,O,T,B,I,d,R,L,D",
            "",
            &format!("   Start time: {}", start.format("%Y-%m-%d %H:%M:%S%.6f")),
            "   Generated by rust-can",
            LINE,
            "   Bus   Name            Connection               Protocol",
            "   N/A   N/A             N/A                      N/A",
            LINE,
            "   Message   Time    Type    ID     Rx/Tx",
            "   Number    Offset  |  Bus  [hex]  |  Reserved",
            "   |         [ms]    |  |    |      |  |  Data Length Code",
            "   |         |       |  |    |      |  |  |    Data [hex] ...",
            "   |         |       |  |    |      |  |  |    |",
            "---+-- ------+------ +- +- --+----- +- +- +--- +- -- -- -- -- -- -- --",
        ] {
            let _ = write!(out, ";{line}\r\n");
        }
    }

    fn message(&mut self, out: &mut String, msg: &Message) -> Result<(), &'static str> {
        let kind = match &msg.frame {
            Frame::Data(_) => "DT",
            Frame::Remote(_) => "RR",
            Frame::Fd(f) => match (f.brs(), f.esi()) {
                (false, false) => "FD",
                (true, false) => "FB",
                (true, true) => "FE",
                (false, true) => "BI",
            },
            Frame::Error(_) => return Err("error frames in TRC files are not supported"),
            _ => return Err("TRC files can't hold CAN XL frames"),
        };
        self.messages += 1;
        // Clocks of several buses may disagree a little about which was first.
        let time = micros(msg.timestamp.as_nanos()).saturating_sub(self.start);
        let (raw, extended) = raw_id(&msg.frame);
        let id = if extended {
            format!("{raw:08X}")
        } else {
            format!("{raw:04X}")
        };
        let line = format!(
            "{:>7} {:>13} {kind} {:>2} {id:>8} {} -  {:<4} {}",
            self.messages,
            format!("{}.{:03}", time / 1000, time % 1000),
            self.options.number(msg.channel.as_ref()),
            direction(msg),
            msg.frame.dlc().unwrap_or(0),
            hex(msg.frame.data(), " "),
        );
        out.push_str(line.trim_end());
        out.push_str("\r\n");
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn milliseconds() {
        for (text, nanos) in [
            ("0.1", 100_000),
            ("12.5", 12_500_000),
            ("1000", 1_000_000_000),
            ("17535.4", 17_535_400_000),
            ("1059.900123", 1_059_900_123),
            // Longer than nanoseconds of seconds could count.
            ("1483389946196.9", 1_483_389_946_196_900_000),
        ] {
            assert_eq!(millis(text), Some(nanos), "{text}");
        }
        for text in ["", ".", "x", "12a4.5", "-1234.5", "1.2.3", "ä123"] {
            assert_eq!(millis(text), None, "{text}");
        }
    }

    #[test]
    fn start_times_keep_their_microseconds() {
        // 1 January 2000 is day 36526.
        assert_eq!(parse_days("36526.5"), Some(946_728_000_000_000_000));
        for n in 0..10_000u64 {
            let micros = 1_790_000_000_000_000 + n * 12_345_678_901;
            assert_eq!(parse_days(&format_days(micros)), Some(micros * 1000));
        }
        for bad in ["", "x", "nan", "-1", "1", "1e99"] {
            assert_eq!(parse_days(bad), None, "{bad}");
        }
    }
}
