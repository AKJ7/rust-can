//! PEAK's trace files, as its document "PEAK CAN TRC File Format" describes them. Versions
//! differ in their columns; files from 2.0 on list theirs.

use std::fmt::{self, Write as _};
use std::str::FromStr;

use canbus_core::{
    Channel, DataFrame, Direction, Error, ErrorKind, FdFrame, Frame, Message, RemoteFrame,
    Timestamp, TimestampSource, XlFrame, frame::dlc_to_len,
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

/// A version of PEAK's TRC files.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
#[non_exhaustive]
pub enum TrcVersion {
    /// 1.0: classic CAN, times in milliseconds, and no direction, channel or date.
    V1_0,
    /// 1.1: adds the direction and the start time. Times have tenths of milliseconds.
    V1_1,
    /// 1.2: adds the channel, and microseconds.
    V1_2,
    /// 1.3: like 1.2 for CAN.
    V1_3,
    /// 2.0: adds CAN FD, but has no channel.
    V2_0,
    /// 2.1: has the channel again.
    #[default]
    V2_1,
    /// 3.0: adds CAN XL.
    V3_0,
}

impl TrcVersion {
    const ALL: [Self; 7] = [
        Self::V1_0,
        Self::V1_1,
        Self::V1_2,
        Self::V1_3,
        Self::V2_0,
        Self::V2_1,
        Self::V3_0,
    ];

    fn name(self) -> &'static str {
        match self {
            Self::V1_0 => "1.0",
            Self::V1_1 => "1.1",
            Self::V1_2 => "1.2",
            Self::V1_3 => "1.3",
            Self::V2_0 => "2.0",
            Self::V2_1 => "2.1",
            Self::V3_0 => "3.0",
        }
    }
}

impl fmt::Display for TrcVersion {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.name())
    }
}

impl FromStr for TrcVersion {
    type Err = Error;

    /// Reads `2.1`, say.
    fn from_str(text: &str) -> Result<Self, Error> {
        let version = Self::ALL.into_iter().find(|v| v.name() == text);
        version.ok_or_else(|| {
            Error::new(
                ErrorKind::InvalidInput,
                format!("there is no TRC version {text}, only 1.0 to 1.3, 2.0, 2.1 and 3.0"),
            )
        })
    }
}

pub(crate) struct Reader {
    version: TrcVersion,
    /// In nanoseconds since the Unix epoch.
    start: u64,
    /// The letters of the columns in a file from 2.0 on.
    columns: Vec<String>,
}

impl Default for Reader {
    fn default() -> Self {
        Self {
            // The only one that doesn't say its version.
            version: TrcVersion::V1_0,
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
            TrcVersion::V1_0 => self.message_v1(&tokens, 2, None, None),
            TrcVersion::V1_1 => self.message_v1(&tokens, 3, None, Some(2)),
            TrcVersion::V1_2 | TrcVersion::V1_3 => self.message_v1(&tokens, 4, Some(2), Some(3)),
            TrcVersion::V2_0 | TrcVersion::V2_1 | TrcVersion::V3_0 => self.message_v2(&tokens),
        }
    }

    fn can_jump(&self) -> bool {
        true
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
                self.version = value.parse().map_err(|_| {
                    fatal(
                        ErrorKind::Unsupported,
                        format!("TRC version {value} can't be read"),
                    )
                })?;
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
        let reserved = self.version == TrcVersion::V1_3;
        let dlc = if reserved { id + 2 } else { id + 1 };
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
        Ok(Some(with_bus(msg, bus)?.into()))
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
        if !matches!(kind, "DT" | "FD" | "FB" | "FE" | "BI" | "RR" | "XL") {
            // Errors, states and events.
            return Ok(None);
        }
        let direction = get("d").and_then(parse_direction).unwrap_or_default();
        if kind == "XL" {
            let frame = self.xl_frame(tokens)?;
            let msg = Message::new(frame.into(), self.time(need("O")?)?).with_direction(direction);
            return Ok(Some(with_bus(msg, get("B"))?.into()));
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
                .with_brs(matches!(kind, "FB" | "BI"))
                .with_esi(matches!(kind, "FE" | "BI"))
                .into(),
        };
        let msg = Message::new(frame, self.time(need("O")?)?).with_direction(direction);
        Ok(Some(with_bus(msg, get("B"))?.into()))
    }
}

impl Reader {
    /// Columns for what the frame has besides its data can be left out, or be `-`.
    fn xl_frame(&self, tokens: &[&str]) -> Result<XlFrame, LineError> {
        let position = |letter: &str| self.columns.iter().position(|c| c == letter);
        let get = |letter: &str| position(letter).and_then(|i| tokens.get(i).copied());
        let field = |letter: &str| match get(letter) {
            None | Some("-") => Ok(0),
            Some(text) => number(text, 16).ok_or("a field of CAN XL is malformed"),
        };
        let byte = |letter: &str| {
            field(letter)
                .and_then(|n| u8::try_from(n).map_err(|_| "a field of CAN XL is malformed"))
        };
        let len = |text: &str| number(text, 10).ok_or("its length is malformed");
        let len = match (get("l"), get("L")) {
            (Some(text), _) => len(text)?,
            // The DLC of CAN XL is one less than the length.
            (None, Some(text)) => len(text)?.saturating_add(1),
            (None, None) => return Err("it lacks a column".into()),
        };
        let bytes = position("D").and_then(|i| tokens.get(i..));
        let bytes = data(bytes.unwrap_or_default(), len as usize, 16)?;
        let priority = u16::try_from(field("I")?).unwrap_or(u16::MAX);
        Ok(XlFrame::new(priority, &bytes)?
            .with_vcid(byte("V")?)
            .with_sdt(byte("S")?)
            .with_af(field("A")?)
            .with_rrs(field("r")? != 0)
            .with_sec(field("s")? != 0))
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

const LINE: &str =
    "-------------------------------------------------------------------------------";
/// What the header says about the columns, by version.
const COLUMNS_1_0: &str = "   Message Number, Time Offset (ms), ID (hex), Data Length Code, Data";
const COLUMNS_1_1: &str =
    "   Message Number, Time Offset (ms), Type, ID (hex), Data Length Code, Data";
const COLUMNS_1_2: &str =
    "   Message Number, Time Offset (ms), Bus, Type, ID (hex), Data Length Code, Data";
const COLUMNS_1_3: &str =
    "   Message Number, Time Offset (ms), Bus, Type, ID (hex), Reserved, Data Length Code, Data";
const COLUMNS_2_0: &str = "   Message   Time    Type ID     Rx/Tx
   Number    Offset  |    [hex]  |  Data Length
   |         [ms]    |    |      |  |    Data [hex] ...
   |         |       |    |      |  |    |
---+-- ------+------ +- --+----- +- +--- +- -- -- -- -- -- -- --";
const COLUMNS_2_1: &str = "   Message   Time    Type    ID     Rx/Tx
   Number    Offset  |  Bus  [hex]  |  Reserved
   |         [ms]    |  |    |      |  |  Data Length Code
   |         |       |  |    |      |  |  |    Data [hex] ...
   |         |       |  |    |      |  |  |    |
---+-- ------+------ +- +- --+----- +- +- +--- +- -- -- -- -- -- -- --";
const COLUMNS_3_0: &str =
    "   Index     Time    Type    CAN-ID/      VCID  AF       RRS    Data [hex] ...
   |         Offset  |  Bus  PID    Rx/Tx |  SDT |        | SEC |
   |         [ms]    |  |    [hex]  |  Res|  |   |        | | DLC
   |         |       |  |    |      |  |  |  |   |        | | |    |
---+-- ------+------ +- +- --+----- +- +- +- +- --+----- + + +--- +- -- -- -- -- -- -- --";

impl Encoder for Writer {
    fn header(&mut self, out: &mut String, start: Option<u64>) {
        let version = self.options.trc_version;
        self.start = micros(start.unwrap_or_else(|| Timestamp::now().as_nanos()));
        let start = i64::try_from(self.start)
            .ok()
            .and_then(DateTime::<Utc>::from_timestamp_micros)
            .unwrap_or_default();
        let mut put = |text: &str| {
            for line in text.split('\n') {
                let _ = write!(out, ";{line}\r\n");
            }
        };
        // Those of 1.0 have no such lines.
        if version > TrcVersion::V1_0 {
            put(&format!("$FILEVERSION={version}"));
            put(&format!("$STARTTIME={}", format_days(self.start)));
        }
        let (letters, columns) = match version {
            TrcVersion::V1_0 => (None, COLUMNS_1_0),
            TrcVersion::V1_1 => (None, COLUMNS_1_1),
            TrcVersion::V1_2 => (None, COLUMNS_1_2),
            TrcVersion::V1_3 => (None, COLUMNS_1_3),
            TrcVersion::V2_0 => (Some("N,O,T,I,d,l,D"), COLUMNS_2_0),
            TrcVersion::V2_1 => (Some("N,O,T,B,I,d,R,L,D"), COLUMNS_2_1),
            TrcVersion::V3_0 => (Some("N,O,T,B,I,d,R,V,S,A,r,s,L,D"), COLUMNS_3_0),
        };
        if let Some(letters) = letters {
            put(&format!("$COLUMNS={letters}"));
        }
        put("");
        let start = start.format("%Y-%m-%d %H:%M:%S%.6f");
        put(&format!("   Start time: {start}"));
        put("   Generated by rust-can");
        put(LINE);
        if version >= TrcVersion::V2_1 {
            put("   Bus   Name            Connection               Protocol");
            put("   N/A   N/A             N/A                      N/A");
            put(LINE);
        }
        put(columns);
    }

    fn message(&mut self, out: &mut String, msg: &Message) -> Result<(), &'static str> {
        let version = self.options.trc_version;
        // Clocks of several buses may disagree a little about which was first.
        let time = micros(msg.timestamp.as_nanos()).saturating_sub(self.start);
        let line = if version < TrcVersion::V2_0 {
            self.line_v1(msg, time)?
        } else {
            self.line_v2(msg, time)?
        };
        self.messages += 1;
        out.push_str(line.trim_end());
        out.push_str("\r\n");
        Ok(())
    }
}

impl Writer {
    fn line_v1(&self, msg: &Message, time: u64) -> Result<String, &'static str> {
        let version = self.options.trc_version;
        let data = match &msg.frame {
            Frame::Data(f) => hex(f.data(), " "),
            Frame::Remote(_) => "RTR".to_owned(),
            Frame::Error(_) => return Err("error frames in TRC files are not supported"),
            _ => return Err("TRC files before 2.0 can only hold classic CAN frames"),
        };
        let time = match version {
            TrcVersion::V1_0 => (time / 1000).to_string(),
            TrcVersion::V1_1 => format!("{}.{}", time / 1000, time % 1000 / 100),
            _ => format!("{}.{:03}", time / 1000, time % 1000),
        };
        let bus = self.options.number(msg.channel.as_ref());
        let direction = direction(msg.direction);
        let middle = match version {
            TrcVersion::V1_0 => String::new(),
            TrcVersion::V1_1 => format!("{direction:<5} "),
            _ => format!("{bus:>2} {direction:<5} "),
        };
        let reserved = if version == TrcVersion::V1_3 {
            "- "
        } else {
            ""
        };
        let (raw, extended) = raw_id(&msg.frame);
        let id = format_id(raw, extended, version);
        let dlc = msg.frame.dlc().unwrap_or(0);
        let number = self.messages + 1;
        Ok(format!(
            "{number:>6}) {time:>13} {middle}{id:>8} {reserved}{dlc} {data}"
        ))
    }

    fn line_v2(&self, msg: &Message, time: u64) -> Result<String, &'static str> {
        let version = self.options.trc_version;
        let mut dlc = u32::from(msg.frame.dlc().unwrap_or(0));
        let mut xl = "- - -        - -".to_owned();
        let kind = match &msg.frame {
            Frame::Data(_) => "DT",
            Frame::Remote(_) => "RR",
            Frame::Fd(f) => match (f.brs(), f.esi()) {
                (false, false) => "FD",
                (true, false) => "FB",
                (false, true) => "FE",
                (true, true) => "BI",
            },
            Frame::Error(_) => return Err("error frames in TRC files are not supported"),
            Frame::Xl(f) if version == TrcVersion::V3_0 => {
                dlc = u32::try_from(f.data().len()).unwrap_or(0).saturating_sub(1);
                xl = format!(
                    "{:02X} {:02X} {:08X} {} {}",
                    f.vcid(),
                    f.sdt(),
                    f.af(),
                    u8::from(f.rrs()),
                    u8::from(f.sec())
                );
                "XL"
            }
            _ => return Err("TRC files before 3.0 can't hold CAN XL frames"),
        };
        let (mut raw, extended) = raw_id(&msg.frame);
        if let Frame::Xl(f) = &msg.frame {
            raw = f.priority().into();
        }
        let id = format_id(raw, extended, version);
        let start = format!(
            "{:>7} {:>13} {kind}",
            self.messages + 1,
            format!("{}.{:03}", time / 1000, time % 1000),
        );
        let bus = self.options.number(msg.channel.as_ref());
        let direction = direction(msg.direction);
        let data = hex(msg.frame.data(), " ");
        Ok(match version {
            TrcVersion::V2_0 => {
                // It has the length instead of the DLC.
                let len = match &msg.frame {
                    Frame::Remote(f) => usize::from(f.dlc()),
                    frame => frame.data().len(),
                };
                format!("{start} {id:>8} {direction} {len:<4} {data}")
            }
            TrcVersion::V3_0 => {
                format!("{start} {bus:>2} {id:>8} {direction} -  {xl} {dlc:<4} {data}")
            }
            _ => format!("{start} {bus:>2} {id:>8} {direction} -  {dlc:<4} {data}"),
        })
    }
}

fn format_id(raw: u32, extended: bool, version: TrcVersion) -> String {
    if extended {
        format!("{raw:08X}")
    } else if version >= TrcVersion::V3_0 {
        format!("{raw:03X}")
    } else {
        format!("{raw:04X}")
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
