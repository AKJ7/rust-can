//! Vector's ASC format, as `CANoe` and `CANalyzer` write it and python-can does.

use std::fmt::Write as _;

use canbus_core::{
    Channel, DataFrame, Direction, ErrorClass, ErrorFrame, FdFrame, Frame, Message, RemoteFrame,
    Timestamp, TimestampSource, frame::dlc_to_len,
};
use chrono::{DateTime, Duration, Local, NaiveDate, NaiveDateTime, TimeZone as _, Utc};

use crate::WriteOptions;
use crate::text::{
    Decoder, Encoder, Line, LineError, data, direction, hex, make_id, micros, number, raw_id,
    seconds,
};

// Flags of CAN FD messages.
const REMOTE: u32 = 1 << 4;
const FD: u32 = 1 << 12;
const BRS: u32 = 1 << 13;
const ESI: u32 = 1 << 14;

pub(crate) struct Reader {
    base: u32,
    /// Whether times are since the line before, rather than since the start.
    relative: bool,
    /// When the measurement started, in nanoseconds since the Unix epoch.
    start: u64,
    /// The time of the last line, in nanoseconds since the start.
    last: u64,
}

impl Default for Reader {
    fn default() -> Self {
        Self {
            base: 16,
            relative: false,
            start: 0,
            last: 0,
        }
    }
}

impl Decoder for Reader {
    fn line(&mut self, line: &str) -> Line {
        let tokens: Vec<&str> = line.split_whitespace().collect();
        let is = |i: usize, word: &str| tokens.get(i).is_some_and(|t| t.eq_ignore_ascii_case(word));
        if is(0, "date") {
            return self.set_start(tokens.get(2..).unwrap_or_default());
        }
        if is(0, "begin") && is(1, "triggerblock") {
            self.last = 0;
            // The date is not always there.
            return match tokens.get(3..) {
                Some(date @ [_, ..]) => self.set_start(date),
                _ => Ok(None),
            };
        }
        if is(0, "base") {
            self.base = if is(1, "dec") { 10 } else { 16 };
            self.relative = is(2, "timestamps") && is(3, "relative");
            return Ok(None);
        }

        // All else that matters starts with a time.
        let Some(time) = tokens.first().filter(|t| t.contains('.')) else {
            return Ok(None);
        };
        let Some(time) = seconds(time).filter(|_| time.starts_with(|c: char| c.is_ascii_digit()))
        else {
            return Ok(None);
        };
        self.last = if self.relative {
            self.last.saturating_add(time)
        } else {
            time
        };
        let Some((frame, channel, direction)) = self.event(&tokens[1..])? else {
            return Ok(None);
        };
        let time = self.start.saturating_add(self.last);
        let time = Timestamp::from_nanos(time, TimestampSource::Unknown);
        let mut msg = Message::new(frame, time).with_direction(direction);
        // They count from 1.
        msg.channel = channel.checked_sub(1).map(Channel::Index);
        Ok(Some(msg))
    }

    fn start(&self) -> u64 {
        self.start
    }
}

impl Reader {
    fn set_start(&mut self, date: &[&str]) -> Line {
        self.start = parse_date(date).ok_or("its date is malformed")?;
        Ok(None)
    }

    /// A line without its time. `None` if it is no message, but a statistic, say.
    fn event(&self, tokens: &[&str]) -> Result<Option<(Frame, u32, Direction)>, LineError> {
        let error = || ErrorFrame::new(ErrorClass::BUS_ERROR).into();
        let is_error = |t: &&str| t.eq_ignore_ascii_case("errorframe");
        match tokens {
            [kind, channel, dir, rest @ ..] if kind.eq_ignore_ascii_case("canfd") => {
                let channel = number(channel, 10).ok_or("its channel is malformed")?;
                let Some(dir) = parse_direction(dir) else {
                    return Ok(None);
                };
                let frame = if rest.first().is_some_and(is_error) {
                    error()
                } else {
                    self.fd_frame(rest)?
                };
                Ok(Some((frame, channel, dir)))
            }
            [channel, id, rest @ ..] => {
                let Some(channel) = number(channel, 10) else {
                    return Ok(None);
                };
                if is_error(id) {
                    return Ok(Some((error(), channel, Direction::Rx)));
                }
                let Some(dir) = rest.first().and_then(|dir| parse_direction(dir)) else {
                    return Ok(None);
                };
                let frame = self.classic_frame(id, &rest[1..])?;
                Ok(Some((frame, channel, dir)))
            }
            _ => Ok(None),
        }
    }

    fn id(&self, text: &str) -> Result<canbus_core::Id, LineError> {
        let digits = text.strip_suffix(['x', 'X']);
        let raw = number(digits.unwrap_or(text), self.base);
        make_id(raw.ok_or("its identifier is malformed")?, digits.is_some())
    }

    fn dlc(&self, text: &str) -> Result<u8, LineError> {
        number(text, self.base)
            .and_then(|n| u8::try_from(n).ok())
            .filter(|&n| n < 16)
            .ok_or_else(|| "its DLC is malformed".into())
    }

    /// `d 8 01 02 …` or `r 8`.
    fn classic_frame(&self, id: &str, tokens: &[&str]) -> Result<Frame, LineError> {
        let id = self.id(id)?;
        match tokens {
            [kind, rest @ ..] if kind.eq_ignore_ascii_case("r") => {
                // Older files don't have it, and other things may follow.
                let dlc = rest.first().map_or(Ok(0), |t| self.dlc(t)).unwrap_or(0);
                Ok(RemoteFrame::new(id, dlc.min(8))?.into())
            }
            [kind, dlc, rest @ ..] if kind.eq_ignore_ascii_case("d") => {
                // In classic CAN, a DLC above 8 also means 8 bytes.
                let len = usize::from(self.dlc(dlc)?).min(8);
                Ok(DataFrame::new(id, &data(rest, len, self.base)?)?.into())
            }
            _ => Err("it is neither a data nor a remote frame".into()),
        }
    }

    /// `id [name] brs esi dlc length data… duration bits flags crc …`.
    fn fd_frame(&self, tokens: &[&str]) -> Result<Frame, LineError> {
        const SHORT: &str = "it is too short";
        let [id, rest @ ..] = tokens else {
            return Err(SHORT.into());
        };
        let id = self.id(id)?;
        let numeric = |t: &&str| t.bytes().all(|b| b.is_ascii_digit());
        let rest = match rest {
            [name, rest @ ..] if !numeric(name) => rest,
            _ => rest,
        };
        let [brs, esi, dlc, len, rest @ ..] = rest else {
            return Err(SHORT.into());
        };
        let dlc = self.dlc(dlc)?;
        let len = number(len, 10).ok_or("its length is malformed")? as usize;
        if len > dlc_to_len(dlc).unwrap_or(0) {
            return Err("its length is more than its DLC allows".into());
        }
        let bytes = data(rest, len, self.base)?;
        // Classic frames on a CAN FD channel are logged like this too. Not every program
        // sets the flags, so zero tells nothing.
        let flags = rest.get(len + 2).and_then(|f| number(f, 16)).unwrap_or(0);
        if flags & REMOTE != 0 || (len == 0 && dlc > 0) {
            return Ok(RemoteFrame::new(id, dlc.min(8))?.into());
        }
        if flags != 0 && flags & FD == 0 && len <= 8 {
            return Ok(DataFrame::new(id, &bytes)?.into());
        }
        Ok(FdFrame::new(id, &bytes)?
            .with_brs(*brs == "1")
            .with_esi(*esi == "1")
            .into())
    }
}

/// `None` for others, such as `TxRq`: a request to send, which `Tx` follows.
fn parse_direction(text: &str) -> Option<Direction> {
    if text.eq_ignore_ascii_case("rx") {
        Some(Direction::Rx)
    } else if text.eq_ignore_ascii_case("tx") {
        Some(Direction::Tx)
    } else {
        None
    }
}

/// `Sep 30 15:06:13.191 2017` or `Sep 30 03:06:13.191 pm 2017` in local time, in
/// nanoseconds since the Unix epoch.
fn parse_date(tokens: &[&str]) -> Option<u64> {
    let (month, day, time, half, year) = match *tokens {
        [month, day, time, year] => (month, day, time, None, year),
        [month, day, time, half, year] => (month, day, time, Some(half), year),
        _ => return None,
    };
    let date = NaiveDate::from_ymd_opt(year.parse().ok()?, parse_month(month)?, day.parse().ok()?)?;

    let (time, fraction) = time.split_once('.').unwrap_or((time, "0"));
    let mut parts = time.split(':').map(|p| p.parse::<u32>().ok());
    let (Some(Some(hour)), Some(Some(minute)), Some(Some(second)), None) =
        (parts.next(), parts.next(), parts.next(), parts.next())
    else {
        return None;
    };
    let hour = match half.map(str::to_ascii_lowercase).as_deref() {
        None => hour,
        Some("am" | "vorm") if (1..=12).contains(&hour) => hour % 12,
        Some("pm" | "nachm") if (1..=12).contains(&hour) => hour % 12 + 12,
        Some(_) => return None,
    };
    let nanos = u32::try_from(seconds(&format!("0.{fraction}"))?).ok()?;
    let local = date.and_hms_nano_opt(hour, minute, second, nanos)?;
    u64::try_from(to_utc(local)?.timestamp_nanos_opt()?).ok()
}

/// Local time that a change of clocks repeats is taken as the first, and one that it
/// skips as an hour later.
fn to_utc(local: NaiveDateTime) -> Option<DateTime<Local>> {
    let find = |t: &NaiveDateTime| Local.from_local_datetime(t).earliest();
    find(&local).or_else(|| find(&local.checked_add_signed(Duration::hours(1))?))
}

/// The number of an English or German month. Umlauts may have got lost.
fn parse_month(name: &str) -> Option<u32> {
    let lower = name.to_lowercase();
    let mut letters = lower.chars();
    let short: String = letters.by_ref().take(3).collect();
    Some(match short.as_str() {
        "jan" => 1,
        "feb" => 2,
        "mar" | "mär" | "m\u{FFFD}r" => 3,
        "apr" => 4,
        "may" | "mai" => 5,
        "jun" => 6,
        "jul" => 7,
        "aug" => 8,
        "sep" => 9,
        "oct" | "okt" => 10,
        "nov" => 11,
        "dec" | "dez" => 12,
        _ => return None,
    })
}

pub(crate) struct Writer {
    options: WriteOptions,
    /// In microseconds since the Unix epoch, a multiple of a millisecond.
    start: u64,
}

impl Writer {
    pub(crate) fn new(options: WriteOptions) -> Self {
        Self { options, start: 0 }
    }

    /// A line that is not a message or has been formatted.
    fn put(&self, out: &mut String, time: u64, text: &str) {
        // Clocks of several buses may disagree a little about which was first.
        let time = micros(time).saturating_sub(self.start);
        let _ = writeln!(out, " {}.{:06} {text}", time / 1_000_000, time % 1_000_000);
    }
}

/// The local time as `Sat Sep 30 15:06:13.191 2017`.
fn format_date(micros: u64) -> String {
    let time = i64::try_from(micros)
        .ok()
        .and_then(DateTime::<Utc>::from_timestamp_micros)
        .unwrap_or_default();
    let time = time.with_timezone(&Local);
    time.format("%a %b %d %H:%M:%S%.3f %Y").to_string()
}

impl Encoder for Writer {
    fn header(&mut self, out: &mut String, start: Option<u64>) {
        let now = || Timestamp::now().as_nanos();
        // The date has only milliseconds. The rest goes into the messages' times, so that
        // nothing is lost.
        self.start = micros(start.unwrap_or_else(now)) / 1000 * 1000;
        let date = format_date(self.start);
        let _ = writeln!(out, "date {date}");
        out.push_str("base hex  timestamps absolute\ninternal events logged\n");
        if start.is_some() {
            let _ = writeln!(out, "Begin Triggerblock {date}");
            self.put(out, self.start * 1000, "Start of measurement");
        }
    }

    fn message(&mut self, out: &mut String, msg: &Message) -> Result<(), &'static str> {
        let channel = self.options.number(msg.channel.as_ref());
        let (raw, extended) = raw_id(&msg.frame);
        let id = format!("{raw:X}{}", if extended { "x" } else { "" });
        let dir = direction(msg);
        let text = match &msg.frame {
            Frame::Data(f) => format!(
                "{channel}  {id:<15} {dir:<4} d {:x} {}",
                f.len(),
                hex(f.data(), " ")
            ),
            Frame::Remote(f) => format!("{channel}  {id:<15} {dir:<4} r {:x} ", f.dlc()),
            Frame::Error(_) => format!("{channel}  ErrorFrame"),
            Frame::Fd(f) => {
                let (brs, esi) = (u32::from(f.brs()), u32::from(f.esi()));
                let flags = FD | (brs * BRS) | (esi * ESI);
                // After the data: duration, length in bits, flags, CRC and bit timing.
                format!(
                    "CANFD {channel:>3} {dir:<4} {id:>8}  {:32} {brs} {esi} {:x} {:>2} {} \
                     {:>8} {:>4} {flags:>8X} {:>8} {:>8} {:>8} {:>8} {:>8}",
                    "",
                    f.dlc(),
                    f.len(),
                    hex(f.data(), " "),
                    0,
                    0,
                    0,
                    0,
                    0,
                    0,
                    0
                )
            }
            _ => return Err("ASC files can't hold CAN XL frames"),
        };
        self.put(out, msg.timestamp.as_nanos(), &text);
        Ok(())
    }

    fn event(&mut self, out: &mut String, time: u64, text: &str) -> Result<(), &'static str> {
        // It is a line of its own, whatever is in it.
        let text: Vec<&str> = text.split_whitespace().collect();
        self.put(out, time, &text.join(" "));
        Ok(())
    }

    fn footer(&mut self, out: &mut String) {
        out.push_str("End TriggerBlock\n");
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn date(text: &str) -> Option<String> {
        let tokens: Vec<&str> = text.split_whitespace().collect();
        parse_date(&tokens).map(|nanos| format_date(nanos / 1000))
    }

    #[test]
    fn dates() {
        // There and back, both in the local time of wherever this runs.
        let some = |s: &str| Some(s.to_owned());
        assert_eq!(
            date("Sep 30 15:06:13.191 2017"),
            some("Sat Sep 30 15:06:13.191 2017")
        );
        assert_eq!(
            date("Sep 30 10:06:13.191 PM 2017"),
            some("Sat Sep 30 22:06:13.191 2017")
        );
        assert_eq!(
            date("Okt 5 12:00:01 am 2020"),
            some("Mon Oct 05 00:00:01.000 2020")
        );
        assert_eq!(
            date("M\u{FFFD}r 1 1:02:03.5 2021"),
            some("Mon Mar 01 01:02:03.500 2021")
        );
        for bad in [
            "",
            "Sep 31 15:06:13 2017",
            "Foo 1 15:06:13 2017",
            "Sep 1 25:06:13 2017",
            "Sep 1 13:06:13 pm 2017",
            "Sep 1 15:06 2017",
            "Sep 1 15:06:13 1950",
        ] {
            assert_eq!(date(bad), None, "{bad}");
        }
    }
}
