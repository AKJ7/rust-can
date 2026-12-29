//! BUSMASTER's databases, not those of dBASE.

use std::time::Duration;

use canbus_core::{Id, id};

use crate::database::{Contents, Node};
use crate::error::{Problem, Report, Result};
use crate::message::MessageDef;
use crate::number::{float, int};
use crate::signal::{ByteOrder, Multiplexer, Signal, ValueType};

type Parsed<T> = std::result::Result<T, Problem>;

const NOBODY: &str = "Vector__XXX";
/// Sections about things that aren't read, and their ends.
const SKIPPED: [(&str, &str); 6] = [
    ("[START_SIG_LIST]", "[END_SIG_LIST]"),
    ("[START_VALUE_TABLE]", "[END_VALUE_TABLE]"),
    ("[START_PARAM]", "[END_PARAM]"),
    ("[START_PARAM_VAL]", "[END_PARAM_VAL]"),
    ("[START_NOT_SUPPORTED]", "[END_NOT_SUPPORTED]"),
    ("[START_NOT_PROCESSED]", "[END_NOT_PROCESSED]"),
];

pub(crate) fn read(text: &str, report: &mut Report) -> Result<Contents> {
    let mut reader = Reader {
        lines: text.lines().enumerate(),
        contents: Contents::new(),
        j1939: false,
    };
    while let Some((number, line)) = reader.next() {
        let (tag, rest) = split_tag(line);
        match tag {
            "[PROTOCOL]" => reader.j1939 = rest.eq_ignore_ascii_case("J1939"),
            "[START_MSG]" => {
                let message = reader.message(rest, number, report)?;
                reader.contents.messages.extend(message);
            }
            "[NODE]" => {
                let names = rest.split(',').map(str::trim).filter(|n| !n.is_empty());
                reader.contents.nodes = names.map(Node::new).collect();
            }
            "[START_DESC]" => reader.comments(number, report)?,
            "[DATABASE_VERSION]" | "[BUSMASTER_VERSION]" | "[NUMBER_OF_MESSAGES]" => {}
            _ => {
                let Some((_, end)) = SKIPPED.iter().find(|(start, _)| *start == tag) else {
                    let short: String = line.chars().take(40).collect();
                    report.mistake(Problem::new(number, format!("unknown line `{short}`")))?;
                    continue;
                };
                let lines = reader.by_ref().take_while(|(_, line)| line != end);
                if lines.count() > 0 {
                    report.warn(number, format!("the section {tag} is left out"));
                }
            }
        }
    }
    Ok(reader.contents)
}

fn split_tag(line: &str) -> (&str, &str) {
    let (tag, rest) = line.split_once(' ').unwrap_or((line, ""));
    (tag, rest.trim())
}

struct Reader<'a> {
    lines: std::iter::Enumerate<std::str::Lines<'a>>,
    contents: Contents,
    j1939: bool,
}

/// The lines that say something, with their numbers.
impl<'a> Iterator for Reader<'a> {
    type Item = (usize, &'a str);

    fn next(&mut self) -> Option<Self::Item> {
        let lines = self.lines.by_ref().map(|(i, line)| (i + 1, line.trim()));
        let mut lines = lines.filter(|(_, line)| !line.is_empty() && !line.starts_with("//"));
        lines.next()
    }
}

impl Reader<'_> {
    fn id(&self, raw: &str, extended: bool) -> Option<Id> {
        let raw: u32 = int(raw)?;
        if self.j1939 {
            // It is a parameter group: with the usual priority, and from nobody.
            return id::extended(6 << 26 | (raw & 0x3_FFFF) << 8 | 0xFE).ok();
        }
        if extended {
            return id::extended(raw).ok();
        }
        id::standard(u16::try_from(raw).ok()?).ok()
    }

    fn message(
        &mut self,
        definition: &str,
        line: usize,
        report: &mut Report,
    ) -> Result<Option<MessageDef>> {
        let mut message = report.tolerate(self.message_head(definition, line))?;
        let mut marks: Vec<(String, usize)> = Vec::new();
        loop {
            let Some((number, text)) = self.next() else {
                report.mistake(Problem::new(line, "this message has no [END_MSG]"))?;
                break;
            };
            let (tag, rest) = split_tag(text);
            // The lines of a message that is left out say nothing.
            let Some(message) = message.as_mut().filter(|_| tag != "[END_MSG]") else {
                if tag == "[END_MSG]" {
                    break;
                }
                continue;
            };
            match tag {
                "[START_SIGNALS]" => {
                    if let Some((signal, mark)) = report.tolerate(signal(rest, number))? {
                        message.signals.push(signal);
                        marks.push((mark, number));
                    }
                }
                "[VALUE_DESCRIPTION]" => {
                    let choice = rest.rsplit_once(',').and_then(|(text, value)| {
                        let text = text.trim().strip_prefix('"')?.strip_suffix('"')?;
                        Some((int::<i128>(value.trim())?, text))
                    });
                    match (choice, message.signals.last_mut()) {
                        (Some((value, text)), Some(signal)) => signal.choices.insert(value, text),
                        _ => report.mistake(Problem::new(number, "a wrong value description"))?,
                    }
                }
                _ => {
                    let text = format!("`{tag}` doesn't belong into a message");
                    report.mistake(Problem::new(number, text))?;
                }
            }
        }
        if let Some(message) = &mut message {
            multiplex(message, &marks, report)?;
        }
        Ok(message)
    }

    /// `name,id,length,signals,order,S or X,sender`
    fn message_head(&self, definition: &str, line: usize) -> Parsed<MessageDef> {
        let fields: Vec<&str> = definition.split(',').map(str::trim).collect();
        let wrong = || Problem::new(line, format!("`{definition}` is no message"));
        let [name, raw_id, length, _, _, format, rest @ ..] = &fields[..] else {
            return Err(wrong());
        };
        let extended = match *format {
            "S" => false,
            "X" => true,
            _ => return Err(wrong()),
        };
        let id = self.id(raw_id, extended).ok_or_else(wrong)?;
        let mut message = MessageDef::new(*name, id, int(length).ok_or_else(wrong)?);
        message.is_j1939 = self.j1939;
        message.is_fd = message.length > 8 && !self.j1939;
        let sender = rest.first().filter(|s| !s.is_empty() && **s != NOBODY);
        message.senders.extend(sender.map(|&s| s.to_owned()));
        // BUSMASTER adds it in newer versions.
        let time = rest
            .get(1)
            .and_then(|time| int(time))
            .filter(|t: &u32| *t > 0);
        message.cycle_time = time.map(|ms| Duration::from_millis(ms.into()));
        Ok(message)
    }

    fn comments(&mut self, start: usize, report: &mut Report) -> Result<()> {
        let mut section = String::new();
        while let Some((number, line)) = self.next() {
            if line == "[END_DESC]" {
                return Ok(());
            }
            if let Some(name) = line.strip_prefix("[START_DESC_") {
                name.trim_end_matches(']').clone_into(&mut section);
                continue;
            }
            if line.starts_with("[END_DESC_") {
                continue;
            }
            let mut text = line.to_owned();
            // Up to the closing quote, which can be on another line.
            while !text.trim_end().ends_with("\";") {
                let Some((_, more)) = self.lines.next() else {
                    break;
                };
                text.push('\n');
                text.push_str(more);
            }
            let words: Vec<&str> = text.split(' ').collect();
            let fields = match section.as_str() {
                "NET" => 0,
                "NODE" => 1,
                "MSG" => 2,
                "SIG" => 3,
                _ => {
                    let text = "a description outside of its section";
                    report.mistake(Problem::new(number, text))?;
                    continue;
                }
            };
            if words.len() <= fields {
                report.mistake(Problem::new(number, "a description without a text"))?;
                continue;
            }
            let (about, comment) = (&words[..fields], words[fields..].join(" "));
            let comment = comment.trim().trim_end_matches(';').trim_end();
            let comment = comment.strip_prefix('"').unwrap_or(comment);
            let comment = comment.strip_suffix('"').unwrap_or(comment);
            let comment = Some(comment.replace("\\\"", "\""));
            let id = about.get(..2).and_then(|id| self.id(id[0], id[1] == "X"));
            let mut messages = self.contents.messages.iter_mut();
            let message = id.and_then(|id| messages.find(|m| m.id == id));
            let mut nodes = self.contents.nodes.iter_mut();
            let place = match (about, message) {
                ([], _) => Some(&mut self.contents.comment),
                ([node], _) => {
                    let node = nodes.find(|n| n.name == *node);
                    node.map(|n| &mut n.comment)
                }
                ([_, _], Some(message)) => Some(&mut message.comment),
                ([_, _, signal, ..], Some(message)) => {
                    let mut signals = message.signals.iter_mut();
                    signals.find(|s| s.name == *signal).map(|s| &mut s.comment)
                }
                _ => None,
            };
            match place {
                Some(place) => *place = comment,
                None => report.warn(number, "a description of something that isn't there"),
            }
        }
        report.mistake(Problem::new(start, "[START_DESC] has no [END_DESC]"))
    }
}

/// `name,length,byte,bit,type,max,min,order,offset,factor,unit,multiplex,receivers…`, and how
/// it is multiplexed.
fn signal(definition: &str, line: usize) -> Parsed<(Signal, String)> {
    let fields: Vec<&str> = definition.split(',').map(str::trim).collect();
    let wrong = || Problem::new(line, format!("`{definition}` is no signal"));
    let [
        name,
        length,
        byte,
        bit,
        kind,
        max,
        min,
        order,
        offset,
        factor,
        rest @ ..,
    ] = &fields[..]
    else {
        return Err(wrong());
    };
    let length: u32 = int(length).filter(|length| *length > 0).ok_or_else(wrong)?;
    let byte: u32 = int(byte).ok_or_else(wrong)?;
    let bit: u32 = int(bit).filter(|bit| *bit < 8).ok_or_else(wrong)?;
    let first_bit = byte.checked_sub(1).and_then(|byte| byte.checked_mul(8));
    let first_bit = first_bit.ok_or_else(wrong)?;
    let mut signal = Signal::new(*name, first_bit + bit, length);
    match *order {
        "1" => {}
        "0" => {
            // It is the lowest bit here too, but the highest in DBC files.
            signal.byte_order = ByteOrder::BigEndian;
            let highest = (first_bit + 7 - bit).checked_sub(length - 1);
            let highest = highest.ok_or_else(wrong)?;
            signal.start = highest / 8 * 8 + (7 - highest % 8);
        }
        _ => return Err(wrong()),
    }
    signal.value_type = match kind.to_ascii_uppercase().as_str() {
        "U" | "B" => ValueType::Unsigned,
        "I" | "X" | "Y" => ValueType::Signed,
        "F" | "D" => ValueType::Float,
        _ => return Err(wrong()),
    };
    signal.offset = float(offset).ok_or_else(wrong)?;
    // Some files have 0 for "not scaled".
    let factor = float(factor).ok_or_else(wrong)?;
    signal.scale = if factor == 0.0 { 1.0 } else { factor };
    // Limits are before scaling.
    let limits = float(min).zip(float(max)).ok_or_else(wrong)?;
    let (a, b) = (signal.scaled(limits.0), signal.scaled(limits.1));
    (signal.minimum, signal.maximum) = (Some(a.min(b)), Some(a.max(b)));
    let unit = rest.first().filter(|unit| !unit.is_empty());
    signal.unit = unit.map(|&unit| unit.to_owned());
    let receivers = rest.iter().skip(2);
    let receivers = receivers.filter(|node| !node.is_empty() && **node != NOBODY);
    signal.receivers = receivers.map(|&node| node.to_owned()).collect();
    Ok((signal, (*rest.get(1).unwrap_or(&"")).to_owned()))
}

/// `M` for the multiplexer, and `m3` for what depends on it.
fn multiplex(
    message: &mut MessageDef,
    marks: &[(String, usize)],
    report: &mut Report,
) -> Result<()> {
    let root = marks.iter().position(|(mark, _)| mark == "M");
    let root = root.map(|at| message.signals[at].name.clone());
    for (signal, (mark, line)) in message.signals.iter_mut().zip(marks) {
        signal.is_multiplexer = Some(&signal.name) == root.as_ref();
        if mark.is_empty() || signal.is_multiplexer {
            continue;
        }
        let value = mark.strip_prefix('m').and_then(|value| value.parse().ok());
        if let (Some(root), Some(value)) = (&root, value) {
            signal.multiplexer = Some(Multiplexer::new(root, value));
        } else {
            let text = format!("`{mark}` is no multiplexer of `{}`", message.name);
            report.mistake(Problem::new(*line, text))?;
        }
    }
    Ok(())
}
