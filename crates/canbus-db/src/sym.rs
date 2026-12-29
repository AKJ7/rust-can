//! PEAK's symbol files.

use std::collections::HashMap;
use std::time::Duration;

use canbus_core::{Id, id};

use crate::database::{Contents, Node};
use crate::error::{Problem, Report, Result};
use crate::kcd::from_first;
use crate::message::MessageDef;
use crate::number::{float, int, whole};
use crate::signal::{ByteOrder, Choices, Multiplexer, Signal, ValueType};

type Parsed<T> = std::result::Result<T, Problem>;
type Enums = HashMap<String, Choices>;

/// What cantools calls the sides of a connection, which the format has no names for.
const SENDER: &str = "ECU";
const RECEIVER: &str = "Peripherals";
/// A range of identifiers has a message for each.
const MAX_RANGE: u32 = 0x800;

/// A statement: a key and its value, a header, or the start of a section.
struct Line {
    number: usize,
    text: String,
    comment: Option<String>,
}

pub(crate) fn read(text: &str, report: &mut Report) -> Result<Contents> {
    let lines = lines(text, report)?;
    // Enumerations can come after what uses them.
    let mut enums = Enums::new();
    let mut signals = HashMap::new();
    let mut section = String::new();
    let mut version = None;
    for line in &lines {
        if let Some(value) = line.value("FormatVersion") {
            version = Some(value.to_owned());
            let is_known = float(value).is_some_and(|version| version >= 6.0);
            if !is_known {
                let text = format!("only version 6.0 of the format is supported, not {value}");
                report.mistake(Problem::new(line.number, text))?;
            }
        } else if let Some(value) = line.value("Enum") {
            if let Some((name, choices)) = report.tolerate(read_enum(value, line.number))? {
                enums.insert(name, choices);
            }
        }
    }
    if version.is_none() {
        report.mistake(Problem::new(1, "the file doesn't say its `FormatVersion`"))?;
    }
    for line in &lines {
        if line.text.starts_with('{') {
            section = line.text.to_ascii_uppercase();
        }
        // Those in messages only have a position.
        let value = line.value("Sig").filter(|_| section == "{SIGNALS}");
        if let Some(value) = value {
            let signal = read_signal(&words(value), line, &enums, false);
            if let Some(signal) = report.tolerate(signal)? {
                signals.insert(signal.name.clone(), signal);
            }
        }
    }

    let mut contents = Contents::new();
    contents.version = version;
    let mut symbols: Vec<Symbol> = Vec::new();
    section.clear();
    for line in &lines {
        if line.text.starts_with('{') {
            section = line.text.to_ascii_uppercase();
            continue;
        }
        if !matches!(section.as_str(), "{SEND}" | "{RECEIVE}" | "{SENDRECEIVE}") {
            continue;
        }
        if let Some(name) = line.text.strip_prefix('[') {
            let name = name.strip_suffix(']').unwrap_or(name);
            symbols.push(Symbol::new(unquote(name), &section, line.number));
        } else if let Some(symbol) = symbols.last_mut() {
            let result = symbol.statement(line, &signals, &enums);
            report.tolerate(result)?;
        } else {
            report.mistake(Problem::new(line.number, "this belongs to no message"))?;
        }
    }
    for messages in assemble(symbols) {
        let messages = report.tolerate(messages)?;
        contents.messages.extend(messages.into_iter().flatten());
    }
    for name in [SENDER, RECEIVER] {
        let is_used = |m: &MessageDef| m.senders.iter().any(|sender| sender == name);
        if contents.messages.iter().any(is_used) {
            contents.nodes.push(Node::new(name));
        }
    }
    Ok(contents)
}

/// Without quotes around it.
fn unquote(text: &str) -> &str {
    let text = text.trim();
    let inner = text.strip_prefix('"').and_then(|t| t.strip_suffix('"'));
    inner.unwrap_or(text)
}

/// Where the comment of a line starts, and whether its parentheses are closed.
fn scan(text: &str) -> (usize, i32, bool) {
    let (mut quoted, mut escaped, mut depth) = (false, false, 0);
    for (at, c) in text.char_indices() {
        match c {
            '"' if !escaped => quoted = !quoted,
            '(' if !quoted => depth += 1,
            ')' if !quoted => depth -= 1,
            '/' if !quoted && text[at..].starts_with("//") => return (at, depth, quoted),
            _ => {}
        }
        escaped = c == '\\' && !escaped;
    }
    (text.len(), depth, quoted)
}

fn lines(text: &str, report: &mut Report) -> Result<Vec<Line>> {
    let mut lines: Vec<Line> = Vec::new();
    let mut open = 0;
    for (i, text) in text.lines().enumerate() {
        let (end, depth, quoted) = scan(text);
        if quoted {
            report.mistake(Problem::new(i + 1, "a text has no closing quote"))?;
        }
        let comment = text.get(end + 2..).map(|c| c.trim().to_owned());
        let text = text[..end].trim();
        match lines.last_mut() {
            // Only enumerations have several lines.
            Some(line) if open > 0 => {
                line.text.push(' ');
                line.text.push_str(text);
                open += depth;
            }
            _ if !text.is_empty() => {
                lines.push(Line {
                    number: i + 1,
                    text: text.to_owned(),
                    comment,
                });
                open = if text.starts_with("Enum") { depth } else { 0 };
            }
            _ => {}
        }
    }
    Ok(lines)
}

impl Line {
    /// The value, if it has this key.
    fn value(&self, wanted: &str) -> Option<&str> {
        let (key, value) = self.text.split_once('=')?;
        (key.trim() == wanted).then(|| value.trim())
    }

    fn problem(&self, text: impl Into<String>) -> Problem {
        Problem::new(self.number, text)
    }
}

/// Splits at spaces, except in quotes.
fn words(text: &str) -> Vec<&str> {
    let mut words = Vec::new();
    let (mut start, mut quoted) = (None, false);
    for (at, c) in text.char_indices() {
        if c.is_whitespace() && !quoted {
            if let Some(start) = start.take() {
                words.push(&text[start..at]);
            }
            continue;
        }
        start.get_or_insert(at);
        quoted ^= c == '"';
    }
    words.extend(start.map(|start| &text[start..]));
    words
}

/// A number in decimal, or in hexadecimal with an `h` at the end.
fn number(text: &str) -> Option<i128> {
    match text.strip_suffix(['h', 'H']) {
        Some(digits) => i128::from_str_radix(digits, 16).ok(),
        None => whole(text),
    }
}

/// `Name(0="Off", 1="On")`
fn read_enum(text: &str, line: usize) -> Parsed<(String, Choices)> {
    let wrong = || Problem::new(line, "an enumeration needs names in parentheses");
    let (name, values) = text.split_once('(').ok_or_else(wrong)?;
    let mut rest = values.trim();
    let mut choices = Choices::new();
    while !rest.starts_with(')') {
        let (value, after) = rest.split_once('=').ok_or_else(wrong)?;
        let value = number(value.trim()).ok_or_else(wrong)?;
        let after = after.trim_start().strip_prefix('"').ok_or_else(wrong)?;
        // Up to the next quote that isn't escaped.
        let mut escaped = false;
        let end = after.find(|c| {
            let ends = c == '"' && !escaped;
            escaped = c == '\\' && !escaped;
            ends
        });
        let end = end.ok_or_else(wrong)?;
        choices.insert(value, after[..end].replace("\\\"", "\""));
        rest = after[end + 1..].trim_start();
        rest = rest.strip_prefix(',').unwrap_or(rest).trim_start();
        if rest.is_empty() {
            return Err(wrong());
        }
    }
    Ok((unquote(name).to_owned(), choices))
}

/// `Name type length options`, or with a position `Name type start,length options`.
fn read_signal(words: &[&str], line: &Line, enums: &Enums, has_start: bool) -> Parsed<Signal> {
    let [name, value_type, rest @ ..] = words else {
        return Err(line.problem("a signal needs a name and a type"));
    };
    let is_option = |word: &&str| word.starts_with(['/', '-']);
    let options = rest.iter().position(is_option).unwrap_or(rest.len());
    let (numbers, options) = rest.split_at(options);
    let numbers = numbers.concat();
    let numbers: Vec<Option<u32>> = numbers.split(',').map(|n| int(n.trim())).collect();
    let (start, length) = match (has_start, &numbers[..]) {
        (true, [start, length]) => (*start, *length),
        (true, [start]) => (*start, None),
        (_, [length]) => (Some(0), *length),
        _ => (None, None),
    };
    let start = start.ok_or_else(|| line.problem("a signal needs a position"))?;
    let mut signal = Signal::new(unquote(name), start, length.unwrap_or(0));
    match unquote(value_type) {
        "unsigned" | "string" | "raw" => {}
        "signed" => signal.value_type = ValueType::Signed,
        "float" => (signal.value_type, signal.length) = (ValueType::Float, 32),
        "double" => (signal.value_type, signal.length) = (ValueType::Float, 64),
        "bit" => {
            signal.length = 1;
            (signal.minimum, signal.maximum) = (Some(0.0), Some(1.0));
        }
        "char" => signal.length = 8,
        name => signal.choices = find_enum(name, enums, line)?,
    }
    if signal.length == 0 {
        return Err(line.problem(format!("the signal `{}` has no length", signal.name)));
    }
    for option in options {
        read_option(option, &mut signal, enums, line)?;
    }
    signal.start = from_first(start, signal.byte_order);
    signal.comment.clone_from(&line.comment);
    Ok(signal)
}

fn find_enum(name: &str, enums: &Enums, line: &Line) -> Parsed<Choices> {
    let choices = enums.get(name).cloned();
    choices.ok_or_else(|| line.problem(format!("there is no type or enumeration `{name}`")))
}

fn read_option(option: &str, signal: &mut Signal, enums: &Enums, line: &Line) -> Parsed<()> {
    let Some((key, value)) = option.split_once(':') else {
        if option == "-m" {
            signal.byte_order = ByteOrder::BigEndian;
        }
        return Ok(()); // the others say how to show it
    };
    let value = unquote(value);
    let float = || float(value).ok_or_else(|| line.problem(format!("`{value}` is not a number")));
    match key {
        "/u" => signal.unit = Some(value.to_owned()),
        "/f" => signal.scale = float()?,
        "/o" => signal.offset = float()?,
        "/min" => signal.minimum = Some(float()?),
        "/max" => signal.maximum = Some(float()?),
        "/spn" => signal.spn = int(value),
        "/e" => signal.choices = find_enum(value, enums, line)?,
        _ => {}
    }
    Ok(())
}

/// A part in brackets. A multiplexed message has one for each value.
struct Symbol {
    name: String,
    section: String,
    line: usize,
    ids: Option<(u32, u32)>,
    /// Whether the identifier has the digits of an extended one.
    long_id: bool,
    kind: Option<String>,
    length: Option<u16>,
    cycle_time: Option<Duration>,
    comment: Option<String>,
    multiplexer: Option<(Signal, u64)>,
    signals: Vec<Signal>,
    variables: Vec<Signal>,
}

impl Symbol {
    fn new(name: &str, section: &str, line: usize) -> Self {
        Self {
            name: name.to_owned(),
            section: section.to_owned(),
            line,
            ids: None,
            long_id: false,
            kind: None,
            length: None,
            cycle_time: None,
            comment: None,
            multiplexer: None,
            signals: Vec::new(),
            variables: Vec::new(),
        }
    }

    fn statement(
        &mut self,
        line: &Line,
        signals: &HashMap<String, Signal>,
        enums: &Enums,
    ) -> Parsed<()> {
        let Some((key, value)) = line.text.split_once('=') else {
            return Err(line.problem(format!("`{}` is no statement", line.text)));
        };
        let value = value.trim();
        let wrong = || line.problem(format!("`{value}` is not a value for `{}`", key.trim()));
        match key.trim() {
            "ID" => {
                let (first, last) = value.split_once('-').unwrap_or((value, value));
                let id = |text: &str| {
                    let digits = text.trim().trim_end_matches(['h', 'H']);
                    u32::from_str_radix(digits, 16).map_err(|_| wrong())
                };
                let (from, to) = (id(first)?, id(last)?);
                if to < from || to - from >= MAX_RANGE {
                    return Err(wrong());
                }
                self.long_id = first.trim().trim_end_matches(['h', 'H']).len() == 8;
                self.ids = Some((from, to));
                self.comment.clone_from(&line.comment);
            }
            "Type" => self.kind = Some(unquote(value).to_ascii_lowercase()),
            "Len" | "DLC" => self.length = Some(int(value).ok_or_else(wrong)?),
            "CycleTime" => {
                let ms = value.split_whitespace().next().and_then(float);
                let time = ms.ok_or_else(wrong)?;
                let time = Duration::try_from_secs_f64(time / 1000.0).map_err(|_| wrong())?;
                self.cycle_time = Some(time).filter(|time| !time.is_zero());
            }
            "Mux" => {
                // `Name start,length value options`
                let words = words(value);
                let [name, position @ ..] = &words[..] else {
                    return Err(wrong());
                };
                let options = position.iter().position(|w| w.starts_with('-'));
                let (position, options) = position.split_at(options.unwrap_or(position.len()));
                let [position @ .., code] = position else {
                    return Err(wrong());
                };
                let mut words = vec![*name, "unsigned"];
                words.extend(position);
                words.extend(options);
                let mut signal = read_signal(&words, line, enums, true)?;
                signal.is_multiplexer = true;
                let code = number(code).and_then(|code| u64::try_from(code).ok());
                self.multiplexer = Some((signal, code.ok_or_else(wrong)?));
            }
            "Var" => {
                let signal = read_signal(&words(value), line, enums, true)?;
                self.variables.push(signal);
            }
            "Sig" => {
                let words = words(value);
                let [name, start] = &words[..] else {
                    return Err(wrong());
                };
                let name = unquote(name);
                let signal = signals.get(name);
                let signal = signal.ok_or_else(|| {
                    line.problem(format!("there is no signal `{name}` in `{{SIGNALS}}`"))
                })?;
                let mut signal = signal.clone();
                let start = int(start).ok_or_else(wrong)?;
                signal.start = from_first(start, signal.byte_order);
                self.signals.push(signal);
            }
            _ => {} // such as Color and Timeout
        }
        Ok(())
    }

    fn frame_ids(&self) -> Parsed<Vec<Id>> {
        let Some((from, to)) = self.ids else {
            return Err(Problem::new(
                self.line,
                format!("the message `{}` has no identifier", self.name),
            ));
        };
        let kind = self.kind.as_deref().unwrap_or("standard");
        let extended = self.long_id || kind.ends_with("extended");
        let ids = (from..=to).map(|raw| {
            let id = match u16::try_from(raw) {
                Ok(raw) if !extended => id::standard(raw),
                _ if extended => id::extended(raw),
                _ => id::standard(u16::MAX),
            };
            id.map_err(|_| {
                let text = format!("`{}` has the impossible identifier {raw:X}h", self.name);
                Problem::new(self.line, text)
            })
        });
        ids.collect()
    }
}

/// Puts the parts of multiplexed messages together.
fn assemble(symbols: Vec<Symbol>) -> Vec<Parsed<Vec<MessageDef>>> {
    let mut groups: Vec<Vec<Symbol>> = Vec::new();
    let mut known: HashMap<(String, String), usize> = HashMap::new();
    for symbol in symbols {
        let key = (symbol.section.clone(), symbol.name.clone());
        match known.get(&key) {
            // Only the first part has to have an identifier.
            Some(&at) if symbol.multiplexer.is_some() => groups[at].push(symbol),
            _ => {
                known.insert(key, groups.len());
                groups.push(vec![symbol]);
            }
        }
    }
    groups.into_iter().map(message).collect()
}

fn message(mut parts: Vec<Symbol>) -> Parsed<Vec<MessageDef>> {
    let first = parts.iter().position(|part| part.ids.is_some());
    let main = &parts[first.unwrap_or(0)];
    let ids = main.frame_ids()?;
    let mut message = MessageDef::new(&main.name, ids[0], main.length.unwrap_or(8));
    message.is_fd = main
        .kind
        .as_deref()
        .is_some_and(|kind| kind.starts_with("fd"));
    message.cycle_time = main.cycle_time;
    message.comment.clone_from(&main.comment);
    let senders: &[&str] = match main.section.as_str() {
        "{SEND}" => &[SENDER],
        "{RECEIVE}" => &[RECEIVER],
        _ => &[SENDER, RECEIVER],
    };
    message.senders = senders.iter().map(|&sender| sender.to_owned()).collect();

    // All parts have the same multiplexer, each with a name for its value.
    let multiplexer = main.multiplexer.as_ref().map(|(signal, _)| signal.clone());
    message.signals.extend(multiplexer.clone());
    for part in &mut parts {
        let condition = match (&multiplexer, &part.multiplexer) {
            (Some(multiplexer), Some((_, value))) => {
                Some(Multiplexer::new(&multiplexer.name, *value))
            }
            _ => None,
        };
        for mut signal in part.signals.drain(..).chain(part.variables.drain(..)) {
            signal.multiplexer.clone_from(&condition);
            let same = message.signals.iter_mut().find(|known| {
                let mut known = (*known).clone();
                known.multiplexer.clone_from(&signal.multiplexer);
                known == signal
            });
            match (same.and_then(|same| same.multiplexer.as_mut()), &condition) {
                // The same signal can be there for several values.
                (Some(known), Some(condition)) => known.values.extend(condition.values.clone()),
                _ => message.signals.push(signal),
            }
        }
    }
    let messages = ids.into_iter().map(|id| MessageDef {
        id,
        ..message.clone()
    });
    Ok(messages.collect())
}
