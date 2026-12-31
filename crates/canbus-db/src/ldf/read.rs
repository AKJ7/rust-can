//! Reading LDF files.

use std::collections::HashSet;
use std::time::Duration;

use canbus_core::lin::{LIN_MAX_LEN, LinId};

use super::{
    Encoding, EncodingValue, EventTriggeredFrame, Initial, Ldf, LdfCommand, LdfConfiguration,
    LdfFrame, LdfMaster, LdfSchedule, LdfSignal, NodeAttributes, PhysicalRange, Representation,
    SignalGroup, SporadicFrame,
};
use crate::error::{Problem, Report, Result};
use crate::number::{float, prefixed};
use crate::signal::ByteOrder;

type Parsed<T> = std::result::Result<T, Problem>;

#[derive(Debug, Clone, Copy, PartialEq)]
enum Kind {
    Word,
    Number,
    Text,
    Sign,
}

#[derive(Debug, Clone, Copy)]
struct Token<'a> {
    kind: Kind,
    text: &'a str,
    line: usize,
}

/// Takes the text apart.
fn tokens(text: &str) -> Parsed<Vec<Token<'_>>> {
    let mut tokens = Vec::new();
    let (mut rest, mut line) = (text, 1);
    while let Some(c) = rest.chars().next() {
        let ends = |end: &str, from: usize| {
            let found = rest[from..].find(end);
            found.map(|at| from + at + end.len())
        };
        let word = |c: char| c.is_ascii_alphanumeric() || c == '_';
        let (kind, length) = if c.is_whitespace() {
            (None, c.len_utf8())
        } else if rest.starts_with("//") {
            (None, rest.find('\n').unwrap_or(rest.len()))
        } else if rest.starts_with("/*") {
            let end = ends("*/", 2);
            let end = end.ok_or_else(|| Problem::new(line, "a comment without an end"))?;
            (None, end)
        } else if c == '"' {
            (Some(Kind::Text), string_length(rest, line)?)
        } else if word(c) && !c.is_ascii_digit() {
            let length = rest.find(|c| !word(c)).unwrap_or(rest.len());
            (Some(Kind::Word), length)
        } else {
            match number_length(rest) {
                0 => (Some(Kind::Sign), c.len_utf8()),
                length => (Some(Kind::Number), length),
            }
        };
        let (token, after) = rest.split_at(length);
        if let Some(kind) = kind {
            let text = if kind == Kind::Text {
                &token[1..token.len() - 1]
            } else {
                token
            };
            tokens.push(Token { kind, text, line });
        }
        line += token.matches('\n').count();
        rest = after;
    }
    Ok(tokens)
}

/// With both quotes. One after a backslash doesn't end it.
fn string_length(text: &str, line: usize) -> Parsed<usize> {
    let mut escaped = false;
    for (at, c) in text.char_indices().skip(1) {
        match c {
            '"' if !escaped => return Ok(at + 1),
            '\\' => escaped = !escaped,
            _ => escaped = false,
        }
    }
    Err(Problem::new(line, "a text without an end"))
}

/// Of the number at the start: `10`, `-1.5e3` or `0x3C`. The unit may follow without a space.
fn number_length(text: &str) -> usize {
    let bytes = text.as_bytes();
    let digits = |from: usize| {
        let rest = bytes.get(from..).unwrap_or_default();
        rest.iter().take_while(|b| b.is_ascii_digit()).count()
    };
    if text.starts_with("0x") || text.starts_with("0X") {
        let hex = bytes[2..].iter().take_while(|b| b.is_ascii_hexdigit());
        return 2 + hex.count();
    }
    let sign = usize::from(matches!(bytes[0], b'-' | b'+'));
    let whole = digits(sign);
    let mut length = sign + whole;
    if bytes.get(length) == Some(&b'.') && whole + digits(length + 1) > 0 {
        length += 1 + digits(length + 1);
    } else if whole == 0 {
        return 0;
    }
    if matches!(bytes.get(length), Some(b'e' | b'E')) {
        let sign = usize::from(matches!(bytes.get(length + 1), Some(b'-' | b'+')));
        if digits(length + 1 + sign) > 0 {
            length += 1 + sign + digits(length + 1 + sign);
        }
    }
    length
}

struct Parser<'a> {
    tokens: Vec<Token<'a>>,
    at: usize,
}

pub(crate) fn read(text: &str, report: &mut Report) -> Result<Ldf> {
    let mut ldf = Ldf::default();
    let Some(tokens) = report.tolerate(tokens(text))? else {
        return Ok(ldf);
    };
    if !tokens.iter().any(|t| t.text == "LIN_description_file") {
        report.mistake(Problem::new(None, "this is no LDF file"))?;
    }
    let mut parser = Parser { tokens, at: 0 };
    while parser.peek().is_some() {
        let start = parser.at;
        let result = parser.section(&mut ldf, report)?;
        if report.tolerate(result)?.is_none() {
            parser.at = start;
            parser.skip();
            // A `}` that closes nothing
            parser.at += usize::from(parser.at == start);
        }
    }
    check(&ldf, report)?;
    Ok(ldf)
}

impl<'a> Parser<'a> {
    fn peek(&self) -> Option<Token<'a>> {
        self.tokens.get(self.at).copied()
    }

    fn problem(&self, text: impl Into<String>) -> Problem {
        // At the end, the last line there was.
        let token = self.peek().or_else(|| self.tokens.last().copied());
        Problem::new(token.map(|t| t.line), text)
    }

    fn expected(&self, what: &str) -> Problem {
        match self.peek() {
            Some(token) => self.problem(format!("`{}` instead of {what}", token.text)),
            None => self.problem(format!("the file ends instead of {what}")),
        }
    }

    fn is(&self, text: &str) -> bool {
        self.peek()
            .is_some_and(|t| t.kind != Kind::Text && t.text == text)
    }

    fn eat(&mut self, text: &str) -> bool {
        let found = self.is(text);
        self.at += usize::from(found);
        found
    }

    fn expect(&mut self, text: &str) -> Parsed<()> {
        if self.eat(text) {
            return Ok(());
        }
        Err(self.expected(&format!("`{text}`")))
    }

    fn take(&mut self, kind: Kind, what: &str) -> Parsed<&'a str> {
        match self.peek() {
            Some(token) if token.kind == kind => {
                self.at += 1;
                Ok(token.text)
            }
            _ => Err(self.expected(what)),
        }
    }

    fn name(&mut self) -> Parsed<String> {
        self.take(Kind::Word, "a name").map(str::to_owned)
    }

    fn text(&mut self) -> Parsed<String> {
        self.take(Kind::Text, "a text").map(str::to_owned)
    }

    fn int<T: TryFrom<i128>>(&mut self) -> Parsed<T> {
        let start = self.at;
        let text = self.take(Kind::Number, "a number")?;
        let value = prefixed(text).and_then(|value| T::try_from(value).ok());
        value.ok_or_else(|| {
            self.at = start;
            self.problem(format!("the number {text} is not possible here"))
        })
    }

    fn float(&mut self) -> Parsed<f64> {
        let start = self.at;
        let text = self.take(Kind::Number, "a number")?;
        #[allow(clippy::cast_precision_loss)]
        let value = float(text).or_else(|| prefixed(text).map(|value| value as f64));
        value.ok_or_else(|| {
            self.at = start;
            self.problem(format!("{text} is no number"))
        })
    }

    fn time(&mut self) -> Parsed<Duration> {
        let start = self.at;
        let nanos = (self.float()? * 1e6).round();
        if !(0.0..1e18).contains(&nanos) {
            self.at = start;
            return Err(self.problem("this time is not possible"));
        }
        self.expect("ms")?;
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)] // checked
        Ok(Duration::from_nanos(nanos as u64))
    }

    fn id(&mut self) -> Parsed<LinId> {
        let start = self.at;
        let raw = self.int()?;
        LinId::new(raw).map_err(|e| {
            self.at = start;
            self.problem(e.to_string())
        })
    }

    /// Names with commas between them, at least one.
    fn names(&mut self) -> Parsed<Vec<String>> {
        let mut names = vec![self.name()?];
        while self.eat(",") {
            names.push(self.name()?);
        }
        Ok(names)
    }

    /// The version may have quotes or not.
    fn version(&mut self) -> Parsed<String> {
        if let Some(Token {
            kind: Kind::Text, ..
        }) = self.peek()
        {
            return self.text();
        }
        let mut version = String::new();
        while let Some(token) = self.peek().filter(|t| t.text != ";") {
            version.push_str(token.text);
            self.at += 1;
        }
        Ok(version)
    }

    /// Goes to the end of a statement or block that has a mistake.
    fn skip(&mut self) {
        let mut depth = 0_usize;
        while let Some(token) = self.peek() {
            let sign = (token.kind == Kind::Sign).then_some(token.text);
            match (sign, depth) {
                // The end of the block that this is in.
                (Some("}"), 0) => return,
                (Some("}"), _) => depth -= 1,
                (Some("{"), _) => depth += 1,
                _ => {}
            }
            self.at += 1;
            if depth == 0 && matches!(sign, Some(";" | "}")) {
                return;
            }
        }
    }

    /// Everything up to `}`. What has a mistake is left out.
    fn block<T>(
        &mut self,
        report: &mut Report,
        entry: impl Fn(&mut Self) -> Parsed<T>,
    ) -> Result<Parsed<Vec<T>>> {
        if let Err(problem) = self.expect("{") {
            return Ok(Err(problem));
        }
        let mut entries = Vec::new();
        while !self.eat("}") {
            if self.peek().is_none() {
                return Ok(Err(self.expected("`}`")));
            }
            let start = self.at;
            let parsed = entry(self);
            if let Some(entry) = report.tolerate(parsed)? {
                entries.push(entry);
            } else {
                self.at = start;
                self.skip();
            }
        }
        Ok(Ok(entries))
    }

    /// The same, in an entry of another block.
    fn list<T>(&mut self, entry: impl Fn(&mut Self) -> Parsed<T>) -> Parsed<Vec<T>> {
        self.expect("{")?;
        let mut entries = Vec::new();
        while !self.eat("}") {
            entries.push(entry(self)?);
        }
        Ok(entries)
    }

    fn section(&mut self, ldf: &mut Ldf, report: &mut Report) -> Result<Parsed<()>> {
        macro_rules! block {
            ($list:ident, $entry:expr) => {
                match self.block(report, $entry)? {
                    Ok(entries) => ldf.$list.extend(entries),
                    Err(problem) => return Ok(Err(problem)),
                }
            };
        }
        let Some(name) = self.peek().filter(|t| t.kind == Kind::Word) else {
            return Ok(Err(self.expected("a section")));
        };
        self.at += 1;
        match name.text {
            "Signals" => block!(signals, Self::signal),
            "Diagnostic_signals" => block!(diagnostic_signals, Self::diagnostic_signal),
            "Frames" => block!(frames, Self::frame),
            "Diagnostic_frames" => block!(diagnostic_frames, Self::diagnostic_frame),
            "Sporadic_frames" => block!(sporadic_frames, Self::sporadic_frame),
            "Event_triggered_frames" => block!(event_triggered_frames, Self::event_frame),
            "Diagnostic_addresses" => block!(diagnostic_addresses, |p| {
                let name = p.name()?;
                p.expect(":")?;
                let address = p.int()?;
                p.expect(";").map(|()| (name, address))
            }),
            "Node_attributes" => block!(node_attributes, Self::node),
            "Schedule_tables" => block!(schedules, Self::schedule),
            "Signal_groups" => block!(signal_groups, Self::group),
            "Signal_encoding_types" => block!(encodings, Self::encoding),
            "Signal_representation" => block!(representations, |p| {
                let encoding = p.name()?;
                p.expect(":")?;
                let signals = p.names()?;
                p.expect(";").map(|()| Representation { encoding, signals })
            }),
            "composite" => block!(compositions, Self::configuration),
            "Nodes" => {
                let nodes = self.block(report, |p| {
                    let name = p.name()?;
                    p.expect(":")?;
                    match name.as_str() {
                        "Master" => p.master().map(|master| (Some(master), Vec::new())),
                        "Slaves" => {
                            let slaves = if p.is(";") { Vec::new() } else { p.names()? };
                            p.expect(";").map(|()| (None, slaves))
                        }
                        _ => Err(p.problem(format!("nodes can't be `{name}`"))),
                    }
                })?;
                match nodes {
                    Ok(nodes) => {
                        for (master, slaves) in nodes {
                            ldf.master = master.unwrap_or_else(|| ldf.master.clone());
                            ldf.slaves.extend(slaves);
                        }
                    }
                    Err(problem) => return Ok(Err(problem)),
                }
            }
            _ => return Ok(self.head(name, ldf)),
        }
        Ok(Ok(()))
    }

    /// Statements outside of blocks.
    fn head(&mut self, name: Token<'_>, ldf: &mut Ldf) -> Parsed<()> {
        match name.text {
            "LIN_description_file" => {}
            "LIN_sig_byte_order_big_endian" => ldf.byte_order = Some(ByteOrder::BigEndian),
            "LIN_sig_byte_order_little_endian" => ldf.byte_order = Some(ByteOrder::LittleEndian),
            other => {
                if !self.eat("=") {
                    return Err(Problem::new(
                        name.line,
                        format!("there is no section `{other}`"),
                    ));
                }
                match other {
                    "LIN_protocol_version" => ldf.protocol_version = self.version()?,
                    "LIN_language_version" => ldf.language_version = self.version()?,
                    "LDF_file_revision" => ldf.file_revision = Some(self.text()?),
                    "Channel_name" => ldf.channel_name = Some(self.text()?),
                    "LIN_speed" => {
                        let start = self.at;
                        let speed = (self.float()? * 1000.0).round();
                        if !(1.0..=1e6).contains(&speed) {
                            self.at = start;
                            return Err(self.problem("this speed is not possible"));
                        }
                        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                        let speed = speed as u32; // checked
                        ldf.baudrate = speed;
                        self.expect("kbps")?;
                    }
                    _ => {
                        return Err(Problem::new(
                            name.line,
                            format!("there is no setting `{other}`"),
                        ));
                    }
                }
            }
        }
        self.expect(";")
    }

    fn master(&mut self) -> Parsed<LdfMaster> {
        let name = self.name()?;
        self.expect(",")?;
        let time_base = self.time()?;
        self.expect(",")?;
        let mut master = LdfMaster {
            name,
            time_base,
            jitter: self.time()?,
            ..LdfMaster::default()
        };
        if self.eat(",") {
            master.header_bits = Some(self.int()?);
            self.expect("bits")?;
            self.expect(",")?;
            master.response_tolerance = Some(self.float()?);
            self.expect("%")?;
        }
        self.expect(";").map(|()| master)
    }

    fn configuration(&mut self) -> Parsed<LdfConfiguration> {
        self.expect("configuration")?;
        let name = self.name()?;
        let devices = self.list(|p| {
            let name = p.name()?;
            p.expect("{")?;
            let nodes = p.names()?;
            // Some files have a semicolon.
            p.eat(";");
            p.expect("}").map(|()| (name, nodes))
        })?;
        Ok(LdfConfiguration { name, devices })
    }

    /// The name, width and initial value.
    fn signal_head(&mut self) -> Parsed<LdfSignal> {
        let name = self.name()?;
        self.expect(":")?;
        let start = self.at;
        let width = self.int()?;
        self.expect(",")?;
        let initial = if self.eat("{") {
            let mut bytes = vec![self.int()?];
            while self.eat(",") {
                bytes.push(self.int()?);
            }
            self.expect("}")?;
            Initial::Bytes(bytes)
        } else {
            Initial::Number(self.int()?)
        };
        let possible = match &initial {
            Initial::Number(value) => {
                (1..=64).contains(&width) && value.checked_shr(width).unwrap_or(0) == 0
            }
            Initial::Bytes(bytes) => {
                bytes.len() <= LIN_MAX_LEN && width as usize == 8 * bytes.len()
            }
        };
        if !possible {
            self.at = start;
            let text =
                format!("the signal `{name}` can't have {width} bits and this initial value");
            return Err(self.problem(text));
        }
        Ok(LdfSignal {
            initial,
            ..LdfSignal::new(name, width, "")
        })
    }

    fn signal(&mut self) -> Parsed<LdfSignal> {
        let mut signal = self.signal_head()?;
        self.expect(",")?;
        let mut nodes = self.names()?;
        signal.publisher = nodes.remove(0);
        signal.subscribers = nodes;
        self.expect(";").map(|()| signal)
    }

    fn diagnostic_signal(&mut self) -> Parsed<LdfSignal> {
        let signal = self.signal_head()?;
        self.expect(";").map(|()| signal)
    }

    /// `name, 8;` in blocks of signals.
    fn position(&mut self) -> Parsed<(String, u32)> {
        let name = self.name()?;
        self.expect(",")?;
        let bit = self.int()?;
        self.expect(";").map(|()| (name, bit))
    }

    fn frame(&mut self) -> Parsed<LdfFrame> {
        let name = self.name()?;
        self.expect(":")?;
        let id = self.id()?;
        self.expect(",")?;
        let publisher = self.name()?;
        let mut size = None;
        if self.eat(",") {
            let start = self.at;
            let length: u8 = self.int()?;
            if !(1..=8).contains(&length) {
                self.at = start;
                return Err(self.problem("a frame has 1 to 8 bytes"));
            }
            size = Some(length);
        }
        Ok(LdfFrame {
            name,
            id,
            publisher,
            size,
            signals: self.list(Self::position)?,
        })
    }

    fn diagnostic_frame(&mut self) -> Parsed<LdfFrame> {
        let name = self.name()?;
        self.expect(":")?;
        let id = self.id()?;
        Ok(LdfFrame {
            name,
            id,
            publisher: String::new(),
            size: None,
            signals: self.list(Self::position)?,
        })
    }

    fn sporadic_frame(&mut self) -> Parsed<SporadicFrame> {
        let name = self.name()?;
        self.expect(":")?;
        let frames = self.names()?;
        self.expect(";").map(|()| SporadicFrame { name, frames })
    }

    fn event_frame(&mut self) -> Parsed<EventTriggeredFrame> {
        let name = self.name()?;
        self.expect(":")?;
        let mut collision_schedule = None;
        if self.peek().is_some_and(|t| t.kind == Kind::Word) {
            collision_schedule = Some(self.name()?);
            self.expect(",")?;
        }
        let id = self.id()?;
        self.expect(",")?;
        let frames = self.names()?;
        self.expect(";").map(|()| EventTriggeredFrame {
            name,
            id,
            collision_schedule,
            frames,
        })
    }

    fn node(&mut self) -> Parsed<NodeAttributes> {
        let mut node = NodeAttributes {
            name: self.name()?,
            ..NodeAttributes::default()
        };
        self.expect("{")?;
        while !self.eat("}") {
            let start = self.at;
            let attribute = self.name()?;
            if attribute == "configurable_frames" {
                node.configurable_frames = self.list(|p| {
                    let name = p.name()?;
                    let message = if p.eat("=") { Some(p.int()?) } else { None };
                    p.expect(";").map(|()| (name, message))
                })?;
                continue;
            }
            self.expect("=")?;
            match attribute.as_str() {
                "LIN_protocol" => node.protocol = Some(self.version()?),
                "configured_NAD" => node.configured_nad = Some(self.int()?),
                "initial_NAD" => node.initial_nad = Some(self.int()?),
                "product_id" => {
                    let supplier = self.int()?;
                    self.expect(",")?;
                    let function = self.int()?;
                    let variant = if self.eat(",") {
                        Some(self.int()?)
                    } else {
                        None
                    };
                    node.product_id = Some((supplier, function, variant));
                }
                "response_error" => node.response_error = Some(self.name()?),
                "fault_state_signals" => node.fault_state_signals = self.names()?,
                "P2_min" => node.p2_min = Some(self.time()?),
                "ST_min" => node.st_min = Some(self.time()?),
                "N_As_timeout" => node.n_as_timeout = Some(self.time()?),
                "N_Cr_timeout" => node.n_cr_timeout = Some(self.time()?),
                "wakeup_time" => node.wakeup_time = Some(self.time()?),
                "poweron_time" => node.poweron_time = Some(self.time()?),
                "response_tolerance" => {
                    node.response_tolerance = Some(self.float()?);
                    self.expect("%")?;
                }
                other => {
                    self.at = start;
                    return Err(self.problem(format!("nodes have no `{other}`")));
                }
            }
            self.expect(";")?;
        }
        Ok(node)
    }

    fn schedule(&mut self) -> Parsed<LdfSchedule> {
        let name = self.name()?;
        let slots = self.list(|p| {
            let command = p.command()?;
            p.expect("delay")?;
            let delay = p.time()?;
            p.expect(";").map(|()| (command, delay))
        })?;
        Ok(LdfSchedule { name, slots })
    }

    fn bytes<const N: usize>(&mut self) -> Parsed<[u8; N]> {
        let mut bytes = [0; N];
        for (i, byte) in bytes.iter_mut().enumerate() {
            if i > 0 {
                self.expect(",")?;
            }
            *byte = self.int()?;
        }
        Ok(bytes)
    }

    fn command(&mut self) -> Parsed<LdfCommand> {
        let name = self.name()?;
        match name.as_str() {
            "MasterReq" => return Ok(LdfCommand::MasterRequest),
            "SlaveResp" => return Ok(LdfCommand::SlaveResponse),
            _ => {}
        }
        if !self.eat("{") {
            return Ok(LdfCommand::Frame(name));
        }
        let command = match name.as_str() {
            "AssignNAD" => LdfCommand::AssignNad(self.name()?),
            "ConditionalChangeNAD" => LdfCommand::ConditionalChangeNad(self.bytes()?),
            "DataDump" => {
                let node = self.name()?;
                self.expect(",")?;
                LdfCommand::DataDump(node, self.bytes()?)
            }
            "SaveConfiguration" => LdfCommand::SaveConfiguration(self.name()?),
            "AssignFrameIdRange" => {
                let node = self.name()?;
                self.expect(",")?;
                let first = self.int()?;
                let ids = if self.eat(",") {
                    Some(self.bytes()?)
                } else {
                    None
                };
                LdfCommand::AssignFrameIdRange(node, first, ids)
            }
            "AssignFrameId" | "UnassignFrameId" => {
                let node = self.name()?;
                self.expect(",")?;
                let frame = self.name()?;
                if name == "AssignFrameId" {
                    LdfCommand::AssignFrameId(node, frame)
                } else {
                    LdfCommand::UnassignFrameId(node, frame)
                }
            }
            "FreeFormat" => LdfCommand::FreeFormat(self.bytes()?),
            _ => return Err(self.problem(format!("schedules have no command `{name}`"))),
        };
        self.expect("}").map(|()| command)
    }

    fn group(&mut self) -> Parsed<SignalGroup> {
        let name = self.name()?;
        self.expect(":")?;
        Ok(SignalGroup {
            name,
            width: self.int()?,
            signals: self.list(Self::position)?,
        })
    }

    fn encoding(&mut self) -> Parsed<Encoding> {
        let name = self.name()?;
        let values = self.list(|p| {
            let start = p.at;
            let value = match p.name()?.as_str() {
                "logical_value" => {
                    p.expect(",")?;
                    let value = p.int()?;
                    let text = if p.eat(",") { Some(p.text()?) } else { None };
                    EncodingValue::Logical(value, text)
                }
                "physical_value" => {
                    p.expect(",")?;
                    let minimum = p.int()?;
                    p.expect(",")?;
                    let maximum = p.int()?;
                    p.expect(",")?;
                    let scale = p.float()?;
                    p.expect(",")?;
                    let offset = p.float()?;
                    EncodingValue::Physical(PhysicalRange {
                        minimum,
                        maximum,
                        scale,
                        offset,
                        unit: if p.eat(",") { Some(p.text()?) } else { None },
                    })
                }
                "bcd_value" => EncodingValue::Bcd,
                "ascii_value" => EncodingValue::Ascii,
                other => {
                    p.at = start;
                    return Err(p.problem(format!("encodings have no `{other}`")));
                }
            };
            p.expect(";").map(|()| value)
        })?;
        Ok(Encoding { name, values })
    }
}

/// Finds names that aren't there, and signals that don't fit into their frames.
fn check(ldf: &Ldf, report: &mut Report) -> Result<()> {
    let mut problems = Vec::new();
    let signals: HashSet<&str> = ldf.signals.iter().map(|s| s.name.as_str()).collect();
    let frames: HashSet<&str> = ldf.frames.iter().map(|f| f.name.as_str()).collect();
    let mut need = |names: &HashSet<&str>, name: &str, kind: &str, of: &str| {
        if !names.contains(name) {
            problems.push(format!("`{of}` has the {kind} `{name}`, which isn't there"));
        }
    };
    for frame in &ldf.frames {
        for (signal, _) in &frame.signals {
            need(&signals, signal, "signal", &frame.name);
        }
    }
    for frame in &ldf.sporadic_frames {
        for name in &frame.frames {
            need(&frames, name, "frame", &frame.name);
        }
    }
    for frame in &ldf.event_triggered_frames {
        for name in &frame.frames {
            need(&frames, name, "frame", &frame.name);
        }
    }
    let encodings: HashSet<&str> = ldf.encodings.iter().map(|e| e.name.as_str()).collect();
    for representation in &ldf.representations {
        let encoding = representation.encoding.as_str();
        need(&encodings, encoding, "encoding", "Signal_representation");
        for signal in &representation.signals {
            need(&signals, signal, "signal", encoding);
        }
    }
    let mut slots = frames;
    slots.extend(ldf.sporadic_frames.iter().map(|f| f.name.as_str()));
    slots.extend(ldf.event_triggered_frames.iter().map(|f| f.name.as_str()));
    slots.extend(ldf.diagnostic_frames.iter().map(|f| f.name.as_str()));
    for schedule in &ldf.schedules {
        for (command, _) in &schedule.slots {
            if let LdfCommand::Frame(name) = command {
                need(&slots, name, "frame", &schedule.name);
            }
        }
    }
    for problem in problems {
        report.mistake(Problem::new(None, problem))?;
    }
    Ok(())
}
