//! Reads DBC files.

use std::collections::HashMap;
use std::time::Duration;

use canbus_core::{Id, id};

use super::lexer::{Kind, Token, tokens};
use super::{
    CYCLE_TIME, EXTENDED, FRAME_FORMAT, FRAME_FORMATS, LONG_MESSAGE, LONG_NODE, LONG_SIGNAL,
    NO_MESSAGE, NOBODY, OTHER_STATEMENTS, SPN, START_VALUE, is_statement,
};
use crate::attributes::{
    AttributeDefinition, AttributeOwner, AttributeType, AttributeValue, Attributes,
};
use crate::database::{BusDef, Contents, Node};
use crate::error::{Problem, Report, Result};
use crate::message::MessageDef;
use crate::number::{float, int, whole};
use crate::signal::{ByteOrder, Choices, Multiplexer, Signal, ValueType};

type Parsed<T> = std::result::Result<T, Problem>;

pub(crate) fn read(text: &str, report: &mut Report) -> Result<Contents> {
    let tokens = tokens(text, report)?;
    let mut reader = Reader {
        text,
        tokens: &tokens,
        at: 0,
        file: File::default(),
    };
    while let Some(token) = reader.tokens.get(reader.at) {
        let start = reader.at;
        let result = reader.statement(report);
        if report.tolerate(result)?.is_none() {
            // Go on with the next statement that begins a line.
            reader.at = reader.at.max(start + 1);
            while let Some(token) = reader.tokens.get(reader.at) {
                if token.first && matches!(token.kind, Kind::Word(word) if is_statement(word)) {
                    break;
                }
                reader.at += 1;
            }
        }
        debug_assert!(reader.at > start, "{token:?} was not used");
    }
    reader.file.finish(report)
}

/// What a statement is about.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
enum Object {
    Database,
    Node(String),
    Message(u32),
    Signal(u32, String),
}

/// How a signal of `SG_` is marked.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
struct Mark {
    /// `M`: others depend on it.
    is_multiplexer: bool,
    /// `m3`: it is there for this value.
    value: Option<u64>,
}

struct ReadMessage {
    raw_id: u32,
    line: usize,
    def: MessageDef,
    marks: Vec<Mark>,
}

/// The statements, before they are put together.
#[derive(Default)]
struct File {
    contents: Contents,
    messages: Vec<ReadMessage>,
    /// The index of each message.
    by_id: HashMap<u32, usize>,
    comments: Vec<(usize, Object, String)>,
    defaults: Vec<(usize, String, AttributeValue)>,
    attributes: Vec<(usize, String, Object, AttributeValue)>,
    choices: Vec<(usize, u32, String, Choices)>,
    float_types: Vec<(usize, u32, String)>,
    senders: Vec<(usize, u32, Vec<String>)>,
    multiplexed: Vec<(usize, u32, String, Multiplexer)>,
}

struct Reader<'a> {
    text: &'a str,
    tokens: &'a [Token<'a>],
    at: usize,
    file: File,
}

impl<'a> Reader<'a> {
    fn peek(&self) -> Option<&'a Kind<'a>> {
        self.tokens.get(self.at).map(|token| &token.kind)
    }

    fn line(&self) -> usize {
        let token = self.tokens.get(self.at).or(self.tokens.last());
        token.map_or(1, |token| token.line)
    }

    fn expected(&self, what: &str) -> Problem {
        let found = match self.tokens.get(self.at) {
            Some(token) => {
                let text = &self.text[token.start..token.end];
                let short: String = text.chars().take(40).collect();
                format!("`{short}`")
            }
            None => "the end of the file".into(),
        };
        Problem::new(self.line(), format!("expected {what}, not {found}"))
    }

    fn mark(&mut self, mark: char) -> Parsed<()> {
        if self.accept(mark) {
            Ok(())
        } else {
            Err(self.expected(&format!("`{mark}`")))
        }
    }

    fn accept(&mut self, mark: char) -> bool {
        let found = self.peek() == Some(&Kind::Mark(mark));
        self.at += usize::from(found);
        found
    }

    fn word(&mut self, what: &str) -> Parsed<&'a str> {
        match self.peek() {
            Some(Kind::Word(word)) => {
                self.at += 1;
                Ok(word)
            }
            _ => Err(self.expected(what)),
        }
    }

    fn accept_word(&mut self, word: &str) -> bool {
        let found = matches!(self.peek(), Some(Kind::Word(found)) if *found == word);
        self.at += usize::from(found);
        found
    }

    fn digits(&mut self, what: &str) -> Parsed<&'a str> {
        match self.peek() {
            Some(Kind::Number(number)) => {
                self.at += 1;
                Ok(number)
            }
            _ => Err(self.expected(what)),
        }
    }

    fn int<T: TryFrom<i128>>(&mut self, what: &str) -> Parsed<T> {
        let value = self.digits(what)?;
        int(value).ok_or_else(|| {
            self.at -= 1;
            self.expected(what)
        })
    }

    fn float(&mut self, what: &str) -> Parsed<f64> {
        let value = self.digits(what)?;
        float(value).ok_or_else(|| {
            self.at -= 1;
            self.expected(what)
        })
    }

    /// A limit, which can be larger than an `f64` for signals with many bits.
    fn limit(&mut self, what: &str) -> Parsed<f64> {
        let digits = self.digits(what)?.parse::<f64>();
        let limit = digits.ok().filter(|limit| !limit.is_nan());
        let limit = limit.ok_or_else(|| {
            self.at -= 1;
            self.expected(what)
        })?;
        Ok(limit.clamp(f64::MIN, f64::MAX))
    }

    fn quoted(&mut self, what: &str) -> Parsed<String> {
        match self.peek() {
            Some(Kind::Text(text)) => {
                self.at += 1;
                Ok(text.clone())
            }
            _ => Err(self.expected(what)),
        }
    }

    /// Names with commas between them, except for the one that stands for nobody.
    fn nodes(&mut self) -> Vec<String> {
        let mut nodes = Vec::new();
        loop {
            while self.accept(',') {}
            let token = self.tokens.get(self.at);
            match token.map(|token| (&token.kind, token.first)) {
                Some((Kind::Word(name), false)) => {
                    if *name != NOBODY {
                        nodes.push((*name).to_owned());
                    }
                    self.at += 1;
                }
                _ => return nodes,
            }
        }
    }

    #[allow(clippy::too_many_lines)] // a list
    fn statement(&mut self, report: &mut Report) -> Parsed<()> {
        let (start, line) = (self.at, self.line());
        match self.word("a statement")? {
            "VERSION" => self.file.contents.version = Some(self.quoted("the version")?),
            "NS_" => {
                // The names of statements, up to the next one that has a colon.
                self.mark(':')?;
                while self.at < self.tokens.len()
                    && self.tokens.get(self.at + 1).map(|t| &t.kind) != Some(&Kind::Mark(':'))
                {
                    self.at += 1;
                }
            }
            "BS_" => {
                self.mark(':')?;
                while self.tokens.get(self.at).is_some_and(|token| !token.first) {
                    self.at += 1; // bit timing, which nobody uses
                }
            }
            "BU_" => {
                self.mark(':')?;
                while let Some(Kind::Word(name)) = self.peek() {
                    if is_statement(name) {
                        break;
                    }
                    self.at += 1;
                    if *name != NOBODY {
                        self.file.contents.nodes.push(Node::new(*name));
                    }
                }
            }
            "VAL_TABLE_" => {
                let name = self.word("the name of a value table")?.to_owned();
                let choices = self.choices()?;
                self.file.contents.value_tables.push((name, choices));
            }
            "BO_" => self.message(line, report)?,
            "SG_" => {
                return Err(Problem::new(line, "a signal without a message"));
            }
            "BO_TX_BU_" => {
                let id = self.int("an identifier")?;
                self.mark(':')?;
                let nodes = self.nodes();
                self.mark(';')?;
                self.file.senders.push((line, id, nodes));
            }
            "CM_" => {
                if self.accept_word("EV_") {
                    return self.keep(start);
                }
                let object = self.object()?;
                let text = self.quoted("a comment")?;
                self.mark(';')?;
                self.file.comments.push((line, object, text));
            }
            "BA_DEF_" => {
                let definition = self.definition()?;
                self.file.contents.definitions.push(definition);
            }
            "BA_DEF_DEF_" => {
                let name = self.quoted("the name of an attribute")?;
                let value = self.attribute_value()?;
                self.mark(';')?;
                self.file.defaults.push((line, name, value));
            }
            "BA_" => {
                let name = self.quoted("the name of an attribute")?;
                if self.accept_word("EV_") {
                    return self.keep(start);
                }
                let object = self.object()?;
                let value = self.attribute_value()?;
                self.mark(';')?;
                self.file.attributes.push((line, name, object, value));
            }
            "VAL_" => {
                if let Some(Kind::Word(_)) = self.peek() {
                    return self.keep(start); // of an environment variable
                }
                let id = self.int("an identifier")?;
                let signal = self.word("the name of a signal")?.to_owned();
                let choices = self.choices()?;
                self.file.choices.push((line, id, signal, choices));
            }
            "SIG_VALTYPE_" => {
                let id = self.int("an identifier")?;
                let signal = self.word("the name of a signal")?.to_owned();
                self.accept(':');
                let kind: u8 = self.int("0, 1 or 2")?;
                self.mark(';')?;
                if kind != 0 {
                    self.file.float_types.push((line, id, signal));
                }
            }
            "SG_MUL_VAL_" => {
                let id = self.int("an identifier")?;
                let signal = self.word("the name of a signal")?.to_owned();
                let multiplexer = self.word("the name of a multiplexer")?.to_owned();
                let mut values = Vec::new();
                while !self.accept(';') {
                    let from: u64 = self.int("a value")?;
                    // `5-7` has a number with a sign in it.
                    self.accept('-');
                    let to = self.digits("a range of values")?.trim_start_matches('-');
                    let to = int(to).ok_or_else(|| self.expected("a range of values"))?;
                    values.push(from..=to);
                    self.accept(',');
                }
                let multiplexer = Multiplexer {
                    signal: multiplexer,
                    values,
                };
                self.file.multiplexed.push((line, id, signal, multiplexer));
            }
            word if OTHER_STATEMENTS.contains(&word) => return self.keep(start),
            word => return Err(Problem::new(line, format!("unknown statement `{word}`"))),
        }
        Ok(())
    }

    /// Keeps the text of the statement that began there.
    fn keep(&mut self, start: usize) -> Parsed<()> {
        while !self.accept(';') {
            if self.at == self.tokens.len() {
                return Err(self.expected("`;`"));
            }
            self.at += 1;
        }
        let text = &self.text[self.tokens[start].start..self.tokens[self.at - 1].end];
        self.file.contents.other_statements.push(text.to_owned());
        Ok(())
    }

    fn object(&mut self) -> Parsed<Object> {
        Ok(if self.accept_word("BU_") {
            Object::Node(self.word("the name of a node")?.to_owned())
        } else if self.accept_word("BO_") {
            Object::Message(self.int("an identifier")?)
        } else if self.accept_word("SG_") {
            let id = self.int("an identifier")?;
            Object::Signal(id, self.word("the name of a signal")?.to_owned())
        } else {
            Object::Database
        })
    }

    fn choices(&mut self) -> Parsed<Choices> {
        let mut choices = Choices::new();
        while !self.accept(';') {
            let value: i128 = self.int("a value or `;`")?;
            choices.insert(value, self.quoted("the name of a value")?);
        }
        Ok(choices)
    }

    fn attribute_value(&mut self) -> Parsed<AttributeValue> {
        if let Some(Kind::Text(text)) = self.peek() {
            self.at += 1;
            return Ok(AttributeValue::Text(text.clone()));
        }
        let text = self.digits("a value")?;
        if let Some(value) = text.parse().ok().map(AttributeValue::Int) {
            return Ok(value);
        }
        let value = float(text).map(AttributeValue::Float);
        value.ok_or_else(|| self.expected("a value"))
    }

    fn definition(&mut self) -> Parsed<AttributeDefinition> {
        let owners = [
            ("BU_", AttributeOwner::Node),
            ("BO_", AttributeOwner::Message),
            ("SG_", AttributeOwner::Signal),
            ("EV_", AttributeOwner::Environment),
        ];
        let owner = owners.into_iter().find(|(word, _)| self.accept_word(word));
        let name = self.quoted("the name of an attribute")?;
        let line = self.line();
        // The limits can be missing.
        let limits = |reader: &mut Self| -> Parsed<(f64, f64)> {
            if reader.peek() == Some(&Kind::Mark(';')) {
                return Ok((0.0, 0.0));
            }
            Ok((reader.limit("a limit")?, reader.limit("a limit")?))
        };
        #[allow(clippy::cast_possible_truncation)] // saturates
        let value_type = match self.word("the type of an attribute")? {
            "INT" => {
                let (min, max) = limits(self)?;
                AttributeType::Int(min as i64, max as i64)
            }
            "HEX" => {
                let (min, max) = limits(self)?;
                AttributeType::Hex(min as i64, max as i64)
            }
            "FLOAT" => {
                let (min, max) = limits(self)?;
                AttributeType::Float(min, max)
            }
            "STRING" => AttributeType::Text,
            "ENUM" => {
                let mut choices = Vec::new();
                while let Some(Kind::Text(choice)) = self.peek() {
                    choices.push(choice.clone());
                    self.at += 1;
                    self.accept(',');
                }
                AttributeType::Enum(choices)
            }
            other => {
                return Err(Problem::new(
                    line,
                    format!("unknown type of attribute `{other}`"),
                ));
            }
        };
        self.mark(';')?;
        Ok(AttributeDefinition {
            name,
            owner: owner.map_or(AttributeOwner::Database, |(_, owner)| owner),
            value_type,
            default: None,
        })
    }

    fn message(&mut self, line: usize, report: &mut Report) -> Parsed<()> {
        let raw_id: u32 = self.int("an identifier")?;
        let name = self.word("the name of a message")?.to_owned();
        self.mark(':')?;
        let length = self.int("the length of a message")?;
        let senders = self.nodes();
        let mut signals = Vec::new();
        let mut marks = Vec::new();
        while self.accept_word("SG_") {
            let line = self.line();
            match self.signal() {
                Ok((signal, mark)) => {
                    signals.push(signal);
                    marks.push(mark);
                }
                Err(problem) if report.strict => return Err(problem),
                Err(problem) => {
                    report.warnings.push(problem);
                    while self
                        .tokens
                        .get(self.at)
                        .is_some_and(|t| !t.first || t.line == line)
                    {
                        self.at += 1;
                    }
                }
            }
        }
        if name == NO_MESSAGE {
            if !signals.is_empty() {
                report.warn(line, "signals that belong to no message are left out");
            }
            return Ok(());
        }
        let raw = raw_id & !EXTENDED;
        let is_extended = raw_id & EXTENDED != 0;
        let id: Id = match u16::try_from(raw) {
            Ok(raw) if !is_extended && raw <= 0x7FF => id::standard(raw),
            _ if is_extended || !report.strict => id::extended(raw),
            _ => id::standard(u16::MAX),
        }
        .map_err(|_| {
            Problem::new(
                line,
                format!("`{name}` has the impossible identifier {raw}"),
            )
        })?;
        if !is_extended && raw > 0x7FF {
            report.warn(
                line,
                format!("the identifier of `{name}` is taken for an extended one"),
            );
        }
        let mut def = MessageDef::new(name, id, length);
        def.senders = senders;
        def.signals = signals;
        self.file
            .by_id
            .entry(raw_id)
            .or_insert(self.file.messages.len());
        self.file.messages.push(ReadMessage {
            raw_id,
            line,
            def,
            marks,
        });
        Ok(())
    }

    fn signal(&mut self) -> Parsed<(Signal, Mark)> {
        let name = self.word("the name of a signal")?.to_owned();
        let mut mark = Mark::default();
        if let Some(Kind::Word(word)) = self.peek() {
            let digits = word.strip_prefix('m').unwrap_or("");
            let digits = digits.strip_suffix('M').unwrap_or(digits);
            mark.is_multiplexer = word.ends_with('M');
            mark.value = digits.parse().ok();
            if mark.value.is_none() && *word != "M" {
                return Err(self.expected("`M`, or `m` and a number"));
            }
            self.at += 1;
        }
        self.mark(':')?;
        let start = self.int("the start of a signal")?;
        self.mark('|')?;
        let length = self.int("the length of a signal")?;
        self.mark('@')?;
        let mut signal = Signal::new(name, start, length);
        signal.byte_order = match self.digits("0 or 1")? {
            "0" => ByteOrder::BigEndian,
            "1" => ByteOrder::LittleEndian,
            _ => {
                self.at -= 1;
                return Err(self.expected("0 or 1"));
            }
        };
        signal.value_type = if self.accept('-') {
            ValueType::Signed
        } else {
            self.mark('+')?;
            ValueType::Unsigned
        };
        signal.is_multiplexer = mark.is_multiplexer;
        self.mark('(')?;
        signal.scale = self.float("a factor")?;
        self.mark(',')?;
        signal.offset = self.float("an offset")?;
        self.mark(')')?;
        self.mark('[')?;
        let minimum = self.limit("a minimum")?;
        self.mark('|')?;
        let maximum = self.limit("a maximum")?;
        self.mark(']')?;
        // Both are 0 if there are none.
        if minimum != 0.0 || maximum != 0.0 {
            (signal.minimum, signal.maximum) = (Some(minimum), Some(maximum));
        }
        signal.unit = Some(self.quoted("a unit")?).filter(|unit| !unit.is_empty());
        signal.receivers = self.nodes();
        Ok((signal, mark))
    }
}

/// The text of an enumeration's value, which files have by its number.
fn resolve(value: AttributeValue, value_type: &AttributeType) -> AttributeValue {
    match (value_type, value) {
        (AttributeType::Enum(choices), AttributeValue::Int(index)) => {
            let choice = usize::try_from(index).ok().and_then(|i| choices.get(i));
            choice.map_or(AttributeValue::Int(index), |c| {
                AttributeValue::Text(c.clone())
            })
        }
        #[allow(clippy::cast_precision_loss)]
        (AttributeType::Float(..), AttributeValue::Int(value)) => {
            AttributeValue::Float(value as f64)
        }
        #[allow(clippy::cast_possible_truncation)] // checked
        (AttributeType::Int(..) | AttributeType::Hex(..), AttributeValue::Float(value))
            if value.fract() == 0.0 && value.abs() < 9e18 =>
        {
            AttributeValue::Int(value as i64)
        }
        (
            AttributeType::Int(..) | AttributeType::Hex(..) | AttributeType::Float(..),
            AttributeValue::Text(text),
        ) => match (text.parse(), float(&text)) {
            (Ok(value), _) => resolve(AttributeValue::Int(value), value_type),
            (_, Some(value)) => AttributeValue::Float(value),
            _ => AttributeValue::Text(text),
        },
        (AttributeType::Text, AttributeValue::Int(value)) => {
            AttributeValue::Text(value.to_string())
        }
        (AttributeType::Text, AttributeValue::Float(value)) => {
            AttributeValue::Text(value.to_string())
        }
        (_, value) => value,
    }
}

impl File {
    fn message(&mut self, line: usize, id: u32, report: &mut Report) -> Option<&mut ReadMessage> {
        let Some(&at) = self.by_id.get(&id) else {
            if id != 0xC000_0000 {
                report.warn(line, format!("there is no message {id}"));
            }
            return None;
        };
        self.messages.get_mut(at)
    }

    fn signal(
        &mut self,
        line: usize,
        id: u32,
        name: &str,
        report: &mut Report,
    ) -> Option<&mut Signal> {
        let message = self.message(line, id, report)?;
        let found = message.def.signals.iter().position(|s| s.name == name);
        let Some(at) = found else {
            let text = format!("the message `{}` has no signal `{name}`", message.def.name);
            report.warn(line, text);
            return None;
        };
        message.def.signals.get_mut(at)
    }

    fn node(&mut self, line: usize, name: &str, report: &mut Report) -> Option<&mut Node> {
        let node = self.contents.nodes.iter_mut().find(|n| n.name == name);
        if node.is_none() && name != NOBODY {
            report.warn(line, format!("there is no node `{name}`"));
        }
        node
    }

    /// Puts the statements together.
    fn finish(mut self, report: &mut Report) -> Result<Contents> {
        for (line, id, senders) in std::mem::take(&mut self.senders) {
            if let Some(message) = self.message(line, id, report) {
                for sender in senders {
                    if !message.def.senders.contains(&sender) {
                        message.def.senders.push(sender);
                    }
                }
            }
        }
        for (line, object, text) in std::mem::take(&mut self.comments) {
            let comment = match &object {
                Object::Database => Some(&mut self.contents.comment),
                Object::Node(name) => self.node(line, name, report).map(|n| &mut n.comment),
                Object::Message(id) => {
                    let message = self.message(line, *id, report);
                    message.map(|m| &mut m.def.comment)
                }
                Object::Signal(id, name) => {
                    let signal = self.signal(line, *id, name, report);
                    signal.map(|s| &mut s.comment)
                }
            };
            if let Some(comment) = comment {
                *comment = Some(text);
            }
        }
        for (line, id, name, choices) in std::mem::take(&mut self.choices) {
            if let Some(signal) = self.signal(line, id, &name, report) {
                signal.choices = choices;
            }
        }
        for (line, id, name) in std::mem::take(&mut self.float_types) {
            if let Some(signal) = self.signal(line, id, &name, report) {
                signal.value_type = ValueType::Float;
            }
        }
        self.multiplex(report)?;
        self.set_attributes(report);
        self.apply_attributes(report);
        self.contents.messages = self.messages.into_iter().map(|m| m.def).collect();
        Ok(self.contents)
    }

    fn multiplex(&mut self, report: &mut Report) -> Result<()> {
        for (line, id, name, multiplexer) in std::mem::take(&mut self.multiplexed) {
            if let Some(signal) = self.signal(line, id, &name, report) {
                match &mut signal.multiplexer {
                    // Several statements can say more about one.
                    Some(known) if known.signal == multiplexer.signal => {
                        known.values.extend(multiplexer.values);
                    }
                    known => *known = Some(multiplexer),
                }
            }
        }
        // Without such a statement, all depend on the only one that depends on none.
        for message in &mut self.messages {
            let mut roots = message.marks.iter().zip(&message.def.signals);
            let mut roots = roots
                .by_ref()
                .filter(|(mark, _)| mark.is_multiplexer && mark.value.is_none())
                .map(|(_, signal)| signal.name.clone());
            let root = roots.next().filter(|_| roots.next().is_none());
            drop(roots);
            for (mark, signal) in message.marks.iter().zip(&mut message.def.signals) {
                let (Some(value), None) = (mark.value, &signal.multiplexer) else {
                    continue;
                };
                if let Some(root) = &root {
                    signal.multiplexer = Some(Multiplexer::new(root, value));
                } else {
                    let text = format!(
                        "it isn't clear on which multiplexer the signal `{}` of `{}` depends",
                        signal.name, message.def.name
                    );
                    report.mistake(Problem::new(message.line, text))?;
                }
            }
        }
        Ok(())
    }

    fn set_attributes(&mut self, report: &mut Report) {
        for (line, name, value) in std::mem::take(&mut self.defaults) {
            let mut definitions = self.contents.definitions.iter_mut();
            match definitions.find(|d| d.name == name) {
                Some(definition) => {
                    definition.default = Some(resolve(value, &definition.value_type));
                }
                None => report.warn(line, format!("the attribute `{name}` is not defined")),
            }
        }
        let definitions: HashMap<String, AttributeType> = {
            let definitions = self.contents.definitions.iter();
            definitions
                .map(|d| (d.name.clone(), d.value_type.clone()))
                .collect()
        };
        for (line, name, object, value) in std::mem::take(&mut self.attributes) {
            let value = if let Some(value_type) = definitions.get(&name) {
                resolve(value, value_type)
            } else {
                report.warn(line, format!("the attribute `{name}` is not defined"));
                value
            };
            let attributes: Option<&mut Attributes> = match &object {
                Object::Database => Some(&mut self.contents.attributes),
                Object::Node(node) => self.node(line, node, report).map(|n| &mut n.attributes),
                Object::Message(id) => {
                    let message = self.message(line, *id, report);
                    message.map(|m| &mut m.def.attributes)
                }
                Object::Signal(id, signal) => {
                    let signal = self.signal(line, *id, signal, report);
                    signal.map(|s| &mut s.attributes)
                }
            };
            if let Some(attributes) = attributes {
                attributes.insert(name, value);
            }
        }
    }

    /// Turns the attributes that are fields here into those.
    fn apply_attributes(&mut self, report: &mut Report) {
        let default = |contents: &Contents, name: &str| {
            let definition = contents.definition(name);
            definition.and_then(|d| d.default.clone())
        };
        let cycle_time = default(&self.contents, CYCLE_TIME);
        let start_value = default(&self.contents, START_VALUE);
        let frame_format = default(&self.contents, FRAME_FORMAT);
        let spn = default(&self.contents, SPN);
        let protocol = self.contents.attributes.get("ProtocolType").cloned();
        let protocol = protocol.or(default(&self.contents, "ProtocolType"));
        let all_j1939 = self.contents.definition(FRAME_FORMAT).is_none()
            && protocol
                .is_some_and(|p| p.as_str().is_some_and(|p| p.eq_ignore_ascii_case("J1939")));

        let bus = self.contents.attributes.get("DBName");
        if let Some(name) = bus
            .and_then(AttributeValue::as_str)
            .filter(|n| !n.is_empty())
        {
            let mut bus = BusDef::new(name);
            let bitrate = self.contents.attributes.get("Baudrate");
            let bitrate = bitrate.and_then(AttributeValue::as_f64);
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)] // saturates
            let bitrate = bitrate.map(|b| b as u32);
            bus.bitrate = bitrate.filter(|b| *b > 0);
            self.contents.buses.push(bus);
        }
        let bus = self.contents.buses.first().map(|bus| bus.name.clone());

        let mut long_nodes = HashMap::new();
        for node in &mut self.contents.nodes {
            if let Some(name) = take_name(&mut node.attributes, LONG_NODE) {
                long_nodes.insert(node.name.clone(), name.clone());
                node.short_name = Some(std::mem::replace(&mut node.name, name));
            }
        }
        let lengthen = |nodes: &mut Vec<String>| {
            for node in nodes {
                if let Some(name) = long_nodes.get(node) {
                    node.clone_from(name);
                }
            }
        };

        for ReadMessage {
            def, line, raw_id, ..
        } in &mut self.messages
        {
            def.bus.clone_from(&bus);
            lengthen(&mut def.senders);
            let time = def.attributes.remove(CYCLE_TIME).or(cycle_time.clone());
            let time = time.and_then(|t| t.as_f64()).filter(|t| *t > 0.0);
            // In milliseconds.
            def.cycle_time = time.and_then(|t| Duration::try_from_secs_f64(t / 1000.0).ok());
            let format = def.attributes.remove(FRAME_FORMAT).or(frame_format.clone());
            let format = match &format {
                Some(AttributeValue::Text(text)) => Some(text.as_str()),
                // Some files have numbers in place of the texts.
                Some(AttributeValue::Int(index)) => {
                    let index = usize::try_from(*index).ok();
                    index.and_then(|i| FRAME_FORMATS.get(i)).copied()
                }
                _ => None,
            };
            def.is_fd = format.is_some_and(|format| format.ends_with("CAN_FD"));
            let is_extended = *raw_id & EXTENDED != 0;
            def.is_j1939 = is_extended && (format == Some("J1939PG") || all_j1939);
            if let Some(name) = take_name(&mut def.attributes, LONG_MESSAGE) {
                def.short_name = Some(std::mem::replace(&mut def.name, name));
            }

            let mut long_signals = HashMap::new();
            for signal in &mut def.signals {
                lengthen(&mut signal.receivers);
                if let Some(name) = take_name(&mut signal.attributes, LONG_SIGNAL) {
                    long_signals.insert(signal.name.clone(), name.clone());
                    signal.short_name = Some(std::mem::replace(&mut signal.name, name));
                }
                let start = signal.attributes.remove(START_VALUE);
                let start = start.or(start_value.clone());
                signal.initial = match &start {
                    Some(AttributeValue::Text(text)) => {
                        report.warn(
                            *line,
                            format!("`{text}` is no start value for `{}`", signal.name),
                        );
                        None
                    }
                    value => value.as_ref().and_then(AttributeValue::as_f64),
                };
                let number = signal.attributes.remove(SPN).or(spn.clone());
                let number = number.and_then(|n| match n {
                    AttributeValue::Int(n) => u32::try_from(n).ok(),
                    AttributeValue::Text(n) => whole(&n).and_then(|n| u32::try_from(n).ok()),
                    AttributeValue::Float(_) => None,
                });
                signal.spn = number.filter(|n| *n > 0);
            }
            for signal in &mut def.signals {
                if let Some(multiplexer) = &mut signal.multiplexer {
                    if let Some(name) = long_signals.get(&multiplexer.signal) {
                        multiplexer.signal.clone_from(name);
                    }
                }
            }
        }
    }
}

fn take_name(attributes: &mut Attributes, name: &str) -> Option<String> {
    match attributes.remove(name)? {
        AttributeValue::Text(name) if !name.is_empty() => Some(name),
        _ => None,
    }
}
