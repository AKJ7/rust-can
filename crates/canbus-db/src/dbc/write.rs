//! Writes DBC files.

use std::collections::{HashMap, HashSet};
use std::fmt::{self, Write as _};
use std::fs;
use std::io;
use std::path::Path;

use canbus_core::IdExt as _;
use encoding_rs::WINDOWS_1252;

use super::{
    CYCLE_TIME, EXTENDED, FRAME_FORMAT, FRAME_FORMATS, LONG_MESSAGE, LONG_NODE, LONG_SIGNAL,
    NOBODY, OTHER_STATEMENTS, SPN, START_VALUE, STATEMENTS,
};
use crate::attributes::{
    AttributeDefinition, AttributeOwner, AttributeType, AttributeValue, Attributes,
};
use crate::database::Contents;
use crate::message::MessageDef;
use crate::signal::{ByteOrder, Choices, Signal, ValueType};

/// The longest name that Vector's tools take.
const MAX_NAME: usize = 32;

/// The text of a DBC file, from [`Database::to_dbc`](crate::Database::to_dbc).
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct DbcText {
    /// The text, with line ends as on Windows.
    pub text: String,
    /// What a DBC file can't have, in words.
    pub left_out: Vec<String>,
}

impl DbcText {
    /// Writes it to a file, replacing one that exists. It is encoded in Windows-1252, as most
    /// tools expect, or in UTF-8 if there are characters that this doesn't have.
    ///
    /// # Errors
    ///
    /// If writing fails.
    pub fn save(&self, path: impl AsRef<Path>) -> io::Result<()> {
        let (bytes, _, has_unknown) = WINDOWS_1252.encode(&self.text);
        // Some of its bytes could also be read as UTF-8, which is what readers try first.
        let ambiguous = !self.text.is_ascii() && std::str::from_utf8(&bytes).is_ok();
        if has_unknown || ambiguous {
            fs::write(path, &self.text)
        } else {
            fs::write(path, bytes)
        }
    }
}

impl fmt::Display for DbcText {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.text)
    }
}

/// Names that are allowed in a DBC file.
#[derive(Default)]
struct Names {
    used: HashSet<String>,
    short: HashMap<String, String>,
}

impl Names {
    fn new<'a>(names: impl Iterator<Item = (&'a str, Option<&'a str>)> + Clone) -> Self {
        let mut all = Self::default();
        // Those that are fine stay as they are.
        for (name, _) in names.clone() {
            if is_name(name) {
                all.used.insert(name.to_owned());
                all.short.insert(name.to_owned(), name.to_owned());
            }
        }
        for (name, short) in names {
            if all.short.contains_key(name) {
                continue;
            }
            let short = short.filter(|short| is_name(short) && !all.used.contains(*short));
            let short = short.map_or_else(|| all.shorten(name), str::to_owned);
            all.used.insert(short.clone());
            all.short.insert(name.to_owned(), short);
        }
        all
    }

    fn shorten(&self, name: &str) -> String {
        let allowed = |c: char| if c.is_ascii_alphanumeric() { c } else { '_' };
        let mut short: String = name.chars().map(allowed).collect();
        if !short.starts_with(|c: char| c.is_ascii_alphabetic() || c == '_') {
            short.insert(0, '_');
        }
        if is_keyword(&short) {
            short.push('_');
        }
        short.truncate(MAX_NAME);
        let start = short[..short.len().min(MAX_NAME - 5)].to_owned();
        let mut number = 0;
        while self.used.contains(&short) {
            short = format!("{start}_{number:04}");
            number += 1;
        }
        short
    }

    fn get<'a>(&'a self, name: &'a str) -> &'a str {
        self.short.get(name).map_or(name, String::as_str)
    }
}

fn is_keyword(name: &str) -> bool {
    STATEMENTS.contains(&name) || OTHER_STATEMENTS.contains(&name)
}

fn is_name(name: &str) -> bool {
    name.len() <= MAX_NAME
        && name.starts_with(|c: char| c.is_ascii_alphabetic() || c == '_')
        && name.chars().all(|c| c.is_ascii_alphanumeric() || c == '_')
        && !is_keyword(name)
}

/// A text in quotes.
struct Quoted<'a>(&'a str);

impl fmt::Display for Quoted<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        // A backslash before it would be taken for the one that escapes it.
        let text = self.0.replace("\\\"", "\\ \"").replace('"', "\\\"");
        // Or it would hide the closing quote.
        let space = if text.ends_with('\\') { " " } else { "" };
        write!(f, "\"{text}{space}\"")
    }
}

/// A number, without hundreds of digits.
struct Number(f64);

impl fmt::Display for Number {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let size = self.0.abs();
        if size != 0.0 && !(1e-6..1e17).contains(&size) {
            write!(f, "{:E}", self.0)
        } else {
            write!(f, "{}", self.0)
        }
    }
}

/// The limits of a signal. If it has only one, the bits limit the other end.
fn limits(signal: &Signal) -> (f64, f64) {
    if let (None, None) = (signal.minimum, signal.maximum) {
        return (0.0, 0.0); // the format's way to say so
    }
    let bits = |length: u32| f64::from(length).exp2();
    let (low, high) = match signal.value_type {
        ValueType::Unsigned => (0.0, bits(signal.length) - 1.0),
        ValueType::Signed => {
            let half = bits(signal.length.saturating_sub(1));
            (-half, half - 1.0)
        }
        ValueType::Float => (f64::MIN, f64::MAX),
    };
    let (a, b) = (signal.scaled(low), signal.scaled(high));
    let finite = |x: f64| x.clamp(f64::MIN, f64::MAX);
    let (low, high) = (finite(a.min(b)), finite(a.max(b)));
    (
        signal.minimum.unwrap_or(low),
        signal.maximum.unwrap_or(high),
    )
}

struct Writer<'a> {
    contents: &'a Contents,
    out: String,
    left_out: Vec<String>,
    definitions: Vec<AttributeDefinition>,
    nodes: Names,
    messages: Names,
    signals: Vec<Names>,
}

/// Adds a line.
macro_rules! line {
    ($writer:expr) => { $writer.out.push_str("\r\n") };
    ($writer:expr, $($arg:tt)*) => {{
        // Writing to a string can't fail.
        let _ = write!($writer.out, $($arg)*);
        $writer.out.push_str("\r\n");
    }};
}

pub(crate) fn write(contents: &Contents) -> DbcText {
    let signals = contents.messages.iter().map(|message| {
        let signals = message.signals.iter();
        Names::new(signals.map(|s| (s.name.as_str(), s.short_name.as_deref())))
    });
    let messages = contents.messages.iter();
    let nodes = contents.nodes.iter();
    let nodes = nodes.map(|n| (n.name.as_str(), n.short_name.as_deref()));
    // Messages can have nodes that aren't in the list.
    let users = contents.messages.iter().flat_map(|message| {
        let receivers = message.signals.iter().flat_map(|s| &s.receivers);
        receivers.chain(&message.senders)
    });
    let nodes = nodes.chain(users.map(|name| (name.as_str(), None)));
    let mut writer = Writer {
        contents,
        out: String::new(),
        left_out: Vec::new(),
        definitions: contents.definitions.clone(),
        nodes: Names::new(nodes),
        messages: Names::new(messages.map(|m| (m.name.as_str(), m.short_name.as_deref()))),
        signals: signals.collect(),
    };
    writer.write();
    DbcText {
        text: writer.out,
        left_out: writer.left_out,
    }
}

fn raw_id(message: &MessageDef) -> u32 {
    let extended = if message.id.is_extended() {
        EXTENDED
    } else {
        0
    };
    message.id.as_raw() | extended
}

fn choices_text(choices: &Choices) -> String {
    let choices = choices.iter();
    choices.fold(String::new(), |mut text, (value, name)| {
        let _ = write!(text, " {value} {}", Quoted(name));
        text
    })
}

impl Writer<'_> {
    fn write(&mut self) {
        // First, as they say which definitions it takes.
        let attributes = self.attributes();
        let contents = self.contents;

        line!(
            self,
            "VERSION {}",
            Quoted(contents.version.as_deref().unwrap_or(""))
        );
        line!(self);
        line!(self);
        line!(self, "NS_ :");
        for name in STATEMENTS.iter().chain(&OTHER_STATEMENTS) {
            if !matches!(
                *name,
                "VERSION" | "NS_" | "BS_" | "BU_" | "BO_" | "SG_" | "EV_"
            ) {
                line!(self, "\t{name}");
            }
        }
        line!(self);
        line!(self, "BS_:");
        line!(self);
        let nodes = contents.nodes.iter();
        let nodes: Vec<&str> = nodes.map(|node| self.nodes.get(&node.name)).collect();
        let nodes = nodes.join(" ");
        line!(self, "BU_: {nodes}");
        for (name, choices) in &contents.value_tables {
            line!(self, "VAL_TABLE_ {name}{} ;", choices_text(choices));
        }
        line!(self);
        line!(self);
        for (i, message) in contents.messages.iter().enumerate() {
            self.message(i, message);
        }
        for message in contents.messages.iter().filter(|m| m.senders.len() > 1) {
            let senders = self.node_list(&message.senders);
            line!(self, "BO_TX_BU_ {} : {senders};", raw_id(message));
        }
        line!(self);
        self.others(|keyword| matches!(keyword, "EV_" | "ENVVAR_DATA_" | "EV_DATA_" | "SGTYPE_"));
        self.comments();
        for definition in std::mem::take(&mut self.definitions) {
            self.definition(&definition);
        }
        self.others(|keyword| matches!(keyword, "BA_DEF_REL_" | "BA_DEF_DEF_REL_"));
        self.out.push_str(&attributes);
        self.others(|keyword| matches!(keyword, "BA_" | "BA_REL_"));
        for (i, message) in contents.messages.iter().enumerate() {
            for signal in message.signals.iter().filter(|s| !s.choices.is_empty()) {
                let name = self.signals[i].get(&signal.name).to_owned();
                let choices = choices_text(&signal.choices);
                line!(self, "VAL_ {} {name}{choices} ;", raw_id(message));
            }
        }
        self.others(|keyword| {
            !matches!(
                keyword,
                "EV_"
                    | "ENVVAR_DATA_"
                    | "EV_DATA_"
                    | "SGTYPE_"
                    | "CM_"
                    | "BA_"
                    | "BA_REL_"
                    | "BA_DEF_REL_"
                    | "BA_DEF_DEF_REL_"
            )
        });
        self.value_types();
        self.multiplexers();
    }

    /// Statements that were kept, of some kinds.
    fn others(&mut self, wanted: impl Fn(&str) -> bool) {
        for statement in &self.contents.other_statements {
            let keyword = statement.split_whitespace().next().unwrap_or("");
            if wanted(keyword) {
                line!(self, "{}", statement.trim_end());
            }
        }
    }

    fn node_list(&self, nodes: &[String]) -> String {
        let nodes: Vec<&str> = nodes.iter().map(|node| self.nodes.get(node)).collect();
        if nodes.is_empty() {
            NOBODY.to_owned()
        } else {
            nodes.join(",")
        }
    }

    fn message(&mut self, i: usize, message: &MessageDef) {
        if let Some(container) = &message.container {
            let contained = container.messages.len();
            self.left_out.push(format!(
                "the {contained} messages in the container `{}`",
                message.name
            ));
        }
        let sender = message.senders.first();
        let sender = sender
            .map_or(NOBODY, |sender| self.nodes.get(sender))
            .to_owned();
        let name = self.messages.get(&message.name).to_owned();
        line!(
            self,
            "BO_ {} {name}: {} {sender}",
            raw_id(message),
            message.length
        );
        for signal in &message.signals {
            let name = self.signals[i].get(&signal.name).to_owned();
            let mark = multiplexer_mark(signal);
            let order = match signal.byte_order {
                ByteOrder::LittleEndian => 1,
                ByteOrder::BigEndian => 0,
            };
            let sign = match signal.value_type {
                ValueType::Unsigned => '+',
                ValueType::Signed | ValueType::Float => '-',
            };
            let receivers = self.node_list(&signal.receivers);
            let (minimum, maximum) = limits(signal);
            line!(
                self,
                " SG_ {name}{mark} : {}|{}@{order}{sign} ({},{}) [{}|{}] {} {receivers}",
                signal.start,
                signal.length,
                Number(signal.scale),
                Number(signal.offset),
                Number(minimum),
                Number(maximum),
                Quoted(signal.unit.as_deref().unwrap_or("")),
            );
        }
        line!(self);
    }

    fn comments(&mut self) {
        let contents = self.contents;
        if let Some(comment) = &contents.comment {
            line!(self, "CM_ {};", Quoted(comment));
        }
        for node in &contents.nodes {
            if let Some(comment) = &node.comment {
                let name = self.nodes.get(&node.name).to_owned();
                line!(self, "CM_ BU_ {name} {};", Quoted(comment));
            }
        }
        for (i, message) in contents.messages.iter().enumerate() {
            let id = raw_id(message);
            if let Some(comment) = &message.comment {
                line!(self, "CM_ BO_ {id} {};", Quoted(comment));
            }
            for signal in &message.signals {
                if let Some(comment) = &signal.comment {
                    let name = self.signals[i].get(&signal.name).to_owned();
                    line!(self, "CM_ SG_ {id} {name} {};", Quoted(comment));
                }
            }
        }
        self.others(|keyword| keyword == "CM_");
    }

    fn definition(&mut self, definition: &AttributeDefinition) {
        let owner = match definition.owner {
            AttributeOwner::Database => "",
            AttributeOwner::Node => "BU_ ",
            AttributeOwner::Message => "BO_ ",
            AttributeOwner::Signal => "SG_ ",
            AttributeOwner::Environment => "EV_ ",
        };
        let name = Quoted(&definition.name);
        let value_type = match &definition.value_type {
            AttributeType::Int(min, max) => format!("INT {min} {max}"),
            AttributeType::Hex(min, max) => format!("HEX {min} {max}"),
            AttributeType::Float(min, max) => format!("FLOAT {} {}", Number(*min), Number(*max)),
            AttributeType::Text => "STRING ".to_owned(),
            AttributeType::Enum(choices) => {
                let choices: Vec<_> = choices.iter().map(|c| Quoted(c).to_string()).collect();
                format!("ENUM {}", choices.join(","))
            }
        };
        line!(self, "BA_DEF_ {owner}{name} {value_type};");
        // Defaults have the texts of enumerations, unlike values.
        if let Some(default) = &definition.default {
            line!(self, "BA_DEF_DEF_ {name} {};", value_text(default, None));
        }
    }

    /// Makes sure that an attribute is defined.
    fn define(
        &mut self,
        name: &str,
        owner: AttributeOwner,
        value_type: impl FnOnce() -> AttributeType,
        default: Option<AttributeValue>,
    ) -> AttributeDefinition {
        if let Some(known) = self.definitions.iter().find(|d| d.name == name) {
            return known.clone();
        }
        let definition = AttributeDefinition {
            name: name.to_owned(),
            owner,
            value_type: value_type(),
            default,
        };
        self.definitions.push(definition.clone());
        definition
    }

    /// The statements for all attributes.
    fn attributes(&mut self) -> String {
        let contents = self.contents;
        let mut out = String::new();
        self.set_all(&mut out, &contents.attributes, AttributeOwner::Database, "");
        if let ([bus], None) = (&contents.buses[..], contents.attributes.get("DBName")) {
            let name = AttributeValue::Text(bus.name.clone());
            self.set(&mut out, "DBName", &name, AttributeOwner::Database, "");
        } else if contents.buses.len() > 1 {
            let left_out = "which bus each message is on, as there are several";
            self.left_out.push(left_out.to_owned());
        }
        for node in &contents.nodes {
            let short = self.nodes.get(&node.name).to_owned();
            let object = format!("BU_ {short} ");
            self.set_all(&mut out, &node.attributes, AttributeOwner::Node, &object);
            if short != node.name {
                self.long_name(
                    &mut out,
                    LONG_NODE,
                    &node.name,
                    AttributeOwner::Node,
                    &object,
                );
            }
        }
        for (i, message) in contents.messages.iter().enumerate() {
            let object = format!("BO_ {} ", raw_id(message));
            let owner = AttributeOwner::Message;
            self.set_all(&mut out, &message.attributes, owner, &object);
            if self.messages.get(&message.name) != message.name {
                self.long_name(&mut out, LONG_MESSAGE, &message.name, owner, &object);
            }
            self.cycle_time(&mut out, message, &object);
            self.frame_format(&mut out, message, &object);
            for signal in &message.signals {
                let short = self.signals[i].get(&signal.name).to_owned();
                let object = format!("SG_ {} {short} ", raw_id(message));
                self.signal_attributes(&mut out, signal, short != signal.name, &object);
            }
        }
        out
    }

    fn signal_attributes(&mut self, out: &mut String, signal: &Signal, long: bool, object: &str) {
        let owner = AttributeOwner::Signal;
        self.set_all(out, &signal.attributes, owner, object);
        if long {
            self.long_name(out, LONG_SIGNAL, &signal.name, owner, object);
        }
        let known = self.definitions.iter().find(|d| d.name == START_VALUE);
        let default = known.and_then(|d| d.default.as_ref()?.as_f64());
        // A missing one can't be told from the default.
        if let Some(initial) = signal.initial.filter(|i| Some(*i) != default) {
            let value = AttributeValue::Float(initial);
            self.define(START_VALUE, owner, || AttributeType::Float(0.0, 0.0), None);
            self.set(out, START_VALUE, &value, owner, object);
        }
        let known = self.definitions.iter().find(|d| d.name == SPN);
        let default = known.and_then(|d| d.default.as_ref()?.as_f64());
        let spn = signal.spn.unwrap_or(0);
        #[allow(clippy::float_cmp)] // both are whole numbers
        if f64::from(spn) != default.unwrap_or(0.0) {
            let default = Some(AttributeValue::Int(0));
            self.define(SPN, owner, || AttributeType::Int(0, 524_287), default);
            self.set(out, SPN, &AttributeValue::Int(spn.into()), owner, object);
        }
    }

    fn long_name(
        &mut self,
        out: &mut String,
        attribute: &str,
        name: &str,
        owner: AttributeOwner,
        object: &str,
    ) {
        let default = Some(AttributeValue::Text(String::new()));
        self.define(attribute, owner, || AttributeType::Text, default);
        let name = AttributeValue::Text(name.to_owned());
        self.set(out, attribute, &name, owner, object);
    }

    fn cycle_time(&mut self, out: &mut String, message: &MessageDef, object: &str) {
        let time = message.cycle_time.map_or(0.0, |t| t.as_secs_f64() * 1000.0);
        let known = self.definitions.iter().find(|d| d.name == CYCLE_TIME);
        let default = known.and_then(|d| d.default.as_ref()?.as_f64());
        if (time - default.unwrap_or(0.0)).abs() < 1e-6 {
            return;
        }
        let owner = AttributeOwner::Message;
        let default = Some(AttributeValue::Int(0));
        let definition = self.define(CYCLE_TIME, owner, || AttributeType::Int(0, 65_535), default);
        #[allow(clippy::cast_possible_truncation)] // saturates
        let value = if matches!(definition.value_type, AttributeType::Float(..)) {
            AttributeValue::Float(time)
        } else {
            if (time - time.round()).abs() > 1e-6 {
                self.left_out.push(format!(
                    "fractions of milliseconds in the cycle time of `{}`",
                    message.name
                ));
            }
            AttributeValue::Int(time.round() as i64)
        };
        self.set(out, CYCLE_TIME, &value, owner, object);
    }

    fn frame_format(&mut self, out: &mut String, message: &MessageDef, object: &str) {
        let owner = AttributeOwner::Message;
        let extended = message.id.is_extended();
        let format = match (message.is_j1939, message.is_fd, extended) {
            (true, _, true) => 3,
            (_, true, false) => 14,
            (_, true, true) => 15,
            (_, false, false) => 0,
            (_, false, true) => 1,
        };
        let known = self.definitions.iter().any(|d| d.name == FRAME_FORMAT);
        // The identifier says what the others are.
        if !known && format < 2 {
            return;
        }
        let texts = || AttributeType::Enum(FRAME_FORMATS.map(str::to_owned).to_vec());
        let standard = Some(AttributeValue::Text(FRAME_FORMATS[0].to_owned()));
        let definition = self.define(FRAME_FORMAT, owner, texts, standard);
        let text = FRAME_FORMATS[format];
        let is_default = match &definition.default {
            Some(AttributeValue::Text(default)) => default == text,
            Some(AttributeValue::Int(default)) => usize::try_from(*default) == Ok(format),
            _ => false,
        };
        if is_default {
            return;
        }
        let value = match &definition.value_type {
            AttributeType::Enum(choices) if choices.iter().any(|c| c == text) => {
                AttributeValue::Text(text.to_owned())
            }
            #[allow(clippy::cast_possible_wrap)] // below 16
            _ => AttributeValue::Int(format as i64),
        };
        self.set(out, FRAME_FORMAT, &value, owner, object);
    }

    fn set_all(
        &mut self,
        out: &mut String,
        attributes: &Attributes,
        owner: AttributeOwner,
        object: &str,
    ) {
        for (name, value) in attributes.iter() {
            self.set(out, name, value, owner, object);
        }
    }

    fn set(
        &mut self,
        out: &mut String,
        name: &str,
        value: &AttributeValue,
        owner: AttributeOwner,
        object: &str,
    ) {
        let value_type = || match value {
            AttributeValue::Int(_) => AttributeType::Int(0, 0),
            AttributeValue::Float(_) => AttributeType::Float(0.0, 0.0),
            AttributeValue::Text(_) => AttributeType::Text,
        };
        let definition = self.define(name, owner, value_type, None);
        let value = value_text(value, Some(&definition.value_type));
        let _ = write!(out, "BA_ {} {object}{value};\r\n", Quoted(name));
    }

    fn value_types(&mut self) {
        for (i, message) in self.contents.messages.iter().enumerate() {
            for signal in &message.signals {
                if signal.value_type != ValueType::Float {
                    continue;
                }
                let value_type = match signal.length {
                    32 => 1,
                    64 => 2,
                    length => {
                        self.left_out.push(format!(
                            "that `{}.{}` is a floating point number, of {length} bits",
                            message.name, signal.name
                        ));
                        continue;
                    }
                };
                let name = self.signals[i].get(&signal.name).to_owned();
                line!(
                    self,
                    "SIG_VALTYPE_ {} {name} : {value_type};",
                    raw_id(message)
                );
            }
        }
    }

    /// `SG_` only has one value for each signal, and doesn't say of which multiplexer.
    fn multiplexers(&mut self) {
        for (i, message) in self.contents.messages.iter().enumerate() {
            let names = &self.signals[i];
            let multiplexed = message
                .signals
                .iter()
                .filter_map(|s| s.multiplexer.as_ref());
            let is_simple = message.signals.iter().filter(|s| s.is_multiplexer).count() <= 1
                && multiplexed
                    .clone()
                    .all(|m| matches!(&m.values[..], [range] if range.start() == range.end()));
            if is_simple {
                continue;
            }
            for signal in &message.signals {
                let Some(condition) = &signal.multiplexer else {
                    continue;
                };
                let ranges = condition.values.iter();
                let ranges: Vec<String> = ranges
                    .map(|range| format!("{}-{}", range.start(), range.end()))
                    .collect();
                let _ = write!(
                    self.out,
                    "SG_MUL_VAL_ {} {} {} {};\r\n",
                    raw_id(message),
                    names.get(&signal.name),
                    names.get(&condition.signal),
                    ranges.join(", ")
                );
            }
        }
    }
}

fn multiplexer_mark(signal: &Signal) -> String {
    let value = signal.multiplexer.as_ref();
    let value = value.map(|m| m.values.first().map_or(0, |range| *range.start()));
    match (value, signal.is_multiplexer) {
        (None, false) => String::new(),
        (None, true) => " M".to_owned(),
        (Some(value), false) => format!(" m{value}"),
        (Some(value), true) => format!(" m{value}M"),
    }
}

fn value_text(value: &AttributeValue, value_type: Option<&AttributeType>) -> String {
    match (value, value_type) {
        (AttributeValue::Int(value), _) => value.to_string(),
        (AttributeValue::Float(value), _) => Number(*value).to_string(),
        (AttributeValue::Text(text), Some(AttributeType::Enum(choices))) => {
            match choices.iter().position(|choice| choice == text) {
                Some(index) => index.to_string(),
                None => Quoted(text).to_string(),
            }
        }
        (AttributeValue::Text(text), _) => Quoted(text).to_string(),
    }
}
