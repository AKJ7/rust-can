//! AUTOSAR's system descriptions, as far as they are about CAN.
//!
//! A frame has a PDU, and that has signals, a selection of other PDUs (multiplexed), several
//! of them with headers (container), or one with a checksum (secured). What they are is spread
//! over the file, connected by references.

use std::collections::HashMap;
use std::ops::RangeInclusive;
use std::time::Duration;

use canbus_core::{Id, id};
use roxmltree::Node as Xml;

use crate::database::{BusDef, Contents, Node};
use crate::error::{Problem, Report, Result};
use crate::kcd::from_first;
use crate::message::{Container, MessageDef};
use crate::number;
use crate::signal::{ByteOrder, Choices, Multiplexer, Signal, ValueType};
use crate::xml::{children, parse, problem};

type Parsed<T> = std::result::Result<T, Problem>;

/// How deep PDUs can be in others. A file that goes round in circles ends here.
const MAX_DEPTH: usize = 8;
/// How many values a range with one name can have.
const MAX_NAMED_RANGE: i128 = 256;

pub(crate) fn read(text: &str, report: &mut Report) -> Result<Contents> {
    let document = parse(text)?;
    let root = document.root_element();
    let Some(version) = Version::of(root) else {
        let text = "this is no ARXML file of AUTOSAR 3 or 4";
        report.mistake(problem(root, text))?;
        return Ok(Contents::new());
    };
    Reader {
        index: Index::new(root, report)?,
        version,
        report,
        contents: Contents::new(),
        paths: Vec::new(),
    }
    .read(root)
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum Version {
    V3,
    V4,
}

impl Version {
    fn of(root: Xml<'_, '_>) -> Option<Self> {
        if root.tag_name().name() != "AUTOSAR" {
            return None;
        }
        let version = root
            .tag_name()
            .namespace()?
            .strip_prefix("http://autosar.org/")?;
        let version = version.strip_prefix("schema/r").unwrap_or(version);
        match version.as_bytes() {
            [b'3', b'.', ..] => Some(Self::V3),
            [b'4', b'.', ..] => Some(Self::V4),
            _ => None,
        }
    }
}

/// Where references lead.
struct Index<'a, 'i> {
    by_path: HashMap<String, Xml<'a, 'i>>,
    /// The path of each element, or of the next one around it that has a name.
    paths: HashMap<roxmltree::NodeId, String>,
    /// The bases that packages have for relative references: by the path of the package and
    /// the name of the base, which is empty for the default.
    bases: HashMap<(String, String), String>,
}

fn text<'a>(node: Xml<'a, '_>) -> &'a str {
    node.text().unwrap_or_default().trim()
}

fn child<'a, 'i>(node: Xml<'a, 'i>, name: &str) -> Option<Xml<'a, 'i>> {
    children(node, name).next()
}

fn is(node: Xml<'_, '_>, name: &str) -> bool {
    node.tag_name().name() == name
}

impl<'a, 'i> Index<'a, 'i> {
    fn new(root: Xml<'a, 'i>, report: &mut Report) -> Result<Self> {
        let mut index = Self {
            by_path: HashMap::new(),
            paths: HashMap::new(),
            bases: HashMap::new(),
        };
        // Parents come before their children.
        for node in root.descendants().filter(Xml::is_element) {
            let parent = node
                .parent()
                .and_then(|parent| index.paths.get(&parent.id()));
            let mut path = parent.cloned().unwrap_or_default();
            if let Some(name) = child(node, "SHORT-NAME") {
                path = format!("{path}/{}", text(name));
                if index.by_path.insert(path.clone(), node).is_some() {
                    let text = format!("several elements have the path `{path}`");
                    report.mistake(problem(node, text))?;
                }
            }
            if is(node, "REFERENCE-BASE") {
                let part = |name| child(node, name).map(text).unwrap_or_default().to_owned();
                let (label, target) = (part("SHORT-LABEL"), part("PACKAGE-REF"));
                if part("IS-DEFAULT").eq_ignore_ascii_case("true") {
                    let key = (path.clone(), String::new());
                    index.bases.insert(key, target.clone());
                }
                index.bases.insert((path.clone(), label), target);
            }
            index.paths.insert(node.id(), path);
        }
        Ok(index)
    }

    fn path(&self, node: Xml<'a, 'i>) -> &str {
        self.paths.get(&node.id()).map_or("", String::as_str)
    }

    /// The path that a reference has.
    fn target_path(&self, reference: Xml<'a, 'i>) -> Parsed<String> {
        let target = text(reference);
        if target.starts_with('/') {
            return Ok(target.to_owned());
        }
        // Relative to a base of the next package around it that has one.
        let base = reference.attribute("BASE").unwrap_or_default();
        let mut around = self.path(reference);
        loop {
            let key = (around.to_owned(), base.to_owned());
            if let Some(base) = self.bases.get(&key) {
                return Ok(format!("{base}/{target}"));
            }
            let Some((outer, _)) = around.rsplit_once('/') else {
                let text = format!("the reference `{target}` has the unknown base `{base}`");
                return Err(problem(reference, text));
            };
            around = outer;
        }
    }

    fn follow(&self, reference: Xml<'a, 'i>) -> Parsed<Xml<'a, 'i>> {
        let path = self.target_path(reference)?;
        let target = self.by_path.get(&path).copied();
        let wanted = reference.attribute("DEST");
        let target = target.filter(|node| wanted.is_none_or(|name| is(*node, name)));
        target.ok_or_else(|| {
            let kind = wanted.unwrap_or("element");
            problem(reference, format!("there is no {kind} `{path}`"))
        })
    }

    /// The elements at a place, following references: a step `PDU` also takes what a
    /// `PDU-REF` leads to. A step that begins with `*` can have several.
    fn all(&self, from: Xml<'a, 'i>, steps: &[&str]) -> Parsed<Vec<Xml<'a, 'i>>> {
        let mut found = vec![from];
        for step in steps {
            let (name, many) = match step.strip_prefix('*') {
                Some(name) => (name, true),
                None => (*step, false),
            };
            let mut next = Vec::new();
            for node in found {
                let before = next.len();
                for child in node.children().filter(Xml::is_element) {
                    let tag = child.tag_name().name();
                    if tag == name {
                        next.push(child);
                    } else if tag.strip_suffix("-REF") == Some(name) {
                        next.push(self.follow(child)?);
                    }
                }
                if !many && next.len() > before + 1 {
                    let text = format!("there is more than one `{name}`");
                    return Err(problem(node, text));
                }
            }
            found = next;
        }
        Ok(found)
    }

    /// The only element at a place.
    fn one(&self, from: Xml<'a, 'i>, steps: &[&str]) -> Parsed<Option<Xml<'a, 'i>>> {
        Ok(self.all(from, steps)?.into_iter().next())
    }

    fn need(&self, from: Xml<'a, 'i>, steps: &[&str]) -> Parsed<Xml<'a, 'i>> {
        self.one(from, steps)?.ok_or_else(|| {
            let what = steps.join("/").replace('*', "");
            problem(
                from,
                format!("`{}` has no `{what}`", from.tag_name().name()),
            )
        })
    }

    fn text(&self, from: Xml<'a, 'i>, steps: &[&str]) -> Parsed<Option<&'a str>> {
        Ok(self.one(from, steps)?.map(text))
    }

    fn name(&self, node: Xml<'a, 'i>) -> Parsed<&'a str> {
        self.need(node, &["SHORT-NAME"]).map(text)
    }

    /// A whole number at a place.
    fn int<T: TryFrom<i128>>(&self, from: Xml<'a, 'i>, steps: &[&str]) -> Parsed<Option<T>> {
        let Some(node) = self.one(from, steps)? else {
            return Ok(None);
        };
        let value = int(text(node)).and_then(|value| T::try_from(value).ok());
        let wrong = || problem(node, format!("`{}` is not a possible number", text(node)));
        value.map(Some).ok_or_else(wrong)
    }

    fn need_int<T: TryFrom<i128>>(&self, from: Xml<'a, 'i>, name: &str) -> Parsed<T> {
        let value = self.int(from, &[name])?;
        let missing = || {
            let element = from.tag_name().name();
            problem(from, format!("`{element}` has no `{name}`"))
        };
        value.ok_or_else(missing)
    }

    fn byte_order(&self, from: Xml<'a, 'i>, name: &str) -> Parsed<ByteOrder> {
        Ok(match self.text(from, &[name])? {
            Some("MOST-SIGNIFICANT-BYTE-FIRST") => ByteOrder::BigEndian,
            _ => ByteOrder::LittleEndian,
        })
    }

    /// The description, in English if there is one.
    fn comment(&self, node: Xml<'a, 'i>) -> Parsed<Option<String>> {
        let texts = self.all(node, &["DESC", "*L-2"])?;
        let english = texts
            .iter()
            .find(|t| t.attribute("L").is_none_or(|l| l == "EN"));
        let chosen = english.or(texts.first()).and_then(Xml::text);
        Ok(chosen.map(|text| {
            let lines: Vec<&str> = text.split('\n').map(str::trim).collect();
            lines.join("\n")
        }))
    }
}

/// Whole numbers as AUTOSAR has them, where a 0 at the start means octal.
fn int(text: &str) -> Option<i128> {
    let lower = text.to_ascii_lowercase();
    match lower.as_str() {
        "true" => return Some(1),
        "false" => return Some(0),
        _ => {}
    }
    let digits = lower.strip_prefix('0').unwrap_or_default();
    if !digits.is_empty() && digits.bytes().all(|b| b.is_ascii_digit()) {
        return i128::from_str_radix(digits, 8).ok();
    }
    number::prefixed(&lower)
}

fn float(node: Xml<'_, '_>) -> Parsed<f64> {
    #[allow(clippy::cast_precision_loss)]
    let value = int(text(node)).map(|value| value as f64);
    let value = value.or_else(|| number::float(text(node)));
    value.ok_or_else(|| problem(node, format!("`{}` is not a number", text(node))))
}

/// The paths of the PDUs that a message has, to find out later who sends it.
#[derive(Default)]
struct Paths {
    own: Vec<String>,
    /// Of each message in a container.
    contained: Vec<Vec<String>>,
}

/// What is in a PDU.
#[derive(Default)]
struct Pdu {
    signals: Vec<Signal>,
    cycle_time: Option<Duration>,
    paths: Vec<String>,
    container: Option<(Vec<MessageDef>, Vec<Vec<String>>)>,
}

/// What a computation method says.
struct Scaling {
    scale: f64,
    offset: f64,
    minimum: Option<f64>,
    maximum: Option<f64>,
    choices: Choices,
}

struct Reader<'a, 'i, 'r> {
    index: Index<'a, 'i>,
    version: Version,
    report: &'r mut Report,
    contents: Contents,
    /// As many as messages.
    paths: Vec<Paths>,
}

impl<'a, 'i> Reader<'a, 'i, '_> {
    fn read(mut self, root: Xml<'a, 'i>) -> Result<Contents> {
        let elements: Vec<Xml<'a, 'i>> = root
            .descendants()
            .filter(|node| {
                let parent = node.parent().filter(|parent| is(*parent, "ELEMENTS"));
                node.is_element() && parent.is_some()
            })
            .collect();
        let named = |name| elements.iter().copied().filter(move |node| is(*node, name));
        for cluster in named("CAN-CLUSTER") {
            self.cluster(cluster)?;
        }
        for ecu in named("ECU-INSTANCE") {
            let node = self.node(ecu);
            let node = self.report.tolerate(node)?;
            self.contents.nodes.extend(node);
        }
        for ecu in named("ECU-INSTANCE") {
            let result = self.senders_and_receivers(ecu);
            self.report.tolerate(result)?;
        }
        for config in named("NM-CONFIG") {
            let result = self.network_management(config);
            self.report.tolerate(result)?;
        }
        for system in named("SYSTEM") {
            let name = "CONTAINER-I-PDU-HEADER-BYTE-ORDER";
            let order = self.index.byte_order(system, name);
            let (Some(order), Some(_)) = (self.report.tolerate(order)?, child(system, name)) else {
                continue;
            };
            let messages = self.contents.messages.iter_mut();
            for container in messages.filter_map(|m| m.container.as_mut()) {
                container.header_byte_order = order;
            }
        }
        Ok(self.contents)
    }

    fn node(&self, ecu: Xml<'a, 'i>) -> Parsed<Node> {
        let mut node = Node::new(self.index.name(ecu)?);
        node.comment = self.index.comment(ecu)?;
        Ok(node)
    }

    fn cluster(&mut self, cluster: Xml<'a, 'i>) -> Result<()> {
        let bus = self.bus(cluster);
        let Some((bus, frames)) = self.report.tolerate(bus)? else {
            return Ok(());
        };
        for frame in frames {
            let message = self.message(frame, &bus.name);
            if let Some((message, paths)) = self.report.tolerate(message)? {
                self.contents.messages.push(message);
                self.paths.push(paths);
            }
        }
        self.contents.buses.push(bus);
        Ok(())
    }

    /// The bus, and what says when its frames are sent.
    fn bus(&mut self, cluster: Xml<'a, 'i>) -> Parsed<(BusDef, Vec<Xml<'a, 'i>>)> {
        let index = &self.index;
        let mut bus = BusDef::new(index.name(cluster)?);
        bus.comment = index.comment(cluster)?;
        if self.version == Version::V3 {
            bus.bitrate = index.int(cluster, &["SPEED"])?;
            // The name really has this S.
            let steps = [
                "PHYSICAL-CHANNELS",
                "*PHYSICAL-CHANNEL",
                "FRAME-TRIGGERINGSS",
                "*CAN-FRAME-TRIGGERING",
            ];
            return Ok((bus, index.all(cluster, &steps)?));
        }
        let variants = index.all(
            cluster,
            &["CAN-CLUSTER-VARIANTS", "*CAN-CLUSTER-CONDITIONAL"],
        )?;
        let Some((&variant, others)) = variants.split_first() else {
            return Ok((bus, Vec::new()));
        };
        bus.bitrate = index.int(variant, &["BAUDRATE"])?;
        bus.data_bitrate = index.int(variant, &["CAN-FD-BAUDRATE"])?;
        let steps = [
            "PHYSICAL-CHANNELS",
            "*CAN-PHYSICAL-CHANNEL",
            "FRAME-TRIGGERINGS",
            "*CAN-FRAME-TRIGGERING",
        ];
        let frames = index.all(variant, &steps)?;
        if let Some(other) = others.first() {
            let text = format!("only the first variant of `{}` is used", bus.name);
            self.report.warn(crate::xml::line(*other), text);
        }
        Ok((bus, frames))
    }

    fn message(&mut self, triggering: Xml<'a, 'i>, bus: &str) -> Parsed<(MessageDef, Paths)> {
        let index = &self.index;
        let frame = index.need(triggering, &["FRAME"])?;
        let name = index.name(frame)?;
        let raw: u32 = index.need_int(triggering, "IDENTIFIER")?;
        let extended = index.text(triggering, &["CAN-ADDRESSING-MODE"])? == Some("EXTENDED");
        let id: Option<Id> = if extended {
            id::extended(raw).ok()
        } else {
            u16::try_from(raw)
                .ok()
                .and_then(|raw| id::standard(raw).ok())
        };
        let wrong = || {
            problem(
                triggering,
                format!("`{name}` has the impossible identifier {raw}"),
            )
        };
        let length = index.need_int(frame, "FRAME-LENGTH")?;
        let mut message = MessageDef::new(name, id.ok_or_else(wrong)?, length);
        message.bus = Some(bus.to_owned());
        message.comment = index.comment(frame)?;
        for behavior in ["CAN-FRAME-RX-BEHAVIOR", "CAN-FRAME-TX-BEHAVIOR"] {
            message.is_fd |= index.text(triggering, &[behavior])? == Some("CAN-FD");
        }
        let steps = ["PDU-TO-FRAME-MAPPINGS", "PDU-TO-FRAME-MAPPING", "PDU"];
        let mut paths = Paths::default();
        let Some(pdu) = index.one(frame, &steps)? else {
            return Ok((message, paths));
        };
        paths.own.push(index.path(pdu).to_owned());
        let unused = index.int(pdu, &["UNUSED-BIT-PATTERN"])?;
        let content = self.pdu(pdu, name, &mut 1, 0)?;
        self.fill(&mut message, pdu, unused, content, &mut paths)?;
        Ok((message, paths))
    }

    /// Puts what is in a PDU into a message.
    fn fill(
        &self,
        message: &mut MessageDef,
        pdu: Xml<'a, 'i>,
        unused: Option<u8>,
        content: Pdu,
        paths: &mut Paths,
    ) -> Parsed<()> {
        message.unused_bits = unused.unwrap_or(0xFF);
        message.signals = content.signals;
        message.cycle_time = content.cycle_time;
        paths.own.extend(content.paths);
        if is(pdu, "SECURED-I-PDU") {
            let signals = self.security(pdu, &message.name)?;
            message.signals.extend(signals);
        }
        if let Some((messages, contained)) = content.container {
            message.container = Some(Container {
                header_byte_order: ByteOrder::BigEndian,
                messages,
            });
            paths.contained = contained;
        }
        Ok(())
    }

    /// What a secured PDU has after its payload.
    fn security(&self, pdu: Xml<'a, 'i>, name: &str) -> Parsed<Vec<Signal>> {
        let index = &self.index;
        let payload = index.need(pdu, &["PAYLOAD", "I-PDU"])?;
        let length: u16 = index.need_int(payload, "LENGTH")?;
        let mut position = u32::from(length) * 8;
        let parts = [
            ("FRESHNESS-PROPS", "FRESHNESS-VALUE-TX-LENGTH", "Freshness"),
            (
                "AUTHENTICATION-PROPS",
                "AUTH-INFO-TX-LENGTH",
                "Authenticator",
            ),
        ];
        let mut signals = Vec::new();
        for (properties, length, suffix) in parts {
            let length: u16 = index.int(pdu, &[properties, length])?.unwrap_or(0);
            if length == 0 {
                continue;
            }
            let start = from_first(position, ByteOrder::BigEndian);
            let mut signal = Signal::new(format!("{name}_{suffix}"), start, length.into());
            signal.byte_order = ByteOrder::BigEndian;
            signals.push(signal);
            position += u32::from(length);
        }
        Ok(signals)
    }

    /// Reads a PDU of any kind. `selectors` counts the multiplexers, which have no names.
    fn pdu(
        &mut self,
        pdu: Xml<'a, 'i>,
        frame: &str,
        selectors: &mut u32,
        depth: usize,
    ) -> Parsed<Pdu> {
        if depth == MAX_DEPTH {
            return Err(problem(pdu, "PDUs are in each other too deeply"));
        }
        match pdu.tag_name().name() {
            "CONTAINER-I-PDU" => self.container(pdu, frame, selectors, depth),
            "SECURED-I-PDU" => {
                let payload = self.index.need(pdu, &["PAYLOAD", "I-PDU"])?;
                let mut content = self.pdu(payload, frame, selectors, depth + 1)?;
                content.paths.push(self.index.path(payload).to_owned());
                Ok(content)
            }
            "MULTIPLEXED-I-PDU" => {
                let mut content = self.multiplexed(pdu, frame, selectors, depth)?;
                let signals = self.signals(pdu)?;
                content.signals.splice(0..0, signals);
                Ok(content)
            }
            _ => Ok(Pdu {
                signals: self.signals(pdu)?,
                cycle_time: self.cycle_time(pdu)?,
                ..Pdu::default()
            }),
        }
    }

    fn cycle_time(&self, pdu: Xml<'a, 'i>) -> Parsed<Option<Duration>> {
        let steps: &[&str] = if self.version == Version::V4 {
            &[
                "I-PDU-TIMING-SPECIFICATIONS",
                "I-PDU-TIMING",
                "TRANSMISSION-MODE-DECLARATION",
                "TRANSMISSION-MODE-TRUE-TIMING",
                "CYCLIC-TIMING",
                "TIME-PERIOD",
                "VALUE",
            ]
        } else {
            &[
                "I-PDU-TIMING-SPECIFICATION",
                "CYCLIC-TIMING",
                "REPEATING-TIME",
                "VALUE",
            ]
        };
        let Some(node) = self.index.one(pdu, steps)? else {
            return Ok(None);
        };
        let time = Duration::try_from_secs_f64(float(node)?);
        let time = time.map_err(|_| problem(node, "this is no cycle time"))?;
        Ok(Some(time).filter(|time| !time.is_zero()))
    }

    fn container(
        &mut self,
        pdu: Xml<'a, 'i>,
        frame: &str,
        selectors: &mut u32,
        depth: usize,
    ) -> Parsed<Pdu> {
        let header = self.index.text(pdu, &["HEADER-TYPE"])?.unwrap_or_default();
        if header != "SHORT-HEADER" {
            let text = format!("`{frame}` is a container with `{header}`, which isn't supported");
            return Err(problem(pdu, text));
        }
        let steps = [
            "CONTAINED-PDU-TRIGGERING-REFS",
            "*CONTAINED-PDU-TRIGGERING",
            "I-PDU",
        ];
        let mut content = Pdu::default();
        let (mut messages, mut contained) = (Vec::new(), Vec::new());
        for inner in self.index.all(pdu, &steps)? {
            if is(inner, "CONTAINER-I-PDU") {
                return Err(problem(inner, "a container is in another one"));
            }
            let index = &self.index;
            let steps = ["CONTAINED-I-PDU-PROPS", "HEADER-ID-SHORT-HEADER"];
            let header: Option<u32> = index.int(inner, &steps)?;
            let header = header.filter(|header| *header < 1 << 24);
            let missing = || problem(inner, "a PDU in a container has no header");
            let header = header.ok_or_else(missing)?;
            let length = index.need_int(inner, "LENGTH")?;
            let unused = index.int(inner, &["UNUSED-BIT-PATTERN"])?;
            // It has no identifier of its own.
            let mut message =
                MessageDef::new(index.name(inner)?, canbus_core::StandardId::ZERO, length);
            message.header_id = Some(header);
            message.comment = index.comment(inner)?;
            let inside = self.pdu(inner, frame, selectors, depth + 1)?;
            let mut paths = Paths::default();
            self.fill(&mut message, inner, unused, inside, &mut paths)?;
            paths.own.push(self.index.path(inner).to_owned());
            content.paths.extend(paths.own.iter().cloned());
            messages.push(message);
            contained.push(paths.own);
        }
        content.container = Some((messages, contained));
        Ok(content)
    }

    fn multiplexed(
        &mut self,
        pdu: Xml<'a, 'i>,
        frame: &str,
        selectors: &mut u32,
        depth: usize,
    ) -> Parsed<Pdu> {
        let index = &self.index;
        let start: u32 = index.need_int(pdu, "SELECTOR-FIELD-START-POSITION")?;
        let length = index.need_int(pdu, "SELECTOR-FIELD-LENGTH")?;
        let mut selector = Signal::new(format!("{frame}_selector{selectors}"), start, length);
        selector.byte_order = index.byte_order(pdu, "SELECTOR-FIELD-BYTE-ORDER")?;
        selector.is_multiplexer = true;
        *selectors += 1;

        let (dynamic, fixed): (&[&str], &[&str]) = if self.version == Version::V4 {
            (
                &[
                    "DYNAMIC-PARTS",
                    "*DYNAMIC-PART",
                    "DYNAMIC-PART-ALTERNATIVES",
                    "*DYNAMIC-PART-ALTERNATIVE",
                ],
                &["STATIC-PARTS", "*STATIC-PART", "I-PDU"],
            )
        } else {
            (
                &[
                    "DYNAMIC-PART",
                    "DYNAMIC-PART-ALTERNATIVES",
                    "*DYNAMIC-PART-ALTERNATIVE",
                ],
                &["STATIC-PART", "I-PDU"],
            )
        };
        let alternatives = index.all(pdu, dynamic)?;
        let fixed = index.all(pdu, fixed)?;
        let mut content = Pdu::default();
        for alternative in alternatives {
            let index = &self.index;
            let code: u64 = index.need_int(alternative, "SELECTOR-FIELD-CODE")?;
            let inner = index.need(alternative, &["I-PDU"])?;
            if index.text(alternative, &["INITIAL-DYNAMIC-PART"])? == Some("true") {
                #[allow(clippy::cast_precision_loss)] // codes have few bits
                let initial = code as f64;
                selector.initial = Some(initial);
            }
            content.paths.push(index.path(inner).to_owned());
            let inside = self.pdu(inner, frame, selectors, depth + 1)?;
            content.paths.extend(inside.paths);
            // The shortest is that of the whole message.
            let times = content.cycle_time.into_iter().chain(inside.cycle_time);
            content.cycle_time = times.min();
            for mut signal in inside.signals {
                // Each alternative has the selector too, which can name its values.
                if signal.start == selector.start && signal.length == selector.length {
                    for (value, name) in signal.choices.iter() {
                        selector.choices.insert(value, name);
                    }
                    continue;
                }
                signal
                    .multiplexer
                    .get_or_insert_with(|| Multiplexer::new(&selector.name, code));
                content.signals.push(signal);
            }
        }
        for inner in fixed {
            content.paths.push(self.index.path(inner).to_owned());
            let inside = self.pdu(inner, frame, selectors, depth + 1)?;
            content.paths.extend(inside.paths);
            content.signals.extend(inside.signals);
        }
        content.signals.insert(0, selector);
        Ok(content)
    }

    fn signals(&mut self, pdu: Xml<'a, 'i>) -> Parsed<Vec<Signal>> {
        // Network management has its own name for the same.
        let lists = match self.version {
            Version::V4 => ["I-SIGNAL-TO-PDU-MAPPINGS", "I-SIGNAL-TO-I-PDU-MAPPINGS"],
            Version::V3 => ["SIGNAL-TO-PDU-MAPPINGS", "I-SIGNAL-TO-I-PDU-MAPPINGS"],
        };
        let mut signals = Vec::new();
        for list in lists {
            for mapping in self.index.all(pdu, &[list, "*I-SIGNAL-TO-I-PDU-MAPPING"])? {
                signals.extend(self.signal(mapping)?);
            }
        }
        Ok(signals)
    }

    /// `None` for groups of signals, which are in the PDU one by one as well.
    fn signal(&mut self, mapping: Xml<'a, 'i>) -> Parsed<Option<Signal>> {
        let index = &self.index;
        let step = match self.version {
            Version::V4 => "I-SIGNAL",
            Version::V3 => "SIGNAL",
        };
        let Some(node) = index.one(mapping, &[step])? else {
            return Ok(None);
        };
        let system = index.one(node, &["SYSTEM-SIGNAL"])?;
        if system.is_some_and(|system| !is(system, "SYSTEM-SIGNAL")) {
            return Ok(None);
        }
        let mut length = index.int(node, &["LENGTH"])?;
        if let (None, Version::V3, Some(system)) = (length, self.version, system) {
            length = index.int(system, &["LENGTH"])?;
        }
        let name = index.name(node)?;
        let length = length.ok_or_else(|| problem(node, format!("`{name}` has no length")))?;
        let start = index.need_int(mapping, "START-POSITION")?;
        let mut signal = Signal::new(name, start, length);
        signal.byte_order = index.byte_order(mapping, "PACKING-BYTE-ORDER")?;
        signal.value_type = self.value_type(node)?;
        signal.initial = self.initial(node, system)?;
        if let Some(system) = system {
            signal.comment = self.index.comment(system)?;
            let method = self.compu_method(system)?;
            signal.unit = self.unit(system, method)?;
            if let Some(method) = method {
                let scaling = self.scaling(method)?;
                signal.scale = scaling.scale;
                signal.offset = scaling.offset;
                signal.minimum = scaling.minimum;
                signal.maximum = scaling.maximum;
                signal.choices = scaling.choices;
            }
        }
        Ok(Some(signal))
    }

    fn value_type(&self, signal: Xml<'a, 'i>) -> Parsed<ValueType> {
        let steps = [
            "NETWORK-REPRESENTATION-PROPS",
            "SW-DATA-DEF-PROPS-VARIANTS",
            "SW-DATA-DEF-PROPS-CONDITIONAL",
            "BASE-TYPE",
        ];
        let Some(base) = self.index.one(signal, &steps)? else {
            return Ok(ValueType::Unsigned);
        };
        let encoding = self.index.need(base, &["BASE-TYPE-ENCODING"])?;
        Ok(match text(encoding) {
            "2C" | "1C" | "SM" => ValueType::Signed,
            "IEEE754" => ValueType::Float,
            _ => ValueType::Unsigned,
        })
    }

    fn initial(&mut self, signal: Xml<'a, 'i>, system: Option<Xml<'a, 'i>>) -> Parsed<Option<f64>> {
        const NUMBER: [&str; 2] = ["NUMERICAL-VALUE-SPECIFICATION", "VALUE"];
        let index = &self.index;
        let node = match (self.version, system) {
            (Version::V4, _) => {
                let direct = index.one(signal, &["INIT-VALUE", NUMBER[0], NUMBER[1]])?;
                let constant = ["INIT-VALUE", "CONSTANT-REFERENCE", "CONSTANT", "VALUE-SPEC"];
                let constant = [&constant[..], &NUMBER].concat();
                direct.map_or_else(|| index.one(signal, &constant), |node| Ok(Some(node)))?
            }
            (Version::V3, None) => None,
            (Version::V3, Some(system)) => {
                // Leading nowhere is common.
                let reference = child(system, "INIT-VALUE-REF");
                let literal = reference.and_then(|r| index.follow(r).ok());
                literal.and_then(|literal| child(literal, "VALUE"))
            }
        };
        let Some(node) = node else {
            return Ok(None);
        };
        match float(node) {
            Ok(value) => Ok(Some(value)),
            Err(problem) => {
                self.report.warn(problem.line, problem.text);
                Ok(None)
            }
        }
    }

    fn compu_method(&self, system: Xml<'a, 'i>) -> Parsed<Option<Xml<'a, 'i>>> {
        let steps: &[&str] = if self.version == Version::V4 {
            &[
                "PHYSICAL-PROPS",
                "SW-DATA-DEF-PROPS-VARIANTS",
                "SW-DATA-DEF-PROPS-CONDITIONAL",
                "COMPU-METHOD",
            ]
        } else {
            &["DATA-TYPE", "SW-DATA-DEF-PROPS", "COMPU-METHOD"]
        };
        self.index.one(system, steps)
    }

    fn unit(&self, system: Xml<'a, 'i>, method: Option<Xml<'a, 'i>>) -> Parsed<Option<String>> {
        let steps = [
            "PHYSICAL-PROPS",
            "SW-DATA-DEF-PROPS-VARIANTS",
            "SW-DATA-DEF-PROPS-CONDITIONAL",
            "UNIT",
            "DISPLAY-NAME",
        ];
        let mut unit = self.index.text(system, &steps)?;
        if let (None, Some(method)) = (unit, method) {
            unit = self.index.text(method, &["UNIT", "DISPLAY-NAME"])?;
        }
        let unit = unit.filter(|unit| !unit.is_empty() && *unit != "NoUnit");
        Ok(unit.map(str::to_owned))
    }

    fn scaling(&mut self, method: Xml<'a, 'i>) -> Parsed<Scaling> {
        let mut scaling = Scaling {
            scale: 1.0,
            offset: 0.0,
            minimum: None,
            maximum: None,
            choices: Choices::new(),
        };
        let category = self.index.text(method, &["CATEGORY"])?.unwrap_or_default();
        let (linear, texts) = match category {
            "TEXTTABLE" => (false, true),
            "LINEAR" => (true, false),
            "SCALE_LINEAR_AND_TEXTTABLE" => (true, true),
            "" | "IDENTICAL" => return Ok(scaling),
            other => {
                let text = format!("computation methods `{other}` are not supported");
                self.report.warn(crate::xml::line(method), text);
                return Ok(scaling);
            }
        };
        let steps = ["COMPU-INTERNAL-TO-PHYS", "COMPU-SCALES", "*COMPU-SCALE"];
        let mut is_scaled = false;
        for part in self.index.all(method, &steps)? {
            let name = self.index.text(part, &["COMPU-CONST", "VT"])?;
            let limit = |name| child(part, name).map(float).transpose();
            let limits = (limit("LOWER-LIMIT")?, limit("UPPER-LIMIT")?);
            if let (true, Some(name)) = (texts, name) {
                if let Some(values) = named_values(limits) {
                    for value in values {
                        scaling.choices.insert(value, name);
                    }
                } else {
                    let text = format!("`{name}` is not the name of a value");
                    self.report.warn(crate::xml::line(part), text);
                }
            } else if linear {
                if is_scaled {
                    let text = "the scaling has several parts, which isn't supported";
                    return Err(problem(part, text));
                }
                is_scaled = true;
                (scaling.scale, scaling.offset) = self.coefficients(part)?;
                let ends = (limits.0, limits.1);
                let ends = [ends.0, ends.1].map(|x| x.map(|x| x * scaling.scale + scaling.offset));
                [scaling.minimum, scaling.maximum] = match ends {
                    [Some(a), Some(b)] if limits.0 <= limits.1 => [Some(a.min(b)), Some(a.max(b))],
                    [Some(_), Some(_)] => [None, None],
                    [a, b] if scaling.scale < 0.0 => [b, a],
                    ends => ends,
                };
            }
        }
        Ok(scaling)
    }

    /// The factor and offset.
    fn coefficients(&self, part: Xml<'a, 'i>) -> Parsed<(f64, f64)> {
        let Some(coefficients) = self.index.one(part, &["COMPU-RATIONAL-COEFFS"])? else {
            return Ok((1.0, 0.0));
        };
        let numbers = |name| -> Parsed<Vec<f64>> {
            let nodes = self.index.all(coefficients, &[name, "*V"])?;
            nodes.into_iter().map(float).collect()
        };
        match (
            &numbers("COMPU-NUMERATOR")?[..],
            &numbers("COMPU-DENOMINATOR")?[..],
        ) {
            ([offset, factor], [divisor]) if *divisor != 0.0 => {
                Ok((factor / divisor, offset / divisor))
            }
            _ => Err(problem(coefficients, "this scaling is not linear")),
        }
    }

    /// The names of the nodes that send and receive.
    fn senders_and_receivers(&mut self, ecu: Xml<'a, 'i>) -> Parsed<()> {
        let index = &self.index;
        let name = index.name(ecu)?;
        let (groups, pdus): ([&str; 2], &[&str]) = if self.version == Version::V4 {
            (
                [
                    "ASSOCIATED-COM-I-PDU-GROUP-REFS",
                    "*ASSOCIATED-COM-I-PDU-GROUP",
                ],
                &[
                    "I-SIGNAL-I-PDUS",
                    "*I-SIGNAL-I-PDU-REF-CONDITIONAL",
                    "I-SIGNAL-I-PDU",
                ],
            )
        } else {
            (
                ["ASSOCIATED-I-PDU-GROUP-REFS", "*ASSOCIATED-I-PDU-GROUP"],
                &["I-PDU-REFS", "*I-PDU"],
            )
        };
        let mut found = Vec::new();
        for group in index.all(ecu, &groups)? {
            let sends = match index.text(group, &["COMMUNICATION-DIRECTION"])? {
                Some("IN") => false,
                Some("OUT") => true,
                _ => continue,
            };
            for pdu in index.all(group, pdus)? {
                found.push((index.path(pdu).to_owned(), sends));
            }
        }
        for (path, sends) in found {
            self.connect(&path, name, sends);
        }
        Ok(())
    }

    fn network_management(&mut self, config: Xml<'a, 'i>) -> Parsed<()> {
        let index = &self.index;
        let steps = ["NM-CLUSTERS", "*CAN-NM-CLUSTER", "NM-NODES", "*CAN-NM-NODE"];
        let mut found = Vec::new();
        for node in index.all(config, &steps)? {
            let Some(controller) = child(node, "CONTROLLER-REF") else {
                continue;
            };
            // The controller belongs to the control unit.
            let path = index.target_path(controller)?;
            let ecu = path
                .rsplit_once('/')
                .and_then(|(ecu, _)| index.by_path.get(ecu));
            let Some(ecu) = ecu.filter(|ecu| is(**ecu, "ECU-INSTANCE")) else {
                continue;
            };
            let name = index.name(*ecu)?;
            for (steps, sends) in [
                (["RX-NM-PDU-REFS", "*RX-NM-PDU"], false),
                (["TX-NM-PDU-REFS", "*TX-NM-PDU"], true),
            ] {
                for pdu in index.all(node, &steps)? {
                    found.push((index.path(pdu).to_owned(), name, sends));
                }
            }
        }
        for (path, name, sends) in found {
            self.connect(&path, name, sends);
        }
        Ok(())
    }

    /// Notes who sends or receives a PDU.
    fn connect(&mut self, path: &str, node: &str, sends: bool) {
        let add = |nodes: &mut Vec<String>| {
            if !nodes.iter().any(|known| known == node) {
                nodes.push(node.to_owned());
            }
        };
        let connect = |message: &mut MessageDef, own: &[String]| {
            if !own.iter().any(|known| known == path) {
                return;
            }
            if sends {
                add(&mut message.senders);
            } else {
                message
                    .signals
                    .iter_mut()
                    .for_each(|s| add(&mut s.receivers));
            }
        };
        for (message, paths) in self.contents.messages.iter_mut().zip(&self.paths) {
            connect(message, &paths.own);
            let contained = message.container.iter_mut().flat_map(|c| &mut c.messages);
            for (message, paths) in contained.zip(&paths.contained) {
                connect(message, paths);
            }
        }
    }
}

/// The values that a name in a table of texts is for. If one limit is missing, there is one
/// value.
fn named_values(limits: (Option<f64>, Option<f64>)) -> Option<RangeInclusive<i128>> {
    let (from, to) = (limits.0.or(limits.1)?, limits.1.or(limits.0)?);
    if from.fract() != 0.0 || to.fract() != 0.0 || from.abs().max(to.abs()) > 1e20 {
        return None;
    }
    #[allow(clippy::cast_possible_truncation)] // checked
    let (from, to) = (from as i128, to as i128);
    (from <= to && to - from < MAX_NAMED_RANGE).then_some(from..=to)
}
