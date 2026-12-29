//! KCD files.

use std::collections::HashMap;
use std::time::Duration;

use canbus_core::id;
use roxmltree::Node as Xml;

use crate::database::{BusDef, Contents, Node};
use crate::error::{Problem, Report, Result};
use crate::message::MessageDef;
use crate::number::{float, int, prefixed};
use crate::signal::{ByteOrder, Multiplexer, Signal, ValueType};
use crate::xml::{all_text, children, parse, problem};

type Parsed<T> = std::result::Result<T, Problem>;
/// The names of nodes by their identifiers.
type Nodes<'a> = HashMap<&'a str, &'a str>;

pub(crate) fn read(text: &str, report: &mut Report) -> Result<Contents> {
    let document = parse(text)?;
    let root = document.root_element();
    let mut contents = Contents::new();
    if root.tag_name().name() != "NetworkDefinition" {
        report.mistake(problem(root, "this is no KCD file"))?;
        return Ok(contents);
    }
    if let Some(about) = children(root, "Document").next() {
        contents.version = about.attribute("version").map(str::to_owned);
        contents.comment = Some(all_text(about).trim().to_owned()).filter(|c| !c.is_empty());
    }
    let mut nodes = Nodes::new();
    for node in children(root, "Node") {
        let both = attribute(node, "id").and_then(|id| Ok((id, attribute(node, "name")?)));
        if let Some((id, name)) = report.tolerate(both)? {
            nodes.insert(id, name);
            contents.nodes.push(Node::new(name));
        }
    }
    for bus in children(root, "Bus") {
        let Some(name) = report.tolerate(attribute(bus, "name"))? else {
            continue;
        };
        let mut def = BusDef::new(name);
        def.bitrate = Some(match bus.attribute("baudrate") {
            Some(bitrate) => int(bitrate).unwrap_or(0),
            None => 500_000, // as the format says
        })
        .filter(|bitrate| *bitrate > 0);
        contents.buses.push(def);
        for message in children(bus, "Message") {
            let message = read_message(message, name, &nodes, report);
            contents.messages.extend(report.tolerate(message)?);
        }
    }
    Ok(contents)
}

fn attribute<'a>(node: Xml<'a, '_>, name: &str) -> Parsed<&'a str> {
    node.attribute(name).ok_or_else(|| {
        let element = node.tag_name().name();
        problem(node, format!("`{element}` has no attribute `{name}`"))
    })
}

/// An attribute that is a number.
fn number<T>(
    node: Xml<'_, '_>,
    name: &str,
    parse: impl Fn(&str) -> Option<T>,
) -> Parsed<Option<T>> {
    let Some(text) = node.attribute(name) else {
        return Ok(None);
    };
    let value = parse(text.trim());
    let wrong = || problem(node, format!("`{text}` is not a value for `{name}`"));
    value.map(Some).ok_or_else(wrong)
}

fn notes(node: Xml<'_, '_>) -> Option<String> {
    let notes = children(node, "Notes").next().map(all_text);
    notes.filter(|notes| !notes.is_empty())
}

fn node_names(parent: Option<Xml<'_, '_>>, nodes: &Nodes<'_>, report: &mut Report) -> Vec<String> {
    let references = parent
        .into_iter()
        .flat_map(|parent| children(parent, "NodeRef"));
    let mut names = Vec::new();
    for reference in references {
        let id = reference.attribute("id").unwrap_or_default();
        match nodes.get(id) {
            Some(name) => names.push((*name).to_owned()),
            None => report.warn(
                crate::xml::line(reference),
                format!("there is no node `{id}`"),
            ),
        }
    }
    names
}

fn read_message(
    node: Xml<'_, '_>,
    bus: &str,
    nodes: &Nodes<'_>,
    report: &mut Report,
) -> Parsed<MessageDef> {
    let name = attribute(node, "name")?;
    let raw = attribute(node, "id")?;
    let wrong_id = || problem(node, format!("`{raw}` is not an identifier for `{name}`"));
    let raw = prefixed(raw).ok_or_else(wrong_id)?;
    let id = if node.attribute("format") == Some("extended") {
        u32::try_from(raw)
            .ok()
            .and_then(|raw| id::extended(raw).ok())
    } else {
        u16::try_from(raw)
            .ok()
            .and_then(|raw| id::standard(raw).ok())
    };
    let mut message = MessageDef::new(name, id.ok_or_else(wrong_id)?, 0);
    for multiplex in children(node, "Multiplex") {
        let mut multiplexer = read_signal(multiplex, nodes, report)?;
        multiplexer.is_multiplexer = true;
        let name = multiplexer.name.clone();
        message.signals.push(multiplexer);
        for group in children(multiplex, "MuxGroup") {
            let value: Option<u64> = number(group, "count", int)?;
            let value = value.ok_or_else(|| problem(group, "`MuxGroup` has no `count`"))?;
            for signal in children(group, "Signal") {
                let mut signal = read_signal(signal, nodes, report)?;
                signal.multiplexer = Some(Multiplexer::new(&name, value));
                message.signals.push(signal);
            }
        }
    }
    for signal in children(node, "Signal") {
        message.signals.push(read_signal(signal, nodes, report)?);
    }
    message.length = match node.attribute("length") {
        None | Some("auto") => {
            let ends = message.signals.iter().map(|signal| {
                let start = from_first(signal.start, signal.byte_order);
                (u64::from(start) + u64::from(signal.length)).div_ceil(8)
            });
            let length = ends.max().unwrap_or(0);
            u16::try_from(length).map_err(|_| problem(node, "the message is too long"))?
        }
        Some(_) => number(node, "length", int)?.unwrap_or(0),
    };
    let interval: Option<u32> = number(node, "interval", int)?;
    message.cycle_time = interval
        .filter(|ms| *ms > 0)
        .map(|ms| Duration::from_millis(ms.into()));
    message.comment = notes(node);
    message.senders = node_names(children(node, "Producer").next(), nodes, report);
    message.bus = Some(bus.to_owned());
    Ok(message)
}

/// Between counting the bits of each byte from the lowest and from the highest.
pub(crate) fn from_first(bit: u32, order: ByteOrder) -> u32 {
    match order {
        ByteOrder::LittleEndian => bit,
        ByteOrder::BigEndian => bit / 8 * 8 + (7 - bit % 8),
    }
}

fn read_signal(node: Xml<'_, '_>, nodes: &Nodes<'_>, report: &mut Report) -> Parsed<Signal> {
    let name = attribute(node, "name")?;
    let offset = number(node, "offset", int)?.unwrap_or(0);
    let length = number(node, "length", int)?.unwrap_or(1);
    let mut signal = Signal::new(name, offset, length);
    if node.attribute("endianess") == Some("big") {
        signal.byte_order = ByteOrder::BigEndian;
        signal.start = from_first(offset, ByteOrder::BigEndian);
    }
    if let Some(value) = children(node, "Value").next() {
        signal.minimum = number(value, "min", float)?;
        signal.maximum = number(value, "max", float)?;
        signal.scale = number(value, "slope", float)?.unwrap_or(1.0);
        signal.offset = number(value, "intercept", float)?.unwrap_or(0.0);
        signal.unit = value.attribute("unit").map(str::to_owned);
        signal.value_type = match value.attribute("type") {
            Some("signed") => ValueType::Signed,
            Some("single" | "double") => ValueType::Float,
            _ => ValueType::Unsigned,
        };
    }
    for label in children(node, "LabelSet").flat_map(|set| children(set, "Label")) {
        let value: i128 = number(label, "value", prefixed)?
            .ok_or_else(|| problem(label, "`Label` has no `value`"))?;
        signal.choices.insert(value, attribute(label, "name")?);
    }
    signal.comment = notes(node);
    signal.receivers = node_names(children(node, "Consumer").next(), nodes, report);
    Ok(signal)
}
