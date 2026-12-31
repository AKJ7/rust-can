//! Writing LDF files.

use std::fmt::{self, Display, Write as _};
use std::time::Duration;

use super::{
    Encoding, EncodingValue, Initial, Ldf, LdfCommand, LdfFrame, LdfSignal, NodeAttributes,
};
use crate::signal::ByteOrder;

struct Ms(Duration);

impl Display for Ms {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        #[allow(clippy::cast_precision_loss)] // up to 104 days are exact
        let nanos = self.0.as_nanos() as f64;
        write!(f, "{} ms", nanos / 1e6)
    }
}

/// Bytes as `0x01, 0xFF`.
struct Hex<'a>(&'a [u8]);

impl Display for Hex<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for (i, byte) in self.0.iter().enumerate() {
            let comma = if i == 0 { "" } else { ", " };
            write!(f, "{comma}0x{byte:02X}")?;
        }
        Ok(())
    }
}

/// A text in quotes. As the format has no way to write one in it, `"` becomes `'`, unless it
/// has a backslash.
struct Quoted<'a>(&'a str);

impl Display for Quoted<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_char('"')?;
        let mut escaped = false;
        for c in self.0.chars() {
            f.write_char(if c == '"' && !escaped { '\'' } else { c })?;
            escaped = c == '\\' && !escaped;
        }
        f.write_str(if escaped { "\\\"" } else { "\"" })
    }
}

struct Writer {
    text: String,
    depth: usize,
}

impl Writer {
    fn line(&mut self, line: impl Display) {
        // Writing to a string can't fail.
        let _ = writeln!(self.text, "{:1$}{line}", "", 2 * self.depth);
    }

    fn block(&mut self, head: impl Display, content: impl FnOnce(&mut Self)) {
        self.line(format_args!("{head} {{"));
        self.depth += 1;
        content(self);
        self.depth -= 1;
        self.line("}");
    }

    /// A section, unless it is empty.
    fn section<T>(&mut self, name: &str, entries: &[T], write: impl Fn(&mut Self, &T)) {
        if entries.is_empty() {
            return;
        }
        self.text.push('\n');
        self.block(name, |w| entries.iter().for_each(|entry| write(w, entry)));
    }

    fn positions(&mut self, head: impl Display, signals: &[(String, u32)]) {
        self.block(head, |w| {
            for (name, bit) in signals {
                w.line(format_args!("{name}, {bit};"));
            }
        });
    }
}

fn signal(signal: &LdfSignal) -> String {
    let initial = match &signal.initial {
        Initial::Number(value) => value.to_string(),
        Initial::Bytes(bytes) => format!("{{{}}}", Hex(bytes)),
    };
    let mut line = format!("{}: {}, {initial}", signal.name, signal.width);
    let nodes = [&signal.publisher].into_iter().chain(&signal.subscribers);
    for node in nodes.filter(|node| !node.is_empty()) {
        line.push_str(", ");
        line.push_str(node);
    }
    line + ";"
}

fn frame(w: &mut Writer, frame: &LdfFrame) {
    let mut head = format!("{}: 0x{:02X}", frame.name, frame.id.as_raw());
    if !frame.publisher.is_empty() {
        let _ = write!(head, ", {}", frame.publisher);
        if let Some(size) = frame.size {
            let _ = write!(head, ", {size}");
        }
    }
    w.positions(head, &frame.signals);
}

fn node(w: &mut Writer, node: &NodeAttributes) {
    w.block(&node.name, |w| {
        let mut set = |name: &str, value: Option<String>| {
            if let Some(value) = value {
                w.line(format_args!("{name} = {value};"));
            }
        };
        let nad = |nad: Option<u8>| nad.map(|nad| format!("0x{nad:02X}"));
        let ms = |time: Option<Duration>| time.map(|time| Ms(time).to_string());
        let protocol = node.protocol.as_ref();
        set("LIN_protocol", protocol.map(|p| Quoted(p).to_string()));
        set("configured_NAD", nad(node.configured_nad));
        set("initial_NAD", nad(node.initial_nad));
        let product = node.product_id.map(|(supplier, function, variant)| {
            let variant = variant.map_or(String::new(), |v| format!(", {v}"));
            format!("0x{supplier:04X}, 0x{function:04X}{variant}")
        });
        set("product_id", product);
        set("response_error", node.response_error.clone());
        let faults = &node.fault_state_signals;
        let faults = (!faults.is_empty()).then(|| faults.join(", "));
        set("fault_state_signals", faults);
        set("P2_min", ms(node.p2_min));
        set("ST_min", ms(node.st_min));
        set("N_As_timeout", ms(node.n_as_timeout));
        set("N_Cr_timeout", ms(node.n_cr_timeout));
        let tolerance = node.response_tolerance.map(|t| format!("{t} %"));
        set("response_tolerance", tolerance);
        set("wakeup_time", ms(node.wakeup_time));
        set("poweron_time", ms(node.poweron_time));
        if !node.configurable_frames.is_empty() {
            w.block("configurable_frames", |w| {
                for (name, message) in &node.configurable_frames {
                    match message {
                        Some(message) => w.line(format_args!("{name} = 0x{message:04X};")),
                        None => w.line(format_args!("{name};")),
                    }
                }
            });
        }
    });
}

impl Display for LdfCommand {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Frame(name) => f.write_str(name),
            Self::MasterRequest => f.write_str("MasterReq"),
            Self::SlaveResponse => f.write_str("SlaveResp"),
            Self::AssignNad(node) => write!(f, "AssignNAD {{ {node} }}"),
            Self::ConditionalChangeNad(bytes) => {
                write!(f, "ConditionalChangeNAD {{ {} }}", Hex(bytes))
            }
            Self::DataDump(node, bytes) => write!(f, "DataDump {{ {node}, {} }}", Hex(bytes)),
            Self::SaveConfiguration(node) => write!(f, "SaveConfiguration {{ {node} }}"),
            Self::AssignFrameIdRange(node, first, None) => {
                write!(f, "AssignFrameIdRange {{ {node}, {first} }}")
            }
            Self::AssignFrameIdRange(node, first, Some(ids)) => {
                write!(f, "AssignFrameIdRange {{ {node}, {first}, {} }}", Hex(ids))
            }
            Self::AssignFrameId(node, frame) => write!(f, "AssignFrameId {{ {node}, {frame} }}"),
            Self::UnassignFrameId(node, frame) => {
                write!(f, "UnassignFrameId {{ {node}, {frame} }}")
            }
            Self::FreeFormat(bytes) => write!(f, "FreeFormat {{ {} }}", Hex(bytes)),
        }
    }
}

fn encoding(w: &mut Writer, encoding: &Encoding) {
    let comma = |text: &Option<String>| {
        let text = text.as_ref();
        text.map_or(String::new(), |text| format!(", {}", Quoted(text)))
    };
    w.block(&encoding.name, |w| {
        for value in &encoding.values {
            match value {
                EncodingValue::Logical(value, text) => {
                    w.line(format_args!("logical_value, {value}{};", comma(text)));
                }
                EncodingValue::Physical(range) => w.line(format_args!(
                    "physical_value, {}, {}, {}, {}{};",
                    range.minimum,
                    range.maximum,
                    range.scale,
                    range.offset,
                    comma(&range.unit)
                )),
                EncodingValue::Bcd => w.line("bcd_value;"),
                EncodingValue::Ascii => w.line("ascii_value;"),
            }
        }
    });
}

impl Ldf {
    /// The text of a file. Names are written as they are, so they have to be possible ones:
    /// letters, digits and `_`.
    pub fn to_text(&self) -> String {
        let mut w = Writer {
            text: String::new(),
            depth: 0,
        };
        w.line("LIN_description_file;");
        let (protocol, language) = (&self.protocol_version, &self.language_version);
        w.line(format_args!("LIN_protocol_version = {};", Quoted(protocol)));
        w.line(format_args!("LIN_language_version = {};", Quoted(language)));
        if let Some(revision) = &self.file_revision {
            w.line(format_args!("LDF_file_revision = {};", Quoted(revision)));
        }
        let speed = f64::from(self.baudrate) / 1000.0;
        w.line(format_args!("LIN_speed = {speed} kbps;"));
        if let Some(name) = &self.channel_name {
            w.line(format_args!("Channel_name = {};", Quoted(name)));
        }
        match self.byte_order {
            None => {}
            Some(ByteOrder::BigEndian) => w.line("LIN_sig_byte_order_big_endian;"),
            Some(ByteOrder::LittleEndian) => w.line("LIN_sig_byte_order_little_endian;"),
        }

        w.section("Nodes", &[()], |w, ()| {
            let master = &self.master;
            let mut line = format!(
                "Master: {}, {}, {}",
                master.name,
                Ms(master.time_base),
                Ms(master.jitter)
            );
            if let (Some(bits), Some(tolerance)) = (master.header_bits, master.response_tolerance) {
                let _ = write!(line, ", {bits} bits, {tolerance} %");
            }
            w.line(line + ";");
            if !self.slaves.is_empty() {
                w.line(format_args!("Slaves: {};", self.slaves.join(", ")));
            }
        });
        w.section("composite", &self.compositions, |w, configuration| {
            w.block(format_args!("configuration {}", configuration.name), |w| {
                for (name, nodes) in &configuration.devices {
                    w.line(format_args!("{name} {{ {} }}", nodes.join(", ")));
                }
            });
        });
        w.section("Signals", &self.signals, |w, s| w.line(signal(s)));
        w.section("Diagnostic_signals", &self.diagnostic_signals, |w, s| {
            w.line(signal(s));
        });
        w.section("Frames", &self.frames, frame);
        w.section("Sporadic_frames", &self.sporadic_frames, |w, f| {
            w.line(format_args!("{}: {};", f.name, f.frames.join(", ")));
        });
        let events = &self.event_triggered_frames;
        w.section("Event_triggered_frames", events, |w, f| {
            let table = f.collision_schedule.as_ref();
            let table = table.map_or(String::new(), |table| format!("{table}, "));
            let (id, frames) = (f.id.as_raw(), f.frames.join(", "));
            w.line(format_args!("{}: {table}0x{id:02X}, {frames};", f.name));
        });
        w.section("Diagnostic_frames", &self.diagnostic_frames, frame);
        let addresses = &self.diagnostic_addresses;
        w.section("Diagnostic_addresses", addresses, |w, (node, address)| {
            w.line(format_args!("{node}: 0x{address:02X};"));
        });
        w.section("Node_attributes", &self.node_attributes, node);
        w.section("Schedule_tables", &self.schedules, |w, schedule| {
            w.block(&schedule.name, |w| {
                for (command, delay) in &schedule.slots {
                    w.line(format_args!("{command} delay {};", Ms(*delay)));
                }
            });
        });
        w.section("Signal_groups", &self.signal_groups, |w, group| {
            w.positions(
                format_args!("{}: {}", group.name, group.width),
                &group.signals,
            );
        });
        w.section("Signal_encoding_types", &self.encodings, encoding);
        w.section("Signal_representation", &self.representations, |w, r| {
            w.line(format_args!("{}: {};", r.encoding, r.signals.join(", ")));
        });
        w.text
    }
}
