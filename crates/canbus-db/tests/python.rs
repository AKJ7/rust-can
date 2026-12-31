//! Against cantools: the same files, random frames, and the same values in both directions.
//!
//! The tests run if `CANBUS_TEST_PYTHON` is a Python that has cantools. They also read the
//! files in `CANBUS_TEST_DATABASES`, separated as in `PATH`.

use std::env;
use std::fmt::Write as _;
use std::fs;
use std::io::{BufRead as _, BufReader, Write as _};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, ChildStdout, Command, Stdio};

use canbus_core::IdExt as _;
use canbus_db::{
    ByteOrder, Contents, Database, Decoded, EncodeOptions, Format, Input, LoadOptions, MessageDef,
    MessageRef, Raw, Signal, ValueType,
};

struct Cantools {
    child: Child,
    input: ChildStdin,
    output: BufReader<ChildStdout>,
}

impl Cantools {
    fn start() -> Option<Self> {
        let Some(python) = env::var_os("CANBUS_TEST_PYTHON") else {
            eprintln!("skipped: CANBUS_TEST_PYTHON is not set");
            return None;
        };
        let script = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/python/databases.py");
        let mut child = Command::new(python)
            .arg(script)
            .env("PYTHONDONTWRITEBYTECODE", "1")
            .env("PYTHONIOENCODING", "utf-8")
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .unwrap();
        let mut cantools = Self {
            input: child.stdin.take().unwrap(),
            output: BufReader::new(child.stdout.take().unwrap()),
            child,
        };
        assert_eq!(cantools.line(), "ready");
        Some(cantools)
    }

    fn line(&mut self) -> String {
        let mut line = String::new();
        let length = self.output.read_line(&mut line).unwrap();
        assert!(length > 0, "the script has ended");
        line.truncate(line.trim_end_matches(['\n', '\r']).len());
        line
    }

    fn read(&mut self, path: &Path, encoding: &str) -> Vec<String> {
        writeln!(self.input, "{}\t{encoding}", path.display()).unwrap();
        let mut lines = Vec::new();
        loop {
            match self.line() {
                line if line == "end" => return lines,
                line => lines.push(line),
            }
        }
    }
}

impl Drop for Cantools {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

fn number(value: Option<f64>) -> String {
    value.map_or("-".to_owned(), |v| format!("{:016x}", (v + 0.0).to_bits()))
}

fn text(value: Option<&str>) -> String {
    let Some(value) = value else {
        return "-".to_owned();
    };
    let value = value.replace('\\', "\\\\").replace('\n', "\\n");
    format!("\"{}", value.replace('\t', "\\t").replace('\r', "\\r"))
}

fn sorted(names: &[String]) -> String {
    let mut names = names.to_vec();
    names.sort();
    text(Some(&names.join(",")))
}

fn or_dash(value: Option<impl ToString>) -> String {
    value.map_or("-".to_owned(), |value| value.to_string())
}

fn describe_signal(signal: &Signal, format: Format) -> String {
    let mut choices: Vec<_> = signal.choices.iter().collect();
    choices.sort_unstable();
    let choices: Vec<String> = choices
        .iter()
        .map(|(v, name)| format!("{v}={name}"))
        .collect();
    let multiplexer = signal.multiplexer.as_ref();
    let mut codes: Vec<u64> = multiplexer
        .iter()
        .flat_map(|m| m.values.iter().cloned().flatten())
        .collect();
    codes.sort_unstable();
    codes.dedup();
    let codes: Vec<String> = codes.iter().map(u64::to_string).collect();
    // cantools gets these wrong with a negative factor.
    let limits = if format == Format::Arxml && signal.scale < 0.0 {
        ["*".to_owned(), "*".to_owned()]
    } else {
        // Where cantools has infinity
        let limit = |limit: Option<f64>| match limit {
            Some(f64::MIN | f64::MAX) => "*".to_owned(),
            limit => number(limit),
        };
        [limit(signal.minimum), limit(signal.maximum)]
    };
    let order = match signal.byte_order {
        ByteOrder::LittleEndian => "little",
        ByteOrder::BigEndian => "big",
    };
    let value_type = match signal.value_type {
        ValueType::Unsigned => "unsigned",
        ValueType::Signed => "signed",
        ValueType::Float => "float",
    };
    // cantools doesn't look at the default of the attribute, which is 0 in our files.
    let initial = match signal.initial {
        Some(0.0) if format == Format::Dbc => "*".to_owned(),
        initial => number(initial),
    };
    // cantools writes its own for what secures a message, which isn't in the file.
    let comment = match signal.comment.as_deref() {
        None if format == Format::Arxml => "*".to_owned(),
        comment => text(comment),
    };
    let [minimum, maximum] = limits;
    [
        "signal".to_owned(),
        text(Some(&signal.name)),
        signal.start.to_string(),
        signal.length.to_string(),
        order.to_owned(),
        value_type.to_owned(),
        number(Some(signal.scale)),
        number(Some(signal.offset)),
        minimum,
        maximum,
        text(signal.unit.as_deref()),
        comment,
        initial,
        or_dash(signal.spn),
        if signal.is_multiplexer {
            "multiplexer"
        } else {
            "-"
        }
        .to_owned(),
        text(multiplexer.map(|m| m.signal.as_str())),
        codes.join(","),
        sorted(&signal.receivers),
        text(Some(&choices.join(","))),
    ]
    .join("\t")
}

fn describe(message: &MessageDef, format: Format, lines: &mut Vec<String>) {
    let header = message.header_id;
    let inner = message.container.iter().flat_map(|c| &c.messages);
    let id = message.id;
    let is_fd = match format {
        // cantools doesn't look at it.
        Format::Sym => "*",
        _ if message.is_fd => "fd",
        _ => "-",
    };
    let line = [
        "message".to_owned(),
        text(Some(&message.name)),
        header.map_or(format!("{:X}", id.as_raw()), |_| "-".to_owned()),
        if id.is_extended() {
            "extended"
        } else {
            "standard"
        }
        .to_owned(),
        or_dash(header.map(|header| format!("{header:X}"))),
        message.length.to_string(),
        is_fd.to_owned(),
        if message.is_j1939 { "j1939" } else { "-" }.to_owned(),
        or_dash(message.cycle_time.map(|time| time.as_millis())),
        text(message.comment.as_deref()),
        sorted(&message.senders),
        text(message.bus.as_deref()),
        inner.clone().count().to_string(),
    ];
    lines.push(line.join("\t"));
    let mut signals: Vec<&Signal> = message.signals.iter().collect();
    signals.sort_by_key(|signal| &signal.name);
    lines.extend(signals.iter().map(|s| describe_signal(s, format)));
    inner.for_each(|message| describe(message, format, lines));
}

/// Fields that are `*` can be anything.
fn assert_same(ours: &str, theirs: &str, about: &str) {
    let (a, b): (Vec<&str>, Vec<&str>) = (ours.split('\t').collect(), theirs.split('\t').collect());
    let same = a.len() == b.len() && a.iter().zip(&b).all(|(a, b)| *a == "*" || a == b);
    assert!(same, "{about}\n    ours: {ours}\ncantools: {theirs}");
}

fn values(decoded: &Decoded<'_>, prefix: &str) -> Vec<[String; 4]> {
    let mut found = Vec::new();
    for signal in &decoded.signals {
        let raw = match &signal.raw {
            Raw::Float(value) => number(Some(*value)),
            raw => raw.to_string(),
        };
        let name = format!("{prefix}{}", signal.signal.name);
        let scaled = number(Some(signal.value()));
        found.push([name, raw, scaled, text(signal.choice())]);
    }
    for contained in &decoded.contained {
        if let Some(message) = &contained.message {
            found.extend(values(message, &format!("{}.", message.message.name)));
        }
    }
    found.sort();
    found
}

fn bytes(hex: &str) -> Vec<u8> {
    let digits = |at| u8::from_str_radix(&hex[at..at + 2], 16).unwrap();
    (0..hex.len()).step_by(2).map(digits).collect()
}

/// Near enough for a number that was calculated in another order.
#[allow(clippy::float_cmp)] // not only
fn is_near(a: &str, b: &str) -> bool {
    let value = |hex| f64::from_bits(u64::from_str_radix(hex, 16).unwrap());
    let (a, b) = (value(a), value(b));
    a == b || (a - b).abs() <= 1e-15 * a.abs().max(b.abs())
}

fn check_encoding(
    message: MessageRef<'_>,
    data: &[u8],
    expected: &[u8],
    padded: &[u8],
    about: &str,
) {
    let decoded = message.decode(data);
    let options = EncodeOptions::new().with_ignore_limits(true);
    let raw: Vec<(&str, Input)> = decoded
        .signals
        .iter()
        .map(|s| (s.signal.name.as_str(), Input::Raw(s.raw.clone())))
        .collect();
    assert_eq!(
        message.encode_with(&raw, options).unwrap(),
        expected,
        "{about}"
    );
    let with_padding = message.encode_with(&raw, options.with_pad(true));
    assert_eq!(with_padding.unwrap(), padded, "{about}, padded");
    // Scaling and back has to give the same, as long as an `f64` can hold it.
    if decoded.signals.iter().all(|s| s.signal.length <= 48) {
        let physical = decoded.signals.iter().map(|s| {
            // Of names that several values have, the first one counts.
            let choice = s.choice().filter(|name| {
                let value = s.signal.choices.value(name);
                value == s.raw.to_i128()
            });
            let value = choice.map_or(Input::Float(s.value()), Input::from);
            (s.signal.name.as_str(), value)
        });
        let physical: Vec<(&str, Input)> = physical.collect();
        assert_eq!(
            message.encode_with(&physical, options).unwrap(),
            expected,
            "{about}"
        );
    }
}

/// Compares everything in a file, and returns how many frames there were.
fn compare(cantools: &mut Cantools, path: &Path, format: Format) -> usize {
    // cantools needs to know it.
    let encoding = match String::from_utf8(fs::read(path).unwrap()) {
        Ok(_) => "utf-8",
        Err(_) => "cp1252",
    };
    let options = LoadOptions::new().with_lenient(true).with_format(format);
    let db = options.open(path).unwrap();
    let file = path.file_name().unwrap().to_string_lossy();
    let lines = cantools.read(path, encoding);
    let mut lines = lines.iter().map(String::as_str).peekable();

    let nodes: Vec<&str> = db
        .contents()
        .nodes
        .iter()
        .map(|n| n.name.as_str())
        .collect();
    let nodes = format!("nodes\t{}", text(Some(&nodes.join(","))));
    // cantools has names for the two sides of a symbol file even if nothing uses them.
    if format != Format::Sym {
        assert_same(&nodes, lines.peek().unwrap(), &file);
    }
    lines.next();
    for bus in &db.contents().buses {
        let line = lines.next_if(|line| line.starts_with("bus\t")).unwrap();
        let mut ours = format!("bus\t{}", text(Some(&bus.name)));
        let _ = write!(
            ours,
            "\t{}\t{}",
            or_dash(bus.bitrate),
            or_dash(bus.data_bitrate)
        );
        assert_same(&ours, line, &file);
    }

    let mut messages: Vec<Option<MessageRef<'_>>> = db.messages().map(Some).collect();
    let mut frames = 0;
    while let Some(line) = lines.next() {
        // cantools has them in another order in some formats.
        let fields: Vec<&str> = line.split('\t').collect();
        if fields[0] == "skipped" {
            let at = messages.iter().position(|message| {
                message.is_some_and(|m| format!("{:X}", m.id.as_raw()) == fields[2])
            });
            messages[at.unwrap()] = None;
            continue;
        }
        assert_eq!(fields[0], "message", "{file}: {line}");
        let slot = messages.iter_mut().find(|message| {
            message.is_some_and(|m| {
                text(Some(&m.name)) == fields[1]
                    && format!("{:X}", m.id.as_raw()) == fields[2]
                    && text(m.bus.as_deref()) == fields[11]
            })
        });
        let message = slot.and_then(Option::take);
        let message = message.unwrap_or_else(|| panic!("{file}: missing {line}"));
        let about = format!("{file}: {}", message.name);
        let mut ours = Vec::new();
        describe(&message, format, &mut ours);
        assert_same(&ours[0], line, &about);
        for ours in &ours[1..] {
            assert_same(ours, lines.next().unwrap(), &about);
        }
        while let Some(line) = lines.next_if(|line| line.starts_with("frame\t")) {
            frames += 1;
            let hex = &line[6..];
            let data = bytes(hex);
            let about = format!("{about} {hex}");
            for ours in values(&message.decode(&data), "") {
                let line = lines.next_if(|line| line.starts_with("value\t"));
                let line = line.unwrap_or_else(|| panic!("{about}: only we have {ours:?}"));
                let theirs: Vec<&str> = line.split('\t').skip(1).collect();
                let [name, raw, scaled, choice] = &ours;
                let same = [name, raw, choice] == [theirs[0], theirs[1], theirs[3]]
                    && is_near(scaled, theirs[2]);
                assert!(same, "{about}\n    ours: {ours:?}\ncantools: {theirs:?}");
            }
            if let Some(encoded) = lines.next_if(|line| line.starts_with("encoded\t")) {
                let padded = lines.next().unwrap();
                check_encoding(
                    message,
                    &data,
                    &bytes(&encoded[8..]),
                    &bytes(&padded[7..]),
                    &about,
                );
            }
        }
    }
    let left: Vec<&str> = messages
        .iter()
        .flatten()
        .map(|m| m.definition().name.as_str())
        .collect();
    assert!(left.is_empty(), "{file}: only we have {left:?}");
    frames
}

fn files() -> Vec<PathBuf> {
    let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data");
    let own = fs::read_dir(data)
        .unwrap()
        .map(|entry| entry.unwrap().path());
    let more = env::var_os("CANBUS_TEST_DATABASES").unwrap_or_default();
    let more: Vec<PathBuf> = env::split_paths(&more).filter(|p| p.is_file()).collect();
    let mut files: Vec<PathBuf> = own.chain(more).collect();
    files.sort();
    files
}

#[test]
fn files_are_as_in_cantools() {
    let Some(mut cantools) = Cantools::start() else {
        return;
    };
    for path in files() {
        // cantools can't read all formats.
        let known = |format: &Format| !matches!(format, Format::Dbf | Format::Ldf);
        let Some(format) = Format::from_path(&path).filter(known) else {
            continue;
        };
        let frames = compare(&mut cantools, &path, format);
        eprintln!("{}: {frames} frames", path.display());
        assert!(frames > 0, "{}", path.display());
    }
}

/// What isn't in a DBC file, or is there in another way.
fn as_in_dbc(mut contents: Contents) -> Contents {
    contents
        .messages
        .retain(|message| message.container.is_none());
    contents
}

#[test]
fn cantools_reads_written_files() {
    let Some(mut cantools) = Cantools::start() else {
        return;
    };
    let folder = env::temp_dir().join(format!("canbus-db-{}", std::process::id()));
    fs::create_dir_all(&folder).unwrap();
    for path in files() {
        let db = LoadOptions::new().with_lenient(true).open(&path).unwrap();
        let contents = as_in_dbc(db.into_contents());
        let buses: Vec<Option<String>> = if contents.buses.len() > 1 {
            contents
                .buses
                .iter()
                .map(|bus| Some(bus.name.clone()))
                .collect()
        } else {
            vec![None]
        };
        for bus in buses {
            let mut contents = contents.clone();
            if let Some(bus) = &bus {
                contents.retain_bus(bus);
            }
            let db = Database::new_lenient(contents);
            let name = path
                .file_name()
                .unwrap()
                .to_string_lossy()
                .replace('.', "_");
            let written = folder.join(format!("{name}_{}.dbc", bus.unwrap_or_default()));
            db.to_dbc().save(&written).unwrap();
            let frames = compare(&mut cantools, &written, Format::Dbc);
            eprintln!("{}: {frames} frames", written.display());
        }
    }
    fs::remove_dir_all(folder).unwrap();
}
