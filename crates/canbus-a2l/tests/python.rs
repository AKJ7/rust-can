//! Against `CANExplorer` and pya2l.
//!
//! The first runs if `CANEXPLORER_SOURCE` is `CANExplorer`'s folder, with a `.venv` that has what
//! it needs, and the other if `CANBUS_TEST_PYTHON` is a Python that has pya2l. There, the file
//! that comes with pya2l is used too, as it has all parts of the standard.

use std::env;
use std::fmt::Write as _;
use std::io::Write as _;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};

use canbus_a2l::{A2l, A2lError, Cdfx, Kind, Memory, MemoryResult, Value, Values};

fn data(name: &str) -> PathBuf {
    let folder = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests");
    folder.join(name)
}

struct Numbers {
    mask: u8,
    written: Option<(u32, Vec<u8>)>,
}

impl Memory for Numbers {
    fn read(&mut self, address: u32, _: u8, len: usize) -> MemoryResult<Vec<u8>> {
        let start = u64::from(address);
        let bytes = (start..).take(len);
        Ok(bytes
            .map(|at| (at * 7 % 251).to_le_bytes()[0] & self.mask)
            .collect())
    }

    fn write(&mut self, address: u32, _: u8, data: &[u8]) -> MemoryResult<()> {
        self.written = Some((address, data.to_vec()));
        Ok(())
    }
}

fn text(values: &[Value]) -> String {
    let texts = values.iter().map(|value| match value {
        Value::Number(number) => format!("{number:?}"),
        Value::Text(text) => format!("'{text}"),
    });
    texts.collect::<Vec<_>>().join("\x1f")
}

fn line(name: &str, values: &Values) -> String {
    let axes = values.axes.iter().map(|axis| format!("\t{}", text(axis)));
    let axes: String = axes.collect();
    format!("{name}\t{}{axes}\n", text(&values.values))
}

#[track_caller]
fn compare(python: &Path, name: &str, arguments: &[&Path], input: &str) {
    let mut child = Command::new(python)
        .arg(data("python").join(name))
        .args(arguments)
        .env("PYTHONDONTWRITEBYTECODE", "1")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    let mut stdin = child.stdin.take().unwrap();
    // It may have ended with an error before reading everything.
    let _ = stdin.write_all(input.as_bytes());
    drop(stdin);
    let output = child.wait_with_output().unwrap();
    assert!(output.status.success(), "{arguments:?}");
    let expected = format!("{} ok", input.lines().count());
    let output = String::from_utf8_lossy(&output.stdout);
    assert_eq!(output.lines().last(), Some(&*expected));
}

/// The file that comes with pya2l.
fn demo(python: &Path) -> PathBuf {
    let code =
        "import importlib.util as u; print(u.find_spec('pya2l').submodule_search_locations[0])";
    let output = Command::new(python).args(["-c", code]).output().unwrap();
    let folder = String::from_utf8(output.stdout).unwrap();
    Path::new(folder.trim()).join("examples/ASAP2_Demo_V161.a2l")
}

#[test]
fn values_as_canexplorer() {
    let Some(source) = env::var_os("CANEXPLORER_SOURCE").map(PathBuf::from) else {
        eprintln!("skipped: CANEXPLORER_SOURCE is not set");
        return;
    };
    let files = [
        (data("data/layouts.a2l"), 36, 22),
        (data("data/example.a2l"), 8, 2),
        (source.join("tests/data/example.a2l"), 15, 2),
    ];
    for (path, least_read, least_written) in files {
        let a2l = A2l::open(&path).unwrap();
        for mask in [0x03, 0xFF] {
            let (mut read, mut written) = (0, 0);
            let mut lines = String::new();
            let mut memory = Numbers {
                mask,
                written: None,
            };
            let names = a2l.characteristics().iter().map(|c| &c.name);
            let names = names.chain(a2l.measurements().iter().map(|m| &m.name));
            // In files from before 1.60, `^` is a power, as in pya2l, but not in `CANExplorer`.
            for name in names.filter(|name| *name != "Measured_Power") {
                let mut values = match a2l.read_from(&mut memory, name) {
                    Ok(values) => values,
                    Err(A2lError::Unsupported(_)) => continue,
                    // More points than there may be, or a division by zero
                    Err(A2lError::Value(why))
                        if why.contains("points") || why.contains("no result") =>
                    {
                        continue;
                    }
                    Err(e) => panic!("{name}: {e}"),
                };
                read += 1;
                lines += &line(name, &values);
                // Another order has other bytes.
                values.values.reverse();
                values.axes.clear();
                let is_axis = a2l.characteristic(name).is_ok_and(|c| c.kind == Kind::Axis);
                // `CANExplorer` clears what is next to the bits of a block.
                if a2l.measurement(name).is_ok() || is_axis || name == "Bits" {
                    continue;
                }
                if a2l.write_to(&mut memory, name, &values).is_ok() {
                    if let Some((address, bytes)) = memory.written.take() {
                        written += 1;
                        let _ = write!(lines, "={name}\t{}\t{address}\t", text(&values.values));
                        for byte in bytes {
                            let _ = write!(lines, "{byte:02x}");
                        }
                        lines.push('\n');
                    }
                }
            }
            println!("{}: {read} read, {written} written", path.display());
            if mask == 0x03 {
                assert!(read >= least_read && written >= least_written);
            }
            let cdfx = data("data/example.cdfx");
            for entry in Cdfx::open(&cdfx).unwrap().entries() {
                lines += &line(&format!("#{}", entry.name), &entry.values);
            }
            let mask = mask.to_string();
            let arguments = [&*path, &cdfx, Path::new(&mask)];
            let python = source.join(".venv/bin/python");
            compare(&python, "canexplorer_a2l.py", &arguments, &lines);
        }
    }
}

#[test]
fn conversions_as_pya2l() {
    let Some(python) = env::var_os("CANBUS_TEST_PYTHON").map(PathBuf::from) else {
        eprintln!("skipped: CANBUS_TEST_PYTHON is not set");
        return;
    };
    for path in [data("data/layouts.a2l"), demo(&python)] {
        let a2l = A2l::open(&path).unwrap();
        let used = a2l.characteristics().iter().map(|c| &c.conversion);
        let used = used.chain(a2l.measurements().iter().map(|m| &m.conversion));
        let mut names = Vec::new();
        let mut lines = String::new();
        // pya2l takes the inverse of c / (e x + f) to be the same function, which is only so
        // without f.
        for conversion in used.filter(|c| !["NO_COMPU_METHOD", "Inverse"].contains(&&*c.name)) {
            if names.contains(&&conversion.name) {
                continue;
            }
            names.push(&conversion.name);
            for stored in [0.0, 1.0, 2.0, 5.0, 17.0, 100.0] {
                let Ok(value) = conversion.physical(stored) else {
                    continue;
                };
                let value = text(&[value]);
                let _ = writeln!(lines, "{}\t{stored:?}\t{value}", conversion.name);
            }
        }
        println!("{}: {} conversions", path.display(), names.len());
        compare(&python, "pya2l_conversions.py", &[&path], &lines);
    }
}
