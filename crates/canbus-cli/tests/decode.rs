//! `can logconvert --decode` finds the same messages in a recording as `CANExplorer`, if
//! `CANEXPLORER_SOURCE` is its folder, with a `.venv`.

use std::collections::BTreeMap;
use std::path::PathBuf;
use std::process::Command;

/// Text and payload by the number of the frame.
type Found = BTreeMap<u32, (String, String)>;

fn ours(recording: &str, protocol: &str) -> Found {
    let table = format!("{recording}.{protocol}.csv");
    let status = Command::new(env!("CARGO_BIN_EXE_can"))
        .args(["logconvert", recording, &table, "--decode", protocol])
        .status()
        .unwrap();
    assert!(status.success());
    let text = std::fs::read_to_string(&table).unwrap();
    let rows = text.lines().skip(1).map(|line| {
        // Only the text can have commas.
        let mut start = line.splitn(5, ',');
        let seconds: f64 = start.next().unwrap().parse().unwrap();
        let (text, payload) = start.nth(3).unwrap().rsplit_once(',').unwrap();
        let number = format!("{:.0}", seconds * 1000.0).parse().unwrap();
        (
            number,
            (text.trim_matches('"').to_owned(), payload.to_owned()),
        )
    });
    rows.collect()
}

fn payloads(found: &Found) -> Vec<(u32, &str)> {
    let rows = found
        .iter()
        .map(|(number, (_, payload))| (*number, payload.as_str()));
    rows.filter(|(_, payload)| !payload.is_empty()).collect()
}

#[test]
fn canexplorer_finds_the_same() {
    let Some(folder) = std::env::var_os("CANEXPLORER_SOURCE") else {
        eprintln!("skipped: CANEXPLORER_SOURCE is not set");
        return;
    };
    let folder = PathBuf::from(folder);
    let script = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/tests/python/canexplorer_decoders.py"
    );
    let directory = PathBuf::from(env!("CARGO_TARGET_TMPDIR"));
    for seed in ["1", "2", "3"] {
        let recording = directory.join(format!("decoders-{seed}.log"));
        let recording = recording.to_str().unwrap();
        let output = Command::new(folder.join(".venv/bin/python"))
            .arg(script)
            .arg(&folder)
            .args([recording, seed])
            .env("PYTHONDONTWRITEBYTECODE", "1")
            .output()
            .unwrap();
        let errors = String::from_utf8_lossy(&output.stderr);
        assert!(output.status.success(), "{errors}");
        let mut theirs: BTreeMap<String, Found> = BTreeMap::new();
        for line in String::from_utf8(output.stdout).unwrap().lines() {
            let parts: Vec<&str> = line.split('\t').collect();
            let [protocol, number, text, payload] = parts[..] else {
                panic!("{line}");
            };
            let row = (text.to_owned(), payload.to_owned());
            let found = theirs.entry(protocol.to_owned()).or_default();
            found.insert(number.parse().unwrap(), row);
        }
        assert_eq!(theirs.len(), 3);
        for (protocol, theirs) in &theirs {
            let ours = ours(recording, protocol);
            assert!(payloads(theirs).len() >= 5, "{protocol}");
            assert_eq!(payloads(&ours), payloads(theirs), "{protocol}, seed {seed}");
            // Only those of ISO-TP are alike.
            for (number, theirs) in theirs.iter().filter(|(_, (text, _))| !text.is_empty()) {
                assert_eq!(
                    ours.get(number),
                    Some(theirs),
                    "frame {number}, seed {seed}"
                );
            }
        }
    }
}
