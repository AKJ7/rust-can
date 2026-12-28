//! The program itself: exit codes, messages and files.

use std::path::Path;
use std::process::{Command, Output, Stdio};

fn can(args: &[&str]) -> Output {
    let mut command = Command::new(env!("CARGO_BIN_EXE_can"));
    command.args(args).env("HOME", "/nonexistent");
    for name in ["CAN_INTERFACE", "CAN_CHANNEL", "CAN_BITRATE", "CAN_CONFIG"] {
        command.env_remove(name);
    }
    command.stdin(Stdio::null()).output().unwrap()
}

fn stderr(output: &Output) -> String {
    String::from_utf8(output.stderr.clone()).unwrap()
}

#[test]
fn exit_codes() {
    assert_eq!(can(&["--help"]).status.code(), Some(0));
    assert_eq!(can(&["logger", "--nonsense"]).status.code(), Some(2));
    assert_eq!(
        can(&["send", "-i", "virtual", "nonsense"]).status.code(),
        Some(2)
    );

    let output = can(&["logger", "-i", "nonsense"]);
    assert_eq!(output.status.code(), Some(1));
    assert!(stderr(&output).contains("unknown interface `nonsense`"));

    let output = can(&["logger", "-i", "virtual", "--duration", "0.1"]);
    assert_eq!(output.status.code(), Some(0));
    assert!(output.stdout.is_empty());

    // Its standard output is no terminal here.
    let output = can(&["viewer", "-i", "virtual"]);
    assert_eq!(output.status.code(), Some(1));
    assert!(stderr(&output).contains("needs a terminal"));
}

/// The library of a vendor that isn't installed is named, with where it was looked for.
#[test]
#[cfg(target_os = "linux")]
fn a_missing_library() {
    let output = can(&[
        "send",
        "-i",
        "pcan",
        "-o",
        "library=/nonexistent/lib.so",
        "--",
        "1#",
    ]);
    assert_eq!(output.status.code(), Some(1));
    assert!(stderr(&output).starts_with("can: "), "{}", stderr(&output));
}

#[test]
fn converting() {
    let dir = std::env::temp_dir().join(format!("canbus-cli-program-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../canbus-io/tests/data");
    let source = data.join("python-can.blf");
    let (blf, csv) = (dir.join("a.blf"), dir.join("a.csv"));
    let path = |p: &Path| p.to_str().unwrap().to_owned();
    let output = can(&[
        "logconvert",
        &path(&source),
        &path(&blf),
        "--compression-level",
        "0",
    ]);
    assert_eq!(output.status.code(), Some(0));
    assert_eq!(stderr(&output), "converted 11 messages\n");
    let output = can(&["logconvert", &path(&blf), &path(&csv)]);
    assert_eq!(output.status.code(), Some(0));
    assert_eq!(std::fs::read_to_string(&csv).unwrap().lines().count(), 12);

    let output = can(&["logconvert", &path(&blf), &path(&dir.join("a.xyz"))]);
    assert_eq!(output.status.code(), Some(1));
    std::fs::remove_dir_all(&dir).unwrap();
}
