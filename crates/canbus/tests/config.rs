//! Loading configurations: precedence, python-can's file format and environment, and
//! opening what was loaded.

use std::path::PathBuf;

use canbus::{BusConfig, ConfigLoader, ErrorKind, FdConfig, Protocol, Timing, Value};

const NO_ENV: [(&str, &str); 0] = [];

fn data(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/data")
        .join(name)
}

fn loader() -> ConfigLoader {
    ConfigLoader::new().file(data("can.ini")).env(NO_ENV)
}

#[test]
fn default_section() {
    let config = loader().load().unwrap();
    let want = BusConfig {
        bitrate: Some(500_000),
        ..BusConfig::virtual_("007")
    }
    .with_extra("app_name", "CANalyzer");
    assert_eq!(config, want);
}

#[test]
fn context_inherits_from_default() {
    let config = loader().context("HS").load().unwrap();
    assert_eq!((&*config.interface, &*config.channel), ("virtual", "hs"));
    assert_eq!(config.bitrate, Some(500_000));
    assert_eq!(
        config.fd,
        Some(FdConfig {
            data_bitrate: Some(2_000_000)
        })
    );
    assert!(config.receive_own_messages);
    assert_eq!(config.extra["rx_queue_size"], Value::Int(100));

    let bus = config.open().unwrap();
    assert_eq!(bus.info().protocol, Protocol::Fd);
    assert_eq!(bus.info().data_bitrate, Some(2_000_000));
}

#[test]
fn unknown_context_is_an_error() {
    let err = loader().context("nope").load().unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Initialization);
    // Unless the environment defines it.
    let config = loader()
        .env([("CAN_CHANNEL_nope", "x")])
        .context("nope")
        .load()
        .unwrap();
    assert_eq!(config.channel, "x");
}

#[test]
fn arguments_beat_environment_beats_files() {
    let env = [
        ("CAN_CHANNEL", "env"),
        ("CAN_BITRATE", "125000"),
        ("CAN_CHANNEL_HS", "env-hs"),
        (
            "CAN_CONFIG",
            r#"{"channel": "json", "receive_own_messages": true, "x": 1.5, "y": null}"#,
        ),
    ];
    let config = loader().env(env).load().unwrap();
    assert_eq!(config.channel, "env");
    assert_eq!(config.bitrate, Some(125_000));
    assert!(config.receive_own_messages);
    assert_eq!(config.extra["x"], Value::Float(1.5));
    assert!(!config.extra.contains_key("y"));

    let config = loader()
        .env(env)
        .context("HS")
        .set("bitrate", 250_000)
        .load()
        .unwrap();
    assert_eq!(config.channel, "env-hs");
    assert_eq!(config.bitrate, Some(250_000));
}

#[test]
fn bustype_and_bit_timing() {
    let config = loader().context("timing").load().unwrap();
    // The section's own (old) `bustype` wins over the inherited `interface`.
    assert_eq!(config.interface, "pcan");
    assert!(matches!(config.timing, Some(Timing::Classic(_))));
    assert_eq!(config.nominal_bitrate(), Some(250_000));
    assert!(!config.extra.contains_key("f_clock"));

    let config = loader().context("timing_fd").load().unwrap();
    assert!(config.is_fd() && config.fd.is_some());
    assert_eq!(config.nominal_bitrate(), Some(500_000));
    assert_eq!(config.data_bitrate(), Some(2_000_000));
}

#[test]
fn default_files_are_found_in_the_home_directory() {
    let home = if cfg!(windows) { "USERPROFILE" } else { "HOME" };
    let dir = data("home");
    let config = ConfigLoader::new()
        .env([(home, dir.to_str().unwrap())])
        .load()
        .unwrap();
    assert_eq!(config.channel, "from-home");
}

#[test]
fn bad_configurations_say_what_is_wrong() {
    let message = |l: ConfigLoader| l.load().unwrap_err().to_string();
    let bare = || loader().set("interface", "virtual");
    assert!(message(bare().set("bitrate", "fast")).contains("`bitrate`"));
    assert!(message(bare().set("fd", "maybe")).contains("`fd`"));
    assert!(message(bare().env([("CAN_CONFIG", "{")])).contains("CAN_CONFIG"));
    assert!(
        message(bare().env([("CAN_CONFIG", r#"{"can_filters": []}"#)])).contains("can_filters")
    );
    assert!(message(ConfigLoader::new().file("/no/such/file")).contains("/no/such/file"));
    assert!(message(loader().set("interface", "")).contains("no interface"));
}
