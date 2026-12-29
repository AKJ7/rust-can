//! What `can hwtest` found, as JSON that can be given to others.

use std::env;

use canbus::BusInfo;
use serde_json::{Map, Value, json};

use super::checks::Unpassed;

/// The version of the format, for `tools/backend_status.py`.
const FORMAT: u32 = 1;

/// One adapter of the report.
pub(super) fn adapter(info: &BusInfo, library: Option<String>) -> Value {
    let capabilities: Vec<String> = info
        .capabilities
        .iter_names()
        .map(|(name, _)| name.to_lowercase())
        .collect();
    json!({
        "interface": info.interface,
        "device": info.device.as_deref().map(without_serial_number),
        "firmware": info.firmware,
        "driver": info.driver.clone().or(library),
        "protocol": format!("{:?}", info.protocol).to_lowercase(),
        "bitrate": info.bitrate,
        "data_bitrate": info.data_bitrate,
        "capabilities": capabilities,
    })
}

/// Which kind of adapter it is matters, not which one.
fn without_serial_number(device: &str) -> &str {
    [", serial number ", ", S/N ", ", device ID "]
        .iter()
        .filter_map(|mark| device.find(mark))
        .min()
        .map_or(device, |end| &device[..end])
}

/// What `can check` says about a library, without where it is.
pub(super) fn without_path(library: &str) -> Option<String> {
    let name = library.rsplit(['/', '\\']).next()?;
    (!name.is_empty()).then(|| name.to_owned())
}

pub(super) fn result(check: &str, adapter: usize, outcome: &super::Outcome) -> Value {
    let mut map = Map::new();
    map.insert("check".into(), json!(check));
    map.insert("adapter".into(), json!(adapter));
    let (result, more) = match outcome {
        Ok(measured) => (
            "passed",
            (!measured.is_empty()).then(|| ("measured", json!(measured))),
        ),
        Err(Unpassed::Failed(why)) => ("failed", Some(("reason", json!(why)))),
        Err(Unpassed::Skipped(why)) => ("skipped", Some(("reason", json!(why)))),
    };
    map.insert("result".into(), json!(result));
    if let Some((name, value)) = more {
        map.insert(name.into(), value);
    }
    map.into()
}

/// The whole report. `secrets` are left out of all texts.
pub(super) fn report(
    adapters: &[Value],
    results: &[Value],
    passed: bool,
    secrets: &[String],
) -> Value {
    let mut report = json!({
        "format": FORMAT,
        "program": concat!("can ", env!("CARGO_PKG_VERSION")),
        "date": chrono::Utc::now().format("%Y-%m-%d").to_string(),
        "system": env::consts::OS,
        "architecture": env::consts::ARCH,
        "passed": passed,
        "adapters": adapters,
        "results": results,
    });
    for part in ["adapters", "results"] {
        scrub(&mut report[part], secrets);
    }
    report
}

/// What says whose computer it is: names, and the channels, which can be network addresses or
/// have serial numbers.
pub(super) fn secrets<'a>(channels: impl IntoIterator<Item = &'a str>) -> Vec<String> {
    let variables = [
        "HOME",
        "USERPROFILE",
        "USER",
        "USERNAME",
        "LOGNAME",
        "HOSTNAME",
        "COMPUTERNAME",
    ];
    let mut secrets: Vec<String> = channels.into_iter().map(str::to_owned).collect();
    secrets.extend(variables.iter().filter_map(|name| env::var(name).ok()));
    if let Ok(name) = std::fs::read_to_string("/etc/hostname") {
        secrets.push(name.trim().to_owned());
    }
    // Short ones and numbers are also part of what doesn't identify anyone.
    secrets.retain(|secret| secret.len() > 2 && secret.parse::<u64>().is_err());
    // A directory before the name in it.
    secrets.sort_by_key(|secret| std::cmp::Reverse(secret.len()));
    secrets.dedup();
    secrets
}

fn scrub(value: &mut Value, secrets: &[String]) {
    match value {
        Value::String(text) => {
            for secret in secrets {
                *text = replace_word(text, secret);
            }
        }
        Value::Array(values) => values.iter_mut().for_each(|value| scrub(value, secrets)),
        // The names here are the report's own.
        Value::Object(map) => map
            .iter_mut()
            .filter(|(name, _)| !["interface", "check", "result", "protocol"].contains(&&***name))
            .for_each(|(_, value)| scrub(value, secrets)),
        _ => {}
    }
}

/// Replaces a word, but not where it is a part of a longer one.
fn replace_word(text: &str, word: &str) -> String {
    let (mut new, mut rest) = (String::new(), text);
    while let Some(start) = rest.find(word) {
        let (before, after) = (&rest[..start], &rest[start + word.len()..]);
        let joined =
            before.ends_with(char::is_alphanumeric) || after.starts_with(char::is_alphanumeric);
        new.push_str(before);
        new.push_str(if joined { word } else { "…" });
        rest = after;
    }
    new + rest
}

#[cfg(test)]
mod tests {
    use canbus::Protocol;

    use super::*;

    #[test]
    fn reports_say_nothing_about_the_computer() {
        let secrets = [
            "/dev/serial/by-id/usb-1234".to_owned(),
            "/home/alice".to_owned(),
            "alice".to_owned(),
        ];
        let info = BusInfo::new("slcan", "/dev/serial/by-id/usb-1234", Protocol::Classic)
            .with_device("CANable, serial number 0042")
            .with_driver("alice's build");
        let why = "can't open /dev/serial/by-id/usb-1234: see /home/alice/.canrc, malice";
        let results = [result("opening", 0, &Err(Unpassed::Failed(why.into())))];
        let report = report(&[adapter(&info, None)], &results, false, &secrets);
        assert_eq!(report["adapters"][0]["device"], "CANable");
        assert_eq!(report["adapters"][0]["driver"], "…'s build");
        assert_eq!(
            report["results"][0]["reason"],
            "can't open …: see …/.canrc, malice"
        );
        assert!(!report.to_string().contains("1234"));
    }

    #[test]
    fn libraries_are_named_without_their_directory() {
        let uses = |text| without_path(text);
        assert_eq!(
            uses(r"C:\Users\alice\PCANBasic.dll, version 4.9.0.0").unwrap(),
            "PCANBasic.dll, version 4.9.0.0"
        );
        assert_eq!(
            uses("/usr/lib/libcanlib.so, version 5.40").unwrap(),
            "libcanlib.so, version 5.40"
        );
        assert_eq!(uses(""), None);
    }
}
