//! `can detect` and `can check`: which channels there are, and which backends can work.

use std::env;
use std::fmt::Write as _;
use std::time::Duration;

use canbus::detect::{Check, DetectOptions, Detected, Isolation, Outcome, Report};
use canbus::{Error, ErrorKind, Value};
use serde_json::json;

use crate::output::Env;

/// The hidden command that answers for one vendor's library.
pub(crate) const ANSWER: &str = "answer-for-library";

#[derive(Debug, clap::Args)]
pub(crate) struct DetectArgs {
    /// The interfaces to ask; all if there are none
    interfaces: Vec<String>,

    /// Also ask this can-server for its buses, such as raspberrypi:8765?token=secret. Several can be given
    #[arg(long = "server", value_name = "ADDRESS")]
    servers: Vec<String>,

    /// How many seconds to wait
    #[arg(long, default_value_t = 10.0, value_parser = seconds)]
    timeout: f64,

    /// Print JSON, with every interface and what came of it
    #[arg(long)]
    json: bool,

    /// Load vendors' libraries into this process, instead of one for each
    #[arg(long)]
    no_isolation: bool,
}

#[derive(Debug, clap::Args)]
pub(crate) struct CheckArgs {
    /// Print JSON
    #[arg(long)]
    json: bool,

    /// Load vendors' libraries into this process, instead of one for each
    #[arg(long)]
    no_isolation: bool,
}

fn seconds(text: &str) -> std::result::Result<f64, String> {
    match text.parse() {
        Ok(seconds) if (0.0..=3600.0).contains(&seconds) => Ok(seconds),
        _ => Err("it has to be a number of seconds, up to 3600".into()),
    }
}

/// `None` if this program can't start itself again.
pub(crate) fn isolation(unwanted: bool) -> Option<Isolation> {
    if unwanted {
        return None;
    }
    match env::current_exe() {
        Ok(program) => Some(Isolation::new(program, [ANSWER])),
        Err(e) => {
            log::warn!("loading vendors' libraries into this process: {e}");
            None
        }
    }
}

pub(crate) fn detect(args: &DetectArgs, verbose: bool, env: &Env) {
    let mut options = DetectOptions::default()
        .with_timeout(Duration::from_secs_f64(args.timeout))
        .with_servers(&args.servers);
    options.isolation = isolation(args.no_isolation);
    if !args.interfaces.is_empty() {
        options = options.with_interfaces(&args.interfaces);
    }
    let report = canbus::detect::detect(&options);
    if args.json {
        env.print(&format!("{:#}\n", report.to_json()));
    } else {
        // What was asked for by name is worth a line even if there is nothing.
        env.print(&describe(&report, verbose || !args.interfaces.is_empty()));
    }
}

/// The channels, and what went wrong. With `all`, also the interfaces without either.
fn describe(report: &Report, all: bool) -> String {
    let mut text = String::new();
    for channel in report.channels() {
        line(&mut text, channel);
    }
    if text.is_empty() {
        text.push_str("No channels found.\n");
    }
    for backend in &report.backends {
        let name = &backend.interface;
        if let Some(why) = &backend.failed_with_others {
            let _ = writeln!(
                text,
                "{name}: only worked when asked alone: {}",
                printable(why)
            );
        }
        let what = match &backend.outcome {
            Outcome::Failed(why) => format!("failed: {}", printable(why)),
            Outcome::TimedOut => "took too long".to_owned(),
            Outcome::Unavailable(why) if all => format!("not available: {}", printable(why)),
            Outcome::Unsupported if all => "can't list its channels".to_owned(),
            Outcome::Nothing if all => "nothing found".to_owned(),
            _ => continue,
        };
        let _ = writeln!(text, "{name}: {what}");
    }
    text
}

/// Like the options that open it.
fn line(text: &mut String, channel: &Detected) {
    let config = &channel.config;
    let _ = write!(text, "-i {}", config.interface);
    if !config.channel.is_empty() {
        let _ = write!(text, " -c {}", printable(&config.channel));
    }
    for (index, (name, value)) in config.extra.iter().enumerate() {
        let value = match value {
            // Not for others who see the screen.
            _ if name == "token" => "…".to_owned(),
            Value::Bool(value) => value.to_string(),
            Value::Int(value) => value.to_string(),
            Value::Float(value) => value.to_string(),
            Value::String(value) => printable(value),
        };
        let option = if index == 0 { " -o" } else { "" };
        let _ = write!(text, "{option} {name}={value}");
    }
    let _ = writeln!(text, "    {}", printable(&channel.description));
    if let Some(hint) = &channel.hint {
        let _ = writeln!(text, "    ({})", printable(hint));
    }
}

/// Names come from adapters and the network, and could have codes for the terminal.
pub(crate) fn printable(text: &str) -> String {
    text.replace(char::is_control, "\u{FFFD}")
}

pub(crate) fn check(args: &CheckArgs, env: &Env) {
    let checks = canbus::detect::check(isolation(args.no_isolation).as_ref());
    if args.json {
        let checks: Vec<_> = checks
            .iter()
            .map(|check| match &check.result {
                Ok(uses) => json!({"interface": check.interface, "works": true, "uses": uses}),
                Err(why) => json!({"interface": check.interface, "works": false, "reason": why}),
            })
            .collect();
        env.print(&format!("{:#}\n", json!(checks)));
        return;
    }
    env.print(&describe_checks(&checks));
}

fn describe_checks(checks: &[Check]) -> String {
    let (os, arch) = (env::consts::OS, env::consts::ARCH);
    let mut text = format!("can {} on {os} ({arch})\n", env!("CARGO_PKG_VERSION"));
    let width = checks.iter().map(|c| c.interface.len()).max().unwrap_or(0);
    for Check {
        interface, result, ..
    } in checks
    {
        let what = match result {
            Ok(uses) if uses.is_empty() => "ok".to_owned(),
            Ok(uses) => format!("ok: {}", printable(uses)),
            Err(why) => format!("not available: {}", printable(why)),
        };
        let _ = writeln!(text, "{interface:width$}  {what}");
    }
    text
}

/// Adds how to find out what there is to an error of opening a bus.
pub(crate) fn hint(error: Error) -> Error {
    let how = match error.kind() {
        ErrorKind::Unavailable => "`can check` shows which interfaces work here",
        ErrorKind::Initialization => "`can detect` shows which channels there are",
        _ => return error,
    };
    let message = format!("{}\n({how})", error.message());
    let new = Error::new(error.kind(), message);
    let new = match error.code() {
        Some(code) => new.with_code(code),
        None => new,
    };
    new.with_source(error)
}

#[cfg(test)]
mod tests {
    use canbus::BusConfig;

    use super::*;

    #[test]
    fn lines_can_be_copied() {
        let config = BusConfig::new("cantact", "0")
            .with_extra("index", 1)
            .with_extra("token", "hunter2");
        let mut text = String::new();
        line(
            &mut text,
            &Detected::new(config, "evil\x1b[2J").with_hint("careful"),
        );
        let want = "-i cantact -c 0 -o index=1 token=…    evil\u{FFFD}[2J\n    (careful)\n";
        assert_eq!(text, want);
    }
}
