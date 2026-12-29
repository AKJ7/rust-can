//! `can hwtest`: tests two adapters that are on one cable.

mod checks;
mod report;
mod wire;

#[cfg(test)]
mod tests;

use std::fmt::Write as _;
use std::fs;
use std::path::PathBuf;
use std::time::Duration;

use canbus::{BusConfig, Error, ErrorKind, Result};
use serde_json::Value;

use checks::{CHECKS, Check, Outcome, Rig, Unpassed};

use crate::output::{Env, count};

/// Tests two adapters.
///
/// Connect both to one cable that is terminated at its ends, with nothing else on it. Each
/// check runs in both directions, and those that an adapter can't do are skipped.
#[derive(Debug, clap::Args)]
pub(crate) struct Args {
    /// The first adapter, such as socketcan:can0@500k, or @500k/2M for CAN FD
    #[arg(value_name = "BUS")]
    first: BusConfig,

    /// The second one, with the same bitrates
    #[arg(value_name = "BUS")]
    second: BusConfig,

    /// Write a report to this file, as JSON. It has the kinds of the adapters and the
    /// versions of their drivers, but nothing that says whose they are
    #[arg(long, value_name = "FILE")]
    report: Option<PathBuf>,

    /// How many seconds each check of a load takes
    #[arg(long, default_value_t = 10.0, value_parser = seconds)]
    seconds: f64,

    /// Also cause errors on the bus, up to bus-off. Only with nothing else on the cable
    #[arg(long)]
    disruptive: bool,

    /// Only run these checks, such as `load_90,filters`
    #[arg(long, value_delimiter = ',', value_name = "CHECK", value_parser = names())]
    only: Vec<String>,

    /// Options for both adapters, by python-can's names, such as `app_name=CANalyzer`
    #[arg(short = 'o', long, value_name = "NAME=VALUE", value_parser = crate::bus_args::pair)]
    bus_kwargs: Vec<(String, String)>,
}

fn names() -> clap::builder::PossibleValuesParser {
    CHECKS
        .iter()
        .map(|check| check.name)
        .collect::<Vec<_>>()
        .into()
}

fn seconds(text: &str) -> std::result::Result<f64, String> {
    match text.parse() {
        Ok(seconds) if (0.1..=3600.0).contains(&seconds) => Ok(seconds),
        _ => Err("it has to be a number of seconds, from 0.1 to 3600".into()),
    }
}

/// Fails if a check did.
pub(crate) fn run(args: &Args, env: &Env) -> Result<()> {
    let configs = [&args.first, &args.second].map(|config| {
        args.bus_kwargs
            .iter()
            .fold(config.clone(), |config, (name, value)| {
                config.with_extra(name, canbus::Value::from_text(value))
            })
    });
    if configs[0] == configs[1] {
        let message = "both are the same adapter; two are needed, or two channels of one";
        return Err(Error::new(ErrorKind::InvalidInput, message));
    }
    let adapters = describe(&configs)?;
    for (number, adapter) in adapters.iter().enumerate() {
        env.print(&format!("Adapter {}: {}\n", number + 1, summary(adapter)));
    }

    let channels = configs.each_ref().map(|config| config.channel.clone());
    let rig = Rig {
        configs,
        duration: Duration::from_secs_f64(args.seconds),
        stop: env.stop.clone(),
    };
    let (mut results, mut failures, mut skips) = (Vec::new(), 0, 0);
    let mut noisy = false;
    for check in CHECKS {
        let wanted = args.only.is_empty() || args.only.iter().any(|name| name == check.name);
        if !wanted {
            continue;
        }
        for (number, other) in [(0, 1), (1, 0)] {
            let outcome = if env.stop.is_set() {
                Err(Unpassed::Skipped("stopped before it".into()))
            } else if noisy && check.name != "silence" {
                Err(Unpassed::Skipped("something else is on the bus".into()))
            } else if check.disruptive && !args.disruptive {
                Err(Unpassed::Skipped(
                    "disturbs the bus; add --disruptive".into(),
                ))
            } else {
                (check.run)(&rig, number, other)
            };
            match &outcome {
                Ok(_) => {}
                Err(Unpassed::Failed(_)) => {
                    failures += 1;
                    noisy |= check.name == "silence";
                }
                Err(Unpassed::Skipped(_)) => skips += 1,
            }
            env.print(&line(check, number, &outcome));
            results.push(report::result(check.name, number, &outcome));
        }
    }

    let passed = results.len() - failures - skips;
    env.print(&format!(
        "{passed} passed, {failures} failed, {skips} skipped\n"
    ));
    if let Some(path) = &args.report {
        let secrets = report::secrets(channels.iter().map(String::as_str));
        let whole = failures == 0 && !env.stop.is_set() && args.only.is_empty();
        let report = report::report(&adapters, &results, whole, &secrets);
        fs::write(path, format!("{report:#}\n")).map_err(|e| {
            let message = format!("can't write {}: {e}", path.display());
            Error::new(ErrorKind::Operation, message).with_source(e)
        })?;
        env.print(&format!("The report is in {}\n", path.display()));
    }
    if failures > 0 {
        let message = format!("{} failed", count(failures as u64, "check"));
        return Err(Error::new(ErrorKind::Operation, message));
    }
    Ok(())
}

/// Opens both once, for what they say about themselves.
fn describe(configs: &[BusConfig; 2]) -> Result<Vec<Value>> {
    let buses = configs
        .iter()
        .map(|config| config.clone().open().map_err(crate::detect::hint))
        .collect::<Result<Vec<_>>>()?;
    let libraries = if buses.iter().all(|bus| bus.info().driver.is_some()) {
        Vec::new()
    } else {
        canbus::detect::check(crate::detect::isolation(false).as_ref())
    };
    let adapters = buses.iter().map(|bus| {
        let info = bus.info();
        let library = libraries
            .iter()
            .find(|check| check.interface == info.interface)
            .and_then(|check| report::without_path(check.result.as_deref().ok()?));
        report::adapter(info, library)
    });
    Ok(adapters.collect())
}

/// An adapter in one line.
fn summary(adapter: &Value) -> String {
    let mut text = crate::detect::printable(adapter["interface"].as_str().unwrap_or_default());
    for (name, before) in [
        ("device", ""),
        ("firmware", "firmware "),
        ("driver", "driver "),
    ] {
        if let Some(value) = adapter[name].as_str() {
            let _ = write!(text, ", {before}{}", crate::detect::printable(value));
        }
    }
    text
}

/// A result in one line.
fn line(check: &Check, number: usize, outcome: &Outcome) -> String {
    let (result, more) = match outcome {
        Ok(measured) => {
            let values = measured.iter().map(|(name, value)| match value {
                Value::String(text) => format!("{name}: {text}"),
                value => format!("{name}: {value}"),
            });
            ("ok", values.collect::<Vec<_>>().join(", "))
        }
        Err(Unpassed::Failed(why)) => ("FAILED", why.clone()),
        Err(Unpassed::Skipped(why)) => ("skipped", why.clone()),
    };
    let more = crate::detect::printable(&more);
    let text = format!("{result:7} {} {:15} {}", number + 1, check.name, check.what);
    if more.is_empty() {
        text + "\n"
    } else {
        format!("{text}\n            {more}\n")
    }
}
