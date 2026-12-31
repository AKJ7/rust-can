//! `can obd`: asks a car what every car answers.

#![allow(clippy::format_push_string)] // so that the lines read as they look

use std::collections::BTreeSet;

use canbus::{Error, ErrorKind, Result};
use canbus_uds::UdsError;
use canbus_uds::obd::{DtcKind, Obd, Reading, Unit, describe};

use crate::bus_args::BusArgs;
use crate::output::{Env, count};

/// Prints a part of what a car says.
type Part = fn(&mut Obd) -> Result<String, UdsError>;

#[derive(Debug, clap::Args)]
pub(crate) struct Args {
    /// Clear the fault codes instead. The car then has to test everything again, which takes
    /// some days of driving
    #[arg(long)]
    clear: bool,

    #[command(flatten)]
    bus: BusArgs,
}

/// The lines of a table, whose first columns are as wide as they have to be.
fn table(rows: &[(String, String, String)]) -> String {
    let width = |column: fn(&(String, String, String)) -> &String| {
        let widths = rows.iter().map(|row| column(row).chars().count());
        widths.max().unwrap_or_default()
    };
    let (first, second) = (width(|r| &r.0), width(|r| &r.1));
    let lines = rows.iter().map(|(a, b, c)| {
        let line = format!("  {a:first$}  {b:second$}  {c}");
        format!("{}\n", line.trim_end())
    });
    lines.collect()
}

fn rows(readings: &[Reading]) -> Vec<(String, String, String)> {
    let mut rows = Vec::new();
    for reading in readings {
        let unit = reading.unit.to_string();
        let values = reading.values();
        if values.is_empty() {
            let data: Vec<_> = reading.data.iter().map(|b| format!("{b:02X}")).collect();
            rows.push((unit, reading.pid.to_string(), data.join(" ")));
            continue;
        }
        let name = reading.pid.to_string();
        for value in &values {
            // Several values of one sensor don't say which it is.
            let what = if values.len() > 1 && !value.name.contains(&name) {
                format!("{name}: {}", value.name)
            } else {
                value.name.to_owned()
            };
            rows.push((unit.clone(), what, value.quantity.to_string()));
        }
    }
    rows
}

pub(crate) fn run(args: &Args, env: &Env) -> Result<()> {
    let mut car = Obd::connect(args.bus.open_own()?).map_err(|e| match e {
        UdsError::Timeout => Error::new(
            ErrorKind::Timeout,
            "no control unit answered. The ignition has to be on, and the bitrate right: 500k for \
             most cars, 250k for some",
        ),
        e => e.into(),
    })?;
    if args.clear {
        car.clear()?;
        env.print("the fault codes are cleared\n");
        return Ok(());
    }
    // Each part is printed as soon as it is there, as adapters can be slow.
    let parts: [Part; 5] = [vehicle, codes, freeze_frame, values, tests];
    for part in parts {
        if env.stop.is_set() {
            break;
        }
        env.print(&part(&mut car)?);
    }
    Ok(())
}

fn vehicle(car: &mut Obd) -> Result<String, UdsError> {
    let vin = car.vin()?;
    let mut text = format!("Vehicle: {}\n", vin.as_deref().unwrap_or("doesn't say"));
    let units: Vec<Unit> = car.units().map(|(unit, _)| unit).collect();
    let (names, calibrations) = (car.names()?, car.calibrations()?);
    let checksums = car.calibration_checksums()?;
    let status = car.status()?;
    for unit in units {
        text += &format!("\nControl unit {unit}");
        for (_, name) in names.iter().filter(|(u, _)| *u == unit) {
            text += &format!(" ({name})");
        }
        text += "\n";
        for (_, calibration) in calibrations.iter().filter(|(u, _)| *u == unit) {
            text += &format!("  Calibration {calibration}\n");
        }
        for (_, checksum) in checksums.iter().filter(|(u, _)| *u == unit) {
            text += &format!("  Checksum {checksum:08X}\n");
        }
        for (_, status) in status.iter().filter(|(u, _)| *u == unit) {
            let lamp = if status.warning_lamp { "on" } else { "off" };
            let codes = count(status.codes.into(), "fault code");
            text += &format!("  Warning lamp {lamp}, {codes}\n");
            let part = |complete| {
                let monitors = status.monitors.iter().filter(|(_, c)| *c == complete);
                monitors.map(|(name, _)| *name).collect::<Vec<_>>()
            };
            for (what, names) in [("Tested", part(true)), ("Not tested yet", part(false))] {
                if !names.is_empty() {
                    text += &format!("  {what}: {}\n", names.join(", "));
                }
            }
        }
    }
    Ok(text)
}

fn codes(car: &mut Obd) -> Result<String, UdsError> {
    let mut text = String::from("\nFault codes\n");
    for (kind, name) in [
        (DtcKind::Stored, "stored"),
        (DtcKind::Pending, "pending"),
        (DtcKind::Permanent, "permanent"),
    ] {
        let dtcs = match car.dtcs(kind) {
            Ok(dtcs) => dtcs,
            Err(UdsError::Timeout) => {
                text += &format!("  {name}: the car doesn't say\n");
                continue;
            }
            Err(e) => return Err(e),
        };
        if dtcs.is_empty() {
            text += &format!("  {name}: none\n");
            continue;
        }
        text += &format!("  {name}:\n");
        let rows: Vec<_> = dtcs
            .iter()
            .map(|dtc| {
                let meaning = describe(dtc.code).unwrap_or_else(|| {
                    let known = dtc.code.is_standard();
                    let who = if known {
                        "a standard"
                    } else {
                        "a manufacturer's"
                    };
                    format!("{who} code without a description here")
                });
                (format!("  {}", dtc.unit), dtc.to_string(), meaning)
            })
            .collect();
        text += &table(&rows);
    }
    Ok(text)
}

fn freeze_frame(car: &mut Obd) -> Result<String, UdsError> {
    if car.is_uds() {
        return Ok(String::new());
    }
    let readings = car.freeze_frame(0)?;
    if readings.is_empty() {
        return Ok(String::new());
    }
    Ok(format!(
        "\nWhen the fault was found\n{}",
        table(&rows(&readings))
    ))
}

fn values(car: &mut Obd) -> Result<String, UdsError> {
    let mut readings = car.current_all()?;
    // The status was printed with the control units.
    readings.retain(|r| r.pid != canbus_uds::obd::Pid::STATUS);
    Ok(format!("\nValues\n{}", table(&rows(&readings))))
}

fn tests(car: &mut Obd) -> Result<String, UdsError> {
    let results = car.tests()?;
    if results.is_empty() {
        return Ok(String::new());
    }
    let mut seen = BTreeSet::new();
    let rows: Vec<_> = results
        .iter()
        .filter(|r| seen.insert((r.unit, r.monitor, r.test, r.min, r.max)))
        .map(|r| {
            let monitor = r.monitor.map(|m| format!("{m:02X} ")).unwrap_or_default();
            let name = r.name().map(|n| format!(" {n}")).unwrap_or_default();
            let number = |raw| {
                let scaled = r.scaled(raw).map(|q| q.to_string());
                scaled.unwrap_or_else(|| raw.to_string())
            };
            let mut text = format!(
                "{}: {}",
                if r.passed() { "passed" } else { "FAILED" },
                number(r.value)
            );
            if let Some(min) = r.min {
                text += &format!(", at least {}", number(min));
            }
            if let Some(max) = r.max {
                text += &format!(", at most {}", number(max));
            }
            (
                r.unit.to_string(),
                format!("{monitor}{:02X}{name}", r.test),
                text,
            )
        })
        .collect();
    Ok(format!("\nTests\n{}", table(&rows)))
}
