//! `can player`: sends the messages of a log file.

use std::path::PathBuf;
use std::time::Duration;

use canbus::{Bus, Error, ErrorKind, Frame, Result, Timestamp};
use canbus_io::Pacer;

use crate::bus_args::BusArgs;
use crate::logger::seconds;
use crate::output::{Env, count};

/// How long to wait for room in the transmit queue.
const SEND_TIMEOUT: Duration = Duration::from_secs(5);

#[derive(Debug, clap::Args)]
pub(crate) struct Args {
    /// The log file. Its extension says the format
    file: PathBuf,

    /// Start this many seconds after the first message
    #[arg(long, value_name = "SECONDS", value_parser = seconds)]
    from: Option<Duration>,

    /// Don't wait as long as recorded between messages, but only for --gap
    #[arg(long, alias = "ignore_timestamps", conflicts_with_all = ["speed", "skip"])]
    ignore_timestamps: bool,

    /// Seconds between messages with --ignore-timestamps
    #[arg(short, long, value_name = "SECONDS", value_parser = seconds, default_value = "0.0001")]
    gap: Duration,

    /// Shorten longer pauses to this many seconds
    #[arg(short, long, value_name = "SECONDS", value_parser = seconds)]
    skip: Option<Duration>,

    /// How many times faster than recorded; 0.5 is half as fast
    #[arg(long, value_name = "FACTOR", value_parser = factor)]
    speed: Option<f64>,

    /// Play it this many times, or until Ctrl+C without a number
    #[arg(short, long = "loop", value_name = "TIMES", num_args = 0..=1, require_equals = true, default_missing_value = "0")]
    repeat: Option<u64>,

    #[command(flatten)]
    bus: BusArgs,
}

fn factor(text: &str) -> std::result::Result<f64, String> {
    match text.parse::<f64>() {
        Ok(factor) if factor.is_finite() && factor > 0.0 => Ok(factor),
        _ => Err("it has to be a number above 0".into()),
    }
}

#[derive(Default)]
struct Sent {
    messages: u64,
    refused: u64,
}

pub(crate) fn run(args: &Args, show: bool, env: &Env) -> Result<()> {
    // Before the bus opens, so that a wrong file name has no effect on it.
    drop(canbus_io::read(&args.file)?);
    let bus = args.bus.open()?;
    let mut sent = Sent::default();
    let times = match args.repeat {
        None => 1,
        Some(0) => u64::MAX,
        Some(times) => times,
    };
    for _ in 0..times {
        let before = sent.messages + sent.refused;
        play(args, show, env, &*bus, &mut sent)?;
        // Without any message, it would repeat as fast as it can.
        if env.stop.is_set() || sent.messages + sent.refused == before {
            break;
        }
    }
    eprintln!("sent {}", count(sent.messages, "message"));
    if sent.refused > 0 {
        return Err(Error::new(
            ErrorKind::InvalidInput,
            format!(
                "{} could not be sent on this bus",
                count(sent.refused, "message")
            ),
        ));
    }
    Ok(())
}

fn play(args: &Args, show: bool, env: &Env, bus: &dyn Bus, sent: &mut Sent) -> Result<()> {
    let mut pacer = Pacer::new().speed(args.speed.unwrap_or(1.0));
    if let Some(skip) = args.skip {
        pacer = pacer.max_wait(skip);
    }
    if args.ignore_timestamps {
        pacer = pacer.fixed_gap(args.gap);
    }
    let mut log = canbus_io::read(&args.file)?;
    if let Some(from) = args.from {
        let Some(first) = log.next().transpose()? else {
            return Ok(());
        };
        let time = first.timestamp.as_nanos();
        let from = u64::try_from(from.as_nanos()).unwrap_or(u64::MAX);
        let time = time.saturating_add(from);
        log.seek(Timestamp::from_nanos(time, first.timestamp.source()))?;
    }
    for msg in log {
        let msg = msg?;
        // Those can only be received.
        if matches!(msg.frame, Frame::Error(_)) {
            continue;
        }
        if !env.stop.sleep_until(pacer.due(msg.timestamp)) {
            break;
        }
        if show {
            env.print(&format!("{}\n", canbus_io::display(&msg)));
        }
        match bus.send(&msg.frame, Some(SEND_TIMEOUT)) {
            Ok(()) => sent.messages += 1,
            Err(e) if e.kind() == ErrorKind::InvalidInput => {
                if sent.refused == 0 {
                    log::warn!("{e}");
                }
                sent.refused += 1;
            }
            Err(e) => return Err(e),
        }
    }
    Ok(())
}
