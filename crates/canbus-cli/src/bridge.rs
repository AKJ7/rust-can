//! `can bridge`: connects two buses.

use std::ffi::OsString;
use std::iter;
use std::sync::Arc;
use std::time::{Duration, Instant};

use canbus::{Error, ErrorKind, Notifier, Redirect, Result};
use clap::{Args as _, FromArgMatches as _};

use crate::bus_args::BusArgs;
use crate::output::Env;

/// The options of the second bus come after `--to`:
/// `can bridge -i socketcan -c can0 --to -i pcan -c PCAN_USBBUS1`.
#[derive(Debug, clap::Args)]
#[command(override_usage = "can bridge [BUS OPTIONS] --to [BUS OPTIONS]")]
pub(crate) struct Args {
    #[command(flatten)]
    bus: BusArgs,

    /// The options of the second bus, which are the same as those of the first. This has to
    /// come last
    #[arg(long, required = true, num_args = 1.., allow_hyphen_values = true, value_name = "BUS OPTIONS", value_parser = clap::value_parser!(OsString))]
    to: Vec<OsString>,
}

impl Args {
    fn second(&self) -> Result<BusArgs> {
        let command = BusArgs::augment_args(clap::Command::new("can bridge … --to"));
        let words = iter::once(OsString::from("can")).chain(self.to.iter().cloned());
        command
            .try_get_matches_from(words)
            .and_then(|matches| BusArgs::from_arg_matches(&matches))
            .map_err(|e| Error::new(ErrorKind::InvalidInput, format!("after --to: {e}")))
    }
}

pub(crate) fn run(args: &Args, env: &Env) -> Result<()> {
    let second = args.second()?;
    let (a, b) = (args.bus.open()?, second.open()?);
    let one_way = Notifier::new([Arc::clone(&a)])
        .with(Redirect::to(Arc::clone(&b)))
        .start()?;
    let other_way = Notifier::new([b]).with(Redirect::to(a)).start()?;
    eprintln!("bridging; Ctrl+C ends it");
    let mut closed = false;
    while !closed
        && env
            .stop
            .sleep_until(Instant::now() + Duration::from_millis(100))
    {
        closed = one_way.open_buses() == 0 || other_way.open_buses() == 0;
    }
    let results = [one_way.stop(), other_way.stop()];
    if closed {
        return Err(Error::new(ErrorKind::Closed, "one of the buses was closed"));
    }
    results.into_iter().collect()
}
