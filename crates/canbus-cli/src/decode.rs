//! `can decode`: shows what messages mean.

use std::path::PathBuf;
use std::time::{Duration, Instant};

use canbus::{BufferedReader, Error, ErrorKind, Message, Notifier, Result};
use canbus_db::{Database, Decoded};

use crate::bus_args::BusArgs;
use crate::database::{LoadArgs, decode, origin};
use crate::logger::seconds;
use crate::output::{Env, count};

/// How long to wait for a message before looking whether to stop.
const POLL: Duration = Duration::from_millis(20);

#[derive(Debug, clap::Args)]
pub(crate) struct Args {
    /// The database: a dbc, arxml, kcd, sym, dbf or ldf file
    database: PathBuf,

    /// The log file to decode. Without it, a bus is
    input: Option<PathBuf>,

    /// Only show this message, or a signal of it: `EngineData` or `EngineData.EngineSpeed`.
    /// Can be given several times
    #[arg(long, value_name = "NAME")]
    only: Vec<String>,

    /// Also show messages that the database doesn't have
    #[arg(short, long)]
    all: bool,

    /// End after this many seconds, for a bus
    #[arg(short, long, value_name = "SECONDS", value_parser = seconds, conflicts_with = "input")]
    duration: Option<Duration>,

    #[command(flatten)]
    load: LoadArgs,

    #[command(flatten)]
    bus: BusArgs,
}

struct Decoder<'a> {
    db: &'a Database,
    only: &'a [String],
    all: bool,
    env: &'a Env,
    unknown: u64,
}

impl<'a> Decoder<'a> {
    fn new(db: &'a Database, args: &'a Args, env: &'a Env) -> Result<Self> {
        for name in &args.only {
            if db.message(name).is_none() {
                db.signal(name)?;
            }
        }
        Ok(Self {
            db,
            only: &args.only,
            all: args.all,
            env,
            unknown: 0,
        })
    }

    fn show(&mut self, msg: &Message) {
        let Some(mut decoded) = decode(self.db, &msg.frame) else {
            self.unknown += 1;
            if self.all {
                self.env.print(&format!("{}\n", canbus_io::display(msg)));
            }
            return;
        };
        if self.only.is_empty() || self.retain(&mut decoded) {
            self.env.print(&format!("{} {decoded}\n", origin(msg)));
        }
    }

    /// Takes away what wasn't asked for, and returns whether something is left.
    fn retain(&self, decoded: &mut Decoded<'_>) -> bool {
        let name = &decoded.message.name;
        if self.only.contains(name) {
            return true;
        }
        let is_wanted = |path: String| self.only.contains(&path);
        decoded
            .signals
            .retain(|s| is_wanted(format!("{name}.{}", s.signal.name)));
        for contained in &mut decoded.contained {
            if let Some(inner) = &mut contained.message {
                let path = format!("{name}.{}", inner.message.name);
                inner
                    .signals
                    .retain(|s| is_wanted(format!("{path}.{}", s.signal.name)));
            }
        }
        let has_signals = |inner: &Decoded<'_>| !inner.signals.is_empty();
        decoded
            .contained
            .retain(|c| c.message.as_ref().is_some_and(has_signals));
        !decoded.signals.is_empty() || !decoded.contained.is_empty()
    }
}

pub(crate) fn run(args: &Args, env: &Env) -> Result<()> {
    let db = args.load.open(&args.database)?;
    let mut decoder = Decoder::new(&db, args, env)?;
    match &args.input {
        Some(path) => {
            for msg in canbus_io::read(path)? {
                if env.stop.is_set() {
                    break;
                }
                decoder.show(&msg?);
            }
        }
        None => receive(args, env, &mut decoder)?,
    }
    if decoder.unknown > 0 && !args.all {
        let unknown = count(decoder.unknown, "message");
        log::warn!("left out {unknown} that the database doesn't have; --all shows them");
    }
    Ok(())
}

fn receive(args: &Args, env: &Env, decoder: &mut Decoder<'_>) -> Result<()> {
    let bus = args.bus.open()?;
    let reader = BufferedReader::new();
    let notifier = Notifier::new([bus]).with_inline(reader.clone()).start()?;
    let end = args.duration.and_then(|d| Instant::now().checked_add(d));
    while !env.stop.is_set() && end.is_none_or(|end| Instant::now() < end) {
        match reader.recv(Some(POLL)) {
            Some(msg) => decoder.show(&msg),
            None if notifier.open_buses() == 0 => {
                return Err(Error::new(ErrorKind::Closed, "the bus was closed"));
            }
            None => {}
        }
    }
    notifier.stop()?;
    if reader.dropped() > 0 {
        let lost = count(reader.dropped(), "message");
        log::warn!("lost {lost}, as printing was too slow");
    }
    Ok(())
}
