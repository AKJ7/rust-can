//! `can logger`: records a bus.

use std::path::PathBuf;
use std::sync::{Arc, Mutex, PoisonError};
use std::time::{Duration, Instant};

use canbus::{Decoder as _, Decoders, Error, ErrorKind, Listener, Message, Notifier, Result};
use canbus_io::{RotatingWriter, WriteOptions};

use crate::bus_args::BusArgs;
use crate::output::{Env, Stop, count};
use crate::protocols::{self, ProtocolArgs};

#[derive(Debug, clap::Args)]
pub(crate) struct Args {
    /// The file to write, replacing one that exists. Its extension says the format: blf,
    /// asc, log, trc, csv or txt. Without it, the messages are printed
    #[arg(short, long, alias = "file_name", value_name = "FILE")]
    file_name: Option<PathBuf>,

    /// Start a new file when one has this many bytes, such as 500000 or 100M
    #[arg(short = 's', long, alias = "file_size", value_name = "BYTES", value_parser = bytes, requires = "file_name")]
    file_size: Option<u64>,

    /// Start a new file after this many seconds
    #[arg(long, value_name = "SECONDS", value_parser = seconds, requires = "file_name")]
    file_time: Option<Duration>,

    /// How much to compress BLF, MF4 and .gz files, from 0 (not) to 9 (slowly)
    #[arg(long, alias = "compression_level", value_name = "LEVEL", value_parser = clap::value_parser!(u32).range(0..=9))]
    compression_level: Option<u32>,

    /// End after this many messages
    #[arg(short = 'n', long, value_name = "MESSAGES", value_parser = clap::value_parser!(u64).range(1..))]
    count: Option<u64>,

    /// End after this many seconds
    #[arg(short, long, value_name = "SECONDS", value_parser = seconds)]
    duration: Option<Duration>,

    #[command(flatten)]
    protocols: ProtocolArgs,

    #[command(flatten)]
    bus: BusArgs,
}

pub(crate) fn seconds(text: &str) -> std::result::Result<Duration, String> {
    let seconds: f64 = text.parse().map_err(|_| "it is not a number")?;
    Duration::try_from_secs_f64(seconds).map_err(|e| e.to_string())
}

fn bytes(text: &str) -> std::result::Result<u64, String> {
    let (digits, unit) = match text.as_bytes().last() {
        Some(b'k' | b'K') => (&text[..text.len() - 1], 1_000),
        Some(b'M') => (&text[..text.len() - 1], 1_000_000),
        Some(b'G') => (&text[..text.len() - 1], 1_000_000_000),
        _ => (text, 1),
    };
    let number: u64 = digits
        .parse()
        .map_err(|_| "it is not a number of bytes, such as 500000 or 100M")?;
    match number.checked_mul(unit) {
        Some(bytes) if bytes > 0 => Ok(bytes),
        _ => Err("it is out of range".into()),
    }
}

pub(crate) fn write_options(level: Option<u32>) -> WriteOptions {
    let options = WriteOptions::new();
    match level {
        Some(level) => options.compression(level),
        None => options,
    }
}

/// What the recording thread tells the main one.
#[derive(Default)]
struct Progress {
    recorded: u64,
    left_out: u64,
    /// Why no more will come.
    closed: Option<Error>,
}

struct Recorder {
    /// Printed if there is none.
    file: Option<RotatingWriter>,
    env: Env,
    /// What printed messages mean.
    decoders: Option<Decoders>,
    /// Set when it needs no more.
    done: Stop,
    limit: Option<u64>,
    progress: Arc<Mutex<Progress>>,
}

impl Recorder {
    fn progress(&self) -> std::sync::MutexGuard<'_, Progress> {
        self.progress.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn print(&mut self, msg: &Message) {
        let mut line = canbus_io::display(msg).to_string();
        if let Some(info) = self.decoders.as_mut().and_then(|d| d.feed(msg)) {
            line = format!("{line}    {}", protocols::text(&info));
        }
        self.env.print(&(line + "\n"));
    }
}

impl Listener for Recorder {
    fn on_message(&mut self, msg: &Message) {
        if self.done.is_set() {
            return;
        }
        match &mut self.file {
            Some(file) => match file.write(msg) {
                Ok(()) => {}
                Err(e) if e.kind() == ErrorKind::Unsupported => {
                    log::debug!("left out a message: {e}");
                    self.progress().left_out += 1;
                    return;
                }
                Err(e) => {
                    self.progress().closed = Some(e);
                    self.done.set();
                    return;
                }
            },
            None => self.print(msg),
        }
        let recorded = {
            let mut progress = self.progress();
            progress.recorded += 1;
            progress.recorded
        };
        if self.limit.is_some_and(|limit| recorded >= limit) {
            self.done.set();
        }
    }

    fn on_error(&mut self, error: &Error) {
        if error.kind() == ErrorKind::Closed {
            let closed = Error::new(ErrorKind::Closed, error.message().to_owned());
            self.progress().closed = Some(closed);
            self.done.set();
        } else {
            log::warn!("{error}");
        }
    }

    fn stop(&mut self) -> Result<()> {
        match self.file.take() {
            Some(file) => file.finish(),
            None => Ok(()),
        }
    }
}

pub(crate) fn run(args: &Args, env: &Env) -> Result<()> {
    let decoders = args.protocols.decoders();
    if decoders.is_some() && args.file_name.is_some() {
        let text = "--decode only works for printed messages; `can logconvert` decodes files";
        return Err(Error::new(ErrorKind::Unsupported, text));
    }
    // The bus first: a wrong name should not cost an old recording.
    let bus = args.bus.open()?;
    let file = match &args.file_name {
        Some(path) => {
            let mut file = RotatingWriter::create(path, write_options(args.compression_level))?;
            if let Some(size) = args.file_size {
                file = file.max_size(size);
            }
            if let Some(age) = args.file_time {
                file = file.max_age(age);
            }
            Some(file)
        }
        None => None,
    };
    let to_file = file.is_some();
    if to_file {
        eprintln!("recording; Ctrl+C ends it");
    }
    let progress = Arc::<Mutex<Progress>>::default();
    let done = Stop::default();
    let recorder = Recorder {
        file,
        env: env.clone(),
        decoders,
        done: done.clone(),
        limit: args.count,
        progress: Arc::clone(&progress),
    };
    let notifier = Notifier::new([bus]).with(recorder).start()?;
    let end = args.duration.and_then(|d| Instant::now().checked_add(d));
    let tick = Duration::from_millis(20);
    while !done.is_set() && end.is_none_or(|end| Instant::now() < end) {
        let next = Instant::now() + tick;
        if !env.stop.sleep_until(end.map_or(next, |end| end.min(next))) {
            break;
        }
    }
    let missed = notifier.missed();
    notifier.stop()?;

    let mut progress = progress.lock().unwrap_or_else(PoisonError::into_inner);
    if to_file {
        eprintln!("recorded {}", count(progress.recorded, "message"));
    }
    if progress.left_out > 0 {
        let left_out = count(progress.left_out, "message");
        log::warn!("left out {left_out} that the format can't hold");
    }
    if missed > 0 {
        let missed = count(missed, "message");
        log::warn!("lost {missed}, as writing was too slow");
    }
    match progress.closed.take() {
        Some(e) => Err(e),
        None => Ok(()),
    }
}
