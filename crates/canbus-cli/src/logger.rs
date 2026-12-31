//! `can logger`: records a bus.

use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, PoisonError};
use std::time::{Duration, Instant};

use canbus::{
    Decoder as _, Decoders, Error, ErrorKind, Filter, Frame, Listener, Message, Notifier, Result,
};
use canbus_io::{RotatingWriter, TrcVersion, TriggeredWriter, WriteOptions};

use crate::bus_args::{BusArgs, filter};
use crate::output::{Env, Stop, count};
use crate::protocols::{self, ProtocolArgs};

#[derive(Debug, clap::Args)]
pub(crate) struct Args {
    /// The file to write, replacing one that exists. Its extension says the format: blf,
    /// asc, log, trc, csv, mf4, db, pcap, pcapng or txt. Without it, the messages are printed
    #[arg(short, long, alias = "file_name", value_name = "FILE")]
    file_name: Option<PathBuf>,

    /// Start a new file when one has this many bytes, such as 500000 or 100M
    #[arg(short = 's', long, alias = "file_size", value_name = "BYTES", value_parser = bytes, requires = "file_name")]
    file_size: Option<u64>,

    /// Start a new file after this many seconds
    #[arg(long, value_name = "SECONDS", value_parser = seconds, requires = "file_name")]
    file_time: Option<Duration>,

    /// Only write a file when a message with this hex identifier comes, or with `error` an
    /// error frame. Each time gives a file with the time in its name. Can be given several times
    #[arg(long, value_name = "ID[:MASK]", value_parser = trigger, requires = "file_name", conflicts_with_all = ["file_size", "file_time"])]
    trigger: Vec<Trigger>,

    /// How many seconds before the trigger the file starts
    #[arg(long, value_name = "SECONDS", value_parser = seconds, default_value = "10", requires = "trigger")]
    before: Duration,

    /// How many seconds after the last trigger the file ends
    #[arg(long, value_name = "SECONDS", value_parser = seconds, default_value = "10", requires = "trigger")]
    after: Duration,

    #[command(flatten)]
    write: WriteArgs,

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

/// How to write a file.
#[derive(Debug, clap::Args)]
pub(crate) struct WriteArgs {
    /// How much to compress BLF, MF4 and .gz files, from 0 (not) to 9 (slowly)
    #[arg(long, alias = "compression_level", value_name = "LEVEL", value_parser = clap::value_parser!(u32).range(0..=9))]
    compression_level: Option<u32>,

    /// The version of TRC files: 1.0 to 1.3, 2.0, 2.1 or 3.0, the only one with CAN XL
    #[arg(long, value_name = "VERSION", default_value_t)]
    trc_version: TrcVersion,
}

impl WriteArgs {
    pub(crate) fn options(&self) -> WriteOptions {
        let options = WriteOptions::new().trc_version(self.trc_version);
        match self.compression_level {
            Some(level) => options.compression(level),
            None => options,
        }
    }
}

/// What starts a file.
#[derive(Debug, Clone, Copy)]
enum Trigger {
    Error,
    Id(Filter),
}

impl Trigger {
    fn is_met(&self, frame: &Frame) -> bool {
        // Filters also let error frames through.
        match (self, matches!(frame, Frame::Error(_))) {
            (Self::Error, is_error) => is_error,
            (Self::Id(filter), is_error) => !is_error && filter.matches(frame),
        }
    }
}

fn trigger(text: &str) -> std::result::Result<Trigger, String> {
    if text.eq_ignore_ascii_case("error") {
        return Ok(Trigger::Error);
    }
    let whole = format!("{text}:1FFFFFFF");
    filter(if text.contains(':') { text } else { &whole }).map(Trigger::Id)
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

/// The files being written.
enum Files {
    Rotating(RotatingWriter),
    Triggered(TriggeredWriter),
}

impl Files {
    fn create(args: &Args, path: &Path) -> Result<Self> {
        let options = args.write.options();
        if !args.trigger.is_empty() {
            let triggers = args.trigger.clone();
            let file = TriggeredWriter::create(path, options)?
                .before(args.before)
                .after(args.after)
                .when(move |msg| triggers.iter().any(|t| t.is_met(&msg.frame)));
            return Ok(Self::Triggered(file));
        }
        let mut file = RotatingWriter::create(path, options)?;
        if let Some(size) = args.file_size {
            file = file.max_size(size);
        }
        if let Some(age) = args.file_time {
            file = file.max_age(age);
        }
        Ok(Self::Rotating(file))
    }
}

/// What the recording thread tells the main one.
#[derive(Default)]
struct Progress {
    recorded: u64,
    left_out: u64,
    triggers: u32,
    /// Why no more will come.
    closed: Option<Error>,
}

struct Recorder {
    /// Printed if there is none.
    file: Option<Files>,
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
        let written = match &mut self.file {
            Some(Files::Rotating(file)) => Some(file.write(msg)),
            Some(Files::Triggered(file)) => {
                let result = file.write(msg);
                let (triggers, left_out) = (file.triggers(), file.left_out());
                let mut progress = self.progress();
                (progress.triggers, progress.left_out) = (triggers, left_out);
                Some(result)
            }
            None => None,
        };
        match written {
            Some(result) => match result {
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
            Some(Files::Rotating(file)) => file.finish(),
            Some(Files::Triggered(file)) => file.finish(),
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
        Some(path) => Some(Files::create(args, path)?),
        None => None,
    };
    let to_file = file.is_some();
    if !args.trigger.is_empty() {
        eprintln!("waiting for the trigger; Ctrl+C ends it");
    } else if to_file {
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
    if !args.trigger.is_empty() {
        eprintln!(
            "recorded around {}",
            count(progress.triggers.into(), "trigger")
        );
    } else if to_file {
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
