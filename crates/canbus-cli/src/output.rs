//! What the commands share: where they print, how they are told to stop, and the log.

use std::io::{self, Write};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::thread;
use std::time::{Duration, Instant};

use log::{LevelFilter, Log, Metadata, Record};

/// How often waiting looks whether to stop.
const POLL: Duration = Duration::from_millis(20);

/// Tells the commands to end.
#[derive(Clone, Default)]
pub(crate) struct Stop(Arc<AtomicBool>);

impl Stop {
    /// Returns whether it was set already.
    pub(crate) fn set(&self) -> bool {
        self.0.swap(true, Ordering::Relaxed)
    }

    pub(crate) fn is_set(&self) -> bool {
        self.0.load(Ordering::Relaxed)
    }

    /// Sleeps until then, or until it is set. Returns whether to go on.
    pub(crate) fn sleep_until(&self, due: Instant) -> bool {
        loop {
            if self.is_set() {
                return false;
            }
            let left = due.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return true;
            }
            thread::sleep(left.min(POLL));
        }
    }
}

/// How printing went.
pub(crate) enum Printed {
    Everything,
    /// The program that reads it has ended.
    Unwanted,
    Failed(io::Error),
}

/// What a command runs in, so that tests can look at it.
#[derive(Clone)]
pub(crate) struct Env {
    pub(crate) stop: Stop,
    out: Arc<Mutex<Out>>,
}

struct Out {
    to: Box<dyn Write + Send>,
    error: Option<io::Error>,
}

impl Env {
    pub(crate) fn new(out: impl Write + Send + 'static) -> Self {
        Self {
            stop: Stop::default(),
            out: Arc::new(Mutex::new(Out {
                to: Box::new(out),
                error: None,
            })),
        }
    }

    /// Prints some text at once. If that fails, this ends the command.
    pub(crate) fn print(&self, text: &str) {
        let mut out = self.out.lock().unwrap_or_else(PoisonError::into_inner);
        if out.error.is_some() {
            return;
        }
        let result = out.to.write_all(text.as_bytes());
        if let Err(e) = result.and_then(|()| out.to.flush()) {
            out.error = Some(e);
            self.stop.set();
        }
    }

    pub(crate) fn printed(&self) -> Printed {
        let mut out = self.out.lock().unwrap_or_else(PoisonError::into_inner);
        match out.error.take() {
            None => Printed::Everything,
            Some(e) if e.kind() == io::ErrorKind::BrokenPipe => Printed::Unwanted,
            Some(e) => Printed::Failed(e),
        }
    }
}

/// Shows what the libraries log, for people.
struct Stderr;

impl Log for Stderr {
    fn enabled(&self, metadata: &Metadata<'_>) -> bool {
        metadata.level() <= log::max_level()
    }

    fn log(&self, record: &Record<'_>) {
        if self.enabled(record.metadata()) {
            let level = record.level().as_str().to_ascii_lowercase();
            // Nothing can be done if this fails.
            let _ = writeln!(io::stderr(), "can: {level}: {}", record.args());
        }
    }

    fn flush(&self) {}
}

pub(crate) fn log_to_stderr(verbose: u8) {
    let level = match verbose {
        0 => LevelFilter::Warn,
        1 => LevelFilter::Info,
        _ => LevelFilter::Trace,
    };
    if log::set_logger(&Stderr).is_ok() {
        log::set_max_level(level);
    }
}

/// `1 message`, `2 messages`.
pub(crate) fn count(n: u64, what: &str) -> String {
    let s = if n == 1 { "" } else { "s" };
    format!("{n} {what}{s}")
}
