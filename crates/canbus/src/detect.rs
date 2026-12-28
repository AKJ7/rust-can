//! Finding out which channels there are, and which backends can work here.
//!
//! [`detect`] asks every backend for its channels, and reports about each of them. A backend
//! that found nothing is then not the same as one whose library is missing:
//!
//! ```
//! use canbus::detect::{DetectOptions, Outcome, detect};
//!
//! let options = DetectOptions::default().with_interfaces(["virtual", "vector"]);
//! for backend in detect(&options).backends {
//!     match backend.outcome {
//!         Outcome::Found(channels) => {
//!             for channel in channels {
//!                 println!("{} {}", channel.config.channel, channel.description);
//!             }
//!         }
//!         Outcome::Nothing => println!("{}: nothing connected", backend.interface),
//!         Outcome::Unavailable(why) => println!("{}: {why}", backend.interface),
//!         other => println!("{}: {other:?}", backend.interface),
//!     }
//! }
//! ```
//!
//! [`check`] only looks whether the backends could work, and opens no device.
//!
//! Results are not kept, as adapters come and go. A program that asks often should keep them
//! as long as suits it.
//!
//! # Isolation
//!
//! A vendor's library runs in this process, and takes it down if it crashes. With
//! [`Isolation`], each is asked in a process of its own. That is a program which calls
//! [`Isolation::serve`], such as this one, started with another argument.

use std::collections::BTreeMap;
use std::ffi::OsString;
use std::fs;
use std::io::Read as _;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::{Arc, PoisonError, RwLock, mpsc};
use std::thread;
use std::time::{Duration, Instant};

use serde_json::{Map, Value as Json, json};

use crate::notifier::panic_message;
use crate::registry::{self, Kind};
use crate::{BusConfig, Error, ErrorKind, Result, Value};

/// Long enough for a socketcand server, which reports every 3 s.
const DEFAULT_TIMEOUT: Duration = Duration::from_secs(10);
/// Comes before an isolated process's answer, as libraries may print something too.
const MARK: &str = "rust-can-answer:";
/// How often to look whether an isolated process has ended.
const POLL: Duration = Duration::from_millis(10);

/// A channel that can be opened.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct Detected {
    /// Opens it, once a bitrate is added where one is needed.
    pub config: BusConfig,
    /// What it is, such as the adapter's name and serial number.
    pub description: String,
    /// What to know before opening it, such as that another backend is the better one.
    pub hint: Option<String>,
}

impl Detected {
    /// A channel without a hint.
    pub fn new(config: BusConfig, description: impl Into<String>) -> Self {
        Self {
            config,
            description: description.into(),
            hint: None,
        }
    }

    /// With something to know before opening it.
    #[must_use]
    pub fn with_hint(mut self, hint: impl Into<String>) -> Self {
        self.hint = Some(hint.into());
        self
    }
}

/// What came of asking a backend.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub enum Outcome {
    /// These channels are there.
    Found(Vec<Detected>),
    /// The backend works, but has no channels now.
    Nothing,
    /// The backend can't be used here, for this reason: it isn't compiled in, or its library
    /// is missing.
    Unavailable(String),
    /// The backend can't list channels, so they have to be known.
    Unsupported,
    /// Listing them failed.
    Failed(String),
    /// It took too long. It may still go on in the background.
    TimedOut,
}

impl Outcome {
    /// One word for it: `found`, `nothing`, `unavailable`, `unsupported`, `failed` or
    /// `timeout`.
    pub fn name(&self) -> &'static str {
        match self {
            Self::Found(_) => "found",
            Self::Nothing => "nothing",
            Self::Unavailable(_) => "unavailable",
            Self::Unsupported => "unsupported",
            Self::Failed(_) => "failed",
            Self::TimedOut => "timeout",
        }
    }

    /// The channels, if there are any.
    pub fn channels(&self) -> &[Detected] {
        match self {
            Self::Found(channels) => channels,
            _ => &[],
        }
    }

    fn failure(&self) -> Option<&str> {
        match self {
            Self::Unavailable(why) | Self::Failed(why) => Some(why),
            _ => None,
        }
    }

    fn from_result(result: Result<Vec<Detected>>) -> Self {
        match result {
            Ok(channels) if channels.is_empty() => Self::Nothing,
            Ok(channels) => Self::Found(channels),
            Err(e) => match e.kind() {
                ErrorKind::Unavailable => Self::Unavailable(e.message().to_owned()),
                ErrorKind::Unsupported => Self::Unsupported,
                _ => Self::Failed(e.message().to_owned()),
            },
        }
    }
}

/// What came of asking one backend.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct BackendReport {
    /// The backend's interface name.
    pub interface: String,
    /// What it found.
    pub outcome: Outcome,
    /// How long it took.
    pub elapsed: Duration,
    /// Why it failed at first, if it only worked when it was asked again while no other
    /// backend was busy. Some vendors' libraries don't get along with each other.
    pub failed_with_others: Option<String>,
}

/// What came of asking the backends, sorted by their names.
#[derive(Debug, Clone, PartialEq, Default)]
#[non_exhaustive]
pub struct Report {
    /// One for each backend.
    pub backends: Vec<BackendReport>,
}

impl Report {
    /// The channels of all backends.
    pub fn channels(&self) -> impl Iterator<Item = &Detected> {
        self.backends.iter().flat_map(|b| b.outcome.channels())
    }

    /// As JSON: a list of backends with `interface`, `outcome` (see [`Outcome::name`]),
    /// `seconds`, and where there is something to say `reason`, `failed_with_others` and
    /// `channels`.
    pub fn to_json(&self) -> Json {
        let backends = self.backends.iter().map(|backend| {
            let mut object = outcome_to_json(&backend.outcome);
            object.insert("interface".into(), json!(backend.interface));
            object.insert("seconds".into(), json!(backend.elapsed.as_secs_f64()));
            if let Some(why) = &backend.failed_with_others {
                object.insert("failed_with_others".into(), json!(why));
            }
            Json::Object(object)
        });
        Json::Array(backends.collect())
    }
}

/// What to ask, and for how long.
#[derive(Debug, Clone)]
#[non_exhaustive]
pub struct DetectOptions {
    /// The interface names of the backends to ask; all if `None`.
    pub interfaces: Option<Vec<String>>,
    /// How long all of them may take together. Those that fail are asked again one by one,
    /// for as long again.
    pub timeout: Duration,
    /// Addresses of can-servers to ask for their buses, such as `192.168.1.20:8765` or
    /// `raspberrypi?token=secret`. They can't be found by themselves.
    pub servers: Vec<String>,
    /// Asks vendors' libraries in processes of their own.
    pub isolation: Option<Isolation>,
}

impl Default for DetectOptions {
    /// Every backend, in this process, for 10 s.
    fn default() -> Self {
        Self {
            interfaces: None,
            timeout: DEFAULT_TIMEOUT,
            servers: Vec::new(),
            isolation: None,
        }
    }
}

impl DetectOptions {
    /// With only these backends.
    #[must_use]
    pub fn with_interfaces<T: Into<String>>(mut self, names: impl IntoIterator<Item = T>) -> Self {
        self.interfaces = Some(names.into_iter().map(Into::into).collect());
        self
    }

    /// With another timeout.
    #[must_use]
    pub fn with_timeout(mut self, timeout: Duration) -> Self {
        self.timeout = timeout;
        self
    }

    /// With can-servers to ask.
    #[must_use]
    pub fn with_servers<T: Into<String>>(mut self, servers: impl IntoIterator<Item = T>) -> Self {
        self.servers = servers.into_iter().map(Into::into).collect();
        self
    }

    /// With vendors' libraries in processes of their own.
    #[must_use]
    pub fn with_isolation(mut self, isolation: Isolation) -> Self {
        self.isolation = Some(isolation);
        self
    }

    /// Those to ask, sorted, without the ones that are there twice.
    fn names(&self) -> Vec<String> {
        let mut names = self.interfaces.clone().unwrap_or_else(|| {
            let mut names = crate::interfaces();
            names.extend(registry::FEATURES.iter().map(|name| (*name).to_owned()));
            names
        });
        names.sort_unstable();
        names.dedup();
        names
    }
}

/// Whether a backend can work.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Check {
    /// The backend's interface name.
    pub interface: String,
    /// What it uses, such as the version and place of the vendor's library, or why it can't
    /// work. Empty if there is nothing to say.
    pub result: std::result::Result<String, String>,
}

type Detector = dyn Fn(&DetectOptions) -> Result<Vec<Detected>> + Send + Sync;

static DETECTORS: RwLock<BTreeMap<String, Arc<Detector>>> = RwLock::new(BTreeMap::new());

/// Lets [`detect`] list the channels of a backend from another crate, which was added with
/// [`register`](crate::register).
///
/// The function may take its time, and may fail: [`ErrorKind::Unavailable`] says that the
/// backend can't be used here.
///
/// # Errors
///
/// [`ErrorKind::InvalidInput`] if there is no such backend, or it already has a detector.
pub fn register_detector(
    name: impl Into<String>,
    detector: impl Fn(&DetectOptions) -> Result<Vec<Detected>> + Send + Sync + 'static,
) -> Result<()> {
    let name = name.into();
    let mut detectors = DETECTORS.write().unwrap_or_else(PoisonError::into_inner);
    let theirs = matches!(registry::kind(&name), Kind::Registered);
    if !theirs || detectors.contains_key(&name) {
        let message =
            format!("can't detect channels of `{name}`: it isn't registered, or has a detector");
        return Err(Error::new(ErrorKind::InvalidInput, message));
    }
    detectors.insert(name, Arc::new(detector));
    Ok(())
}

/// Asks the backends which channels they have. All are asked at the same time, and those
/// that failed again on their own.
pub fn detect(options: &DetectOptions) -> Report {
    let names = options.names();
    let options = Arc::new(options.clone());
    let answers = ask(names, &options, Instant::now() + options.timeout);
    let mut backends: Vec<BackendReport> = answers
        .into_iter()
        .map(|(interface, outcome, elapsed)| BackendReport {
            interface,
            outcome,
            elapsed,
            failed_with_others: None,
        })
        .collect();

    let deadline = Instant::now() + options.timeout;
    let alone = backends.len() == 1;
    for backend in &mut backends {
        let compiled_in = !matches!(registry::kind(&backend.interface), Kind::Missing(_));
        let Some(why) = backend.outcome.failure().map(str::to_owned) else {
            continue;
        };
        if alone || !compiled_in || Instant::now() >= deadline {
            continue;
        }
        let again = ask(vec![backend.interface.clone()], &options, deadline);
        for (_, outcome, elapsed) in again {
            // Else the first reason is as good.
            if outcome.failure().is_none() && outcome != Outcome::TimedOut {
                backend.outcome = outcome;
                backend.elapsed = elapsed;
                backend.failed_with_others = Some(why.clone());
            }
        }
    }
    Report { backends }
}

/// Asks backends at the same time, each on a thread. The result has the same order.
fn ask(
    names: Vec<String>,
    options: &Arc<DetectOptions>,
    deadline: Instant,
) -> Vec<(String, Outcome, Duration)> {
    let start = Instant::now();
    let (sender, receiver) = mpsc::channel();
    let mut answers: Vec<Option<(Outcome, Duration)>> = vec![None; names.len()];
    for (index, name) in names.iter().enumerate() {
        let (sender, options, name) = (sender.clone(), Arc::clone(options), name.clone());
        let thread = thread::Builder::new().name(format!("canbus-detect-{name}"));
        let spawned = thread.spawn(move || {
            let outcome = one(&name, &options, deadline);
            // Nobody listens any more after the deadline.
            let _ = sender.send((index, outcome, start.elapsed()));
        });
        if let Err(e) = spawned {
            let outcome = Outcome::Failed(format!("can't start a thread: {e}"));
            answers[index] = Some((outcome, Duration::ZERO));
        }
    }
    drop(sender);
    while let Ok((index, outcome, elapsed)) =
        receiver.recv_timeout(deadline.saturating_duration_since(Instant::now()))
    {
        answers[index] = Some((outcome, elapsed));
    }
    names
        .into_iter()
        .zip(answers)
        .map(|(name, answer)| {
            let (outcome, elapsed) = answer.unwrap_or((Outcome::TimedOut, start.elapsed()));
            (name, outcome, elapsed)
        })
        .collect()
}

fn one(name: &str, options: &DetectOptions, deadline: Instant) -> Outcome {
    let kind = registry::kind(name);
    if let (Kind::Builtin { check: Some(_), .. }, Some(isolation)) = (&kind, &options.isolation) {
        return match isolation.ask("detect", name, deadline) {
            Ok(Some(answer)) => outcome_from_json(&answer)
                .unwrap_or_else(|| Outcome::Failed("its process gave no proper answer".into())),
            Ok(None) => Outcome::TimedOut,
            Err(why) => Outcome::Failed(why),
        };
    }
    let result = catch_unwind(AssertUnwindSafe(|| match kind {
        Kind::Builtin { detect, .. } => detect.map_or_else(unsupported, |detect| detect(options)),
        Kind::Registered => {
            let detectors = DETECTORS.read().unwrap_or_else(PoisonError::into_inner);
            let detector = detectors.get(name).cloned();
            drop(detectors);
            detector.map_or_else(unsupported, |detector| detector(options))
        }
        Kind::Missing(why) => Err(Error::new(ErrorKind::Unavailable, why)),
    }));
    match result {
        Ok(result) => Outcome::from_result(result),
        Err(panic) => Outcome::Failed(format!("it panicked: {}", panic_message(&*panic))),
    }
}

fn unsupported() -> Result<Vec<Detected>> {
    let message = "this backend can't list its channels";
    Err(Error::new(ErrorKind::Unsupported, message))
}

/// Looks whether each backend can work, without opening a device: whether it is compiled in,
/// and its vendor's library is there. Sorted by name.
///
/// Vendors' libraries are loaded for this; with an [`Isolation`], in processes of their own.
pub fn check(isolation: Option<&Isolation>) -> Vec<Check> {
    let names = DetectOptions::default().names();
    let checks = names.into_iter().map(|interface| {
        let result = match registry::kind(&interface) {
            Kind::Builtin {
                check: Some(check), ..
            } => match isolation {
                Some(isolation) => check_isolated(isolation, &interface),
                None => check().map_err(|e| e.message().to_owned()),
            },
            Kind::Builtin { .. } | Kind::Registered => Ok(String::new()),
            Kind::Missing(why) => Err(why),
        };
        Check { interface, result }
    });
    checks.collect()
}

fn check_isolated(isolation: &Isolation, name: &str) -> std::result::Result<String, String> {
    let deadline = Instant::now() + DEFAULT_TIMEOUT;
    let answer = isolation.ask("check", name, deadline)?;
    let answer = answer.ok_or("it takes too long to load")?;
    let text = |key: &str| Some(answer.get(key)?.as_str()?.to_owned());
    match (text("works"), text("reason")) {
        (Some(works), _) => Ok(works),
        (_, Some(why)) => Err(why),
        _ => Err("its process gave no proper answer".into()),
    }
}

/// A program that asks a vendor's library in a process of its own.
///
/// It is started with the arguments and one more, which it has to pass to
/// [`Isolation::serve`]:
///
/// ```no_run
/// use canbus::detect::{DetectOptions, Isolation, detect};
///
/// let mut arguments = std::env::args().skip(1);
/// if arguments.next().as_deref() == Some("--ask-library") {
///     Isolation::serve(&arguments.next().unwrap_or_default());
///     return;
/// }
/// let program = std::env::current_exe().unwrap();
/// let isolation = Isolation::new(program, ["--ask-library"]);
/// let report = detect(&DetectOptions::default().with_isolation(isolation));
/// ```
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Isolation {
    program: PathBuf,
    arguments: Vec<OsString>,
}

impl Isolation {
    /// Starts this program with these arguments.
    pub fn new<T: Into<OsString>>(
        program: impl Into<PathBuf>,
        arguments: impl IntoIterator<Item = T>,
    ) -> Self {
        Self {
            program: program.into(),
            arguments: arguments.into_iter().map(Into::into).collect(),
        }
    }

    /// Answers one question on the standard output. What the question means is between this
    /// and the process that asks, so both should be the same version.
    #[allow(clippy::print_stdout)] // that is where the answer goes
    pub fn serve(question: &str) {
        let answer = match question.split_once(':') {
            Some(("detect", name)) => {
                let options = DetectOptions::default();
                outcome_to_json(&one(name, &options, Instant::now()))
            }
            Some(("check", name)) => {
                let result = match registry::kind(name) {
                    Kind::Builtin {
                        check: Some(check), ..
                    } => check(),
                    _ => Ok(String::new()),
                };
                let (key, text) = match result {
                    Ok(works) => ("works", works),
                    Err(e) => ("reason", e.message().to_owned()),
                };
                Map::from_iter([(key.to_owned(), Json::String(text))])
            }
            _ => Map::new(),
        };
        println!("{MARK}{}", Json::Object(answer));
    }

    /// `None` if there is no answer in time.
    fn ask(
        &self,
        what: &str,
        name: &str,
        deadline: Instant,
    ) -> std::result::Result<Option<Json>, String> {
        let mut child = Command::new(&self.program)
            .args(&self.arguments)
            .arg(format!("{what}:{name}"))
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::null())
            .spawn()
            .map_err(|e| format!("can't start a process for its library: {e}"))?;
        // Read elsewhere, as the process may wait for room, or leave it open to another one.
        let (sender, receiver) = mpsc::channel();
        if let Some(mut output) = child.stdout.take() {
            thread::spawn(move || {
                let mut bytes = Vec::new();
                let _ = output.read_to_end(&mut bytes);
                let _ = sender.send(bytes);
            });
        }
        let status = loop {
            match child.try_wait() {
                Ok(Some(status)) => break status,
                Ok(None) if Instant::now() < deadline => thread::sleep(POLL),
                Ok(None) => {
                    let _ = child.kill();
                    let _ = child.wait();
                    return Ok(None);
                }
                Err(e) => return Err(format!("can't wait for its library's process: {e}")),
            }
        };
        let bytes = receiver.recv_timeout(Duration::from_secs(1));
        let output = String::from_utf8_lossy(&bytes.unwrap_or_default()).into_owned();
        let answer = output.rsplit_once(MARK).and_then(|(_, answer)| {
            let answer = answer.lines().next().unwrap_or_default();
            serde_json::from_str(answer).ok()
        });
        // It may also crash after it answered, when the library is unloaded.
        match answer {
            Some(answer) => Ok(Some(answer)),
            None => Err(format!("its library crashed ({status})")),
        }
    }
}

fn outcome_to_json(outcome: &Outcome) -> Map<String, Json> {
    let mut object = Map::new();
    object.insert("outcome".into(), json!(outcome.name()));
    if let Some(why) = outcome.failure() {
        object.insert("reason".into(), json!(why));
    }
    if let Outcome::Found(channels) = outcome {
        let channels = channels.iter().map(|channel| {
            let mut object = Map::new();
            let config = &channel.config;
            object.insert("interface".into(), json!(config.interface));
            object.insert("channel".into(), json!(config.channel));
            if !config.extra.is_empty() {
                let options = config.extra.iter().map(|(key, value)| match key.as_str() {
                    // Reports get shown and stored.
                    "token" => (key.clone(), json!("***")),
                    _ => (key.clone(), value_to_json(value)),
                });
                object.insert("options".into(), Json::Object(options.collect()));
            }
            object.insert("description".into(), json!(channel.description));
            if let Some(hint) = &channel.hint {
                object.insert("hint".into(), json!(hint));
            }
            Json::Object(object)
        });
        object.insert("channels".into(), Json::Array(channels.collect()));
    }
    object
}

fn value_to_json(value: &Value) -> Json {
    match value {
        Value::Bool(value) => json!(value),
        Value::Int(value) => json!(value),
        Value::Float(value) => json!(value),
        Value::String(value) => json!(value),
    }
}

fn value_from_json(json: &Json) -> Value {
    match json {
        Json::Bool(value) => Value::Bool(*value),
        Json::Number(value) => value.as_i64().map_or_else(
            || Value::Float(value.as_f64().unwrap_or_default()),
            Value::Int,
        ),
        Json::String(value) => Value::String(value.clone()),
        other => Value::String(other.to_string()),
    }
}

fn outcome_from_json(json: &Json) -> Option<Outcome> {
    let text = |json: &Json, key: &str| Some(json.get(key)?.as_str()?.to_owned());
    Some(match text(json, "outcome")?.as_str() {
        "found" => {
            let channels = json.get("channels")?.as_array()?.iter().map(|channel| {
                let config = BusConfig::new(text(channel, "interface")?, text(channel, "channel")?);
                let options = channel.get("options").and_then(Json::as_object);
                let options = options.into_iter().flatten();
                let config = options.fold(config, |config, (key, value)| {
                    config.with_extra(key, value_from_json(value))
                });
                Some(Detected {
                    config,
                    description: text(channel, "description")?,
                    hint: text(channel, "hint"),
                })
            });
            Outcome::Found(channels.collect::<Option<_>>()?)
        }
        "nothing" => Outcome::Nothing,
        "unavailable" => Outcome::Unavailable(text(json, "reason")?),
        "unsupported" => Outcome::Unsupported,
        "failed" => Outcome::Failed(text(json, "reason")?),
        "timeout" => Outcome::TimedOut,
        _ => return None,
    })
}

/// What to say about a vendor's library that was loaded.
#[allow(dead_code)] // depends on the backends
pub(crate) fn library(path: &Path, version: &str) -> String {
    match version {
        "" => path.display().to_string(),
        version => format!("{}, version {version}", path.display()),
    }
}

/// Says so if a vendor's library is missing, but Linux has a driver for the adapter.
#[allow(dead_code)] // depends on the backends
pub(crate) fn socketcan_instead(error: Error, driver: &str) -> Error {
    let interfaces = network_interfaces();
    let theirs = interfaces.iter().filter(|i| i.driver.starts_with(driver));
    let names: Vec<&str> = theirs.map(|i| i.name.as_str()).collect();
    if names.is_empty() {
        return error;
    }
    let message = format!(
        "{}. Linux has a driver for the adapter: use socketcan with {}",
        error.message().trim_end_matches('.'),
        names.join(", ")
    );
    Error::new(error.kind(), message)
}

/// A CAN interface of Linux.
#[allow(dead_code)] // depends on the backends
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct NetworkInterface {
    pub(crate) name: String,
    /// The kernel's driver, or empty for a virtual one.
    pub(crate) driver: String,
    /// What a USB adapter calls itself, or empty.
    pub(crate) product: String,
}

#[allow(dead_code)] // depends on the backends
pub(crate) fn network_interfaces() -> Vec<NetworkInterface> {
    network_interfaces_in(Path::new("/sys/class/net"))
}

/// Sorted by name. Empty on systems that don't have this directory.
fn network_interfaces_in(directory: &Path) -> Vec<NetworkInterface> {
    /// `ARPHRD_CAN`.
    const CAN: &str = "280";

    let read = |path: PathBuf| {
        let text = fs::read_to_string(path).unwrap_or_default();
        text.trim().to_owned()
    };
    let entries = fs::read_dir(directory).into_iter().flatten().flatten();
    let mut interfaces: Vec<NetworkInterface> = entries
        .filter(|entry| read(entry.path().join("type")) == CAN)
        .map(|entry| {
            let device = entry.path().join("device");
            let driver = fs::canonicalize(device.join("driver")).ok();
            let driver = driver.as_deref().and_then(Path::file_name);
            // The adapter is one level above its USB interface.
            let above = fs::canonicalize(&device).ok();
            let above = above.as_deref().and_then(Path::parent);
            NetworkInterface {
                name: entry.file_name().to_string_lossy().into_owned(),
                driver: driver.map_or_else(String::new, |d| d.to_string_lossy().into_owned()),
                product: above.map_or_else(String::new, |above| read(above.join("product"))),
            }
        })
        .collect();
    interfaces.sort_unstable_by(|a, b| a.name.cmp(&b.name));
    interfaces
}

#[cfg(test)]
mod tests;
