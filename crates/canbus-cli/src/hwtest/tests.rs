//! The checks on virtual buses, good ones and ones that are wrong in a certain way.

use std::io;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Mutex, Once};
use std::time::Duration;

use canbus::{
    Bus, BusConfig, BusInfo, BusState, Capabilities, Direction, Error, ErrorClass, ErrorFrame,
    ErrorKind, Filter, Frame, Message, Result, Timestamp, TimestampSource,
};
use serde_json::Value;

use super::checks::CHECKS;
use super::{Args, run};
use crate::output::Env;

/// How a bus is wrong.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Fault {
    None,
    /// Loses every seventh frame.
    Drops,
    /// Swaps every seventh frame with the next.
    Reorders,
    /// Gives every seventh frame twice.
    Repeats,
    /// Now and then, a timestamp is older than the one before.
    TurnsBack,
    /// Timestamps go on at half the speed.
    SlowClock,
    /// Loses the last byte of long frames.
    Shortens,
    /// Gives remote frames as data frames.
    ForgetsRemote,
    /// Loses the switch to the data bitrate.
    ForgetsBrs,
    /// Always receives its own.
    Echoes,
    /// Says that its own frames came from others.
    MarksOwnWrong,
    /// Sends even if it should only listen.
    Talks,
    IgnoresFilters,
    /// Can't be opened a second time.
    OpensOnce,
    /// Doesn't tell about errors.
    HidesErrors,
    /// Doesn't recover from bus-off.
    StaysOff,
    /// Somebody else sends too.
    Noisy,
}

const FAULTS: &[(&str, Fault)] = &[
    ("good", Fault::None),
    ("drops", Fault::Drops),
    ("reorders", Fault::Reorders),
    ("repeats", Fault::Repeats),
    ("turns_back", Fault::TurnsBack),
    ("slow_clock", Fault::SlowClock),
    ("shortens", Fault::Shortens),
    ("forgets_remote", Fault::ForgetsRemote),
    ("forgets_brs", Fault::ForgetsBrs),
    ("echoes", Fault::Echoes),
    ("marks_own_wrong", Fault::MarksOwnWrong),
    ("talks", Fault::Talks),
    ("ignores_filters", Fault::IgnoresFilters),
    ("opens_once", Fault::OpensOnce),
    ("hides_errors", Fault::HidesErrors),
    ("stays_off", Fault::StaysOff),
    ("noisy", Fault::Noisy),
];

const BITRATE: u32 = 500_000;

/// A virtual bus with a mode that only listens, errors when the bitrates differ, and a fault.
struct Bad {
    inner: Box<dyn Bus>,
    /// Where those with a wrong bitrate are, so that the others notice.
    disturbed: std::sync::Arc<Medium>,
    wrong: bool,
    info: BusInfo,
    fault: Fault,
    own: bool,
    listening: AtomicBool,
    off: AtomicBool,
    received: AtomicU32,
    waiting: Mutex<Vec<Message>>,
    start: Timestamp,
}

/// What the buses on one channel share.
#[derive(Default)]
struct Medium {
    disturbers: AtomicU32,
    opened: AtomicU32,
    was_off: AtomicBool,
}

static MEDIA: Mutex<std::collections::BTreeMap<String, std::sync::Arc<Medium>>> =
    Mutex::new(std::collections::BTreeMap::new());

impl Bad {
    fn open(config: &BusConfig, fault: Fault) -> Result<Box<dyn Bus>> {
        // The two adapters differ in the last letter.
        let channel = &config.channel[..config.channel.len() - 1];
        let mut virtual_ = BusConfig::virtual_(channel)
            .with_receive_own_messages(config.receive_own_messages || fault == Fault::Echoes);
        virtual_.fd = config.fd;
        let inner = virtual_.open()?;
        let medium = MEDIA
            .lock()
            .unwrap()
            .entry(channel.into())
            .or_default()
            .clone();
        if medium.opened.fetch_add(1, Ordering::Relaxed) > 3 && fault == Fault::OpensOnce {
            return Err(Error::new(ErrorKind::Initialization, "it is in use"));
        }
        let wrong = config.bitrate != Some(BITRATE);
        medium.disturbers.fetch_add(wrong.into(), Ordering::Relaxed);
        let mut info = inner
            .info()
            .clone()
            .with_bitrate(config.bitrate.unwrap_or(1));
        info.interface = "simulated".into();
        info.driver = Some("none".into());
        info.capabilities |=
            Capabilities::LISTEN_ONLY | Capabilities::CONFIGURE | Capabilities::ERROR_FRAMES;
        Ok(Box::new(Self {
            inner,
            wrong,
            info,
            fault,
            own: config.receive_own_messages,
            listening: false.into(),
            off: (fault == Fault::StaysOff && medium.was_off.load(Ordering::Relaxed)).into(),
            disturbed: medium,
            received: 0.into(),
            waiting: Mutex::default(),
            start: Timestamp::now(),
        }))
    }

    fn is_disturbed(&self) -> bool {
        self.wrong || self.disturbed.disturbers.load(Ordering::Relaxed) > 0
    }
}

impl Drop for Bad {
    fn drop(&mut self) {
        self.disturbed
            .disturbers
            .fetch_sub(self.wrong.into(), Ordering::Relaxed);
    }
}

impl Bus for Bad {
    fn info(&self) -> &BusInfo {
        &self.info
    }

    fn send(&self, frame: &Frame, timeout: Option<Duration>) -> Result<()> {
        if self.off.load(Ordering::Relaxed) {
            return Err(Error::new(ErrorKind::Operation, "bus-off"));
        }
        if self.is_disturbed() {
            if self.fault != Fault::HidesErrors {
                self.off.store(true, Ordering::Relaxed);
                self.disturbed.was_off.store(true, Ordering::Relaxed);
            }
            return Ok(());
        }
        if self.listening.load(Ordering::Relaxed) && self.fault != Fault::Talks {
            return Ok(());
        }
        self.inner.send(frame, timeout)
    }

    fn recv(&self, timeout: Option<Duration>) -> Result<Option<Message>> {
        if self.is_disturbed() {
            // Once the disturbance is over, it works again.
            let off = self.off.load(Ordering::Relaxed);
            let frame = ErrorFrame::new(ErrorClass::BUS_OFF).into();
            return Ok(off.then(|| Message::now(frame)));
        }
        if self.fault != Fault::StaysOff {
            self.off.store(false, Ordering::Relaxed);
        }
        if let Some(msg) = self.waiting.lock().unwrap().pop() {
            return Ok(Some(msg));
        }
        if self.fault == Fault::Noisy {
            std::thread::sleep(Duration::from_millis(1));
            let frame = canbus_io::parse_frame("7DF#0100")?;
            return Ok(Some(Message::now(frame)));
        }
        let Some(mut msg) = self.inner.recv(timeout)? else {
            return Ok(None);
        };
        let seventh = self.received.fetch_add(1, Ordering::Relaxed) % 7 == 6;
        match self.fault {
            Fault::Drops if seventh => return self.recv(timeout),
            Fault::Reorders if seventh => {
                if let Some(next) = self.inner.recv(Some(Duration::from_millis(5)))? {
                    self.waiting.lock().unwrap().push(msg);
                    msg = next;
                }
            }
            Fault::Repeats if seventh => self.waiting.lock().unwrap().push(msg.clone()),
            Fault::TurnsBack if seventh => {
                let nanos = msg.timestamp.as_nanos() - 50_000_000;
                msg.timestamp = Timestamp::from_nanos(nanos, TimestampSource::Hardware);
            }
            Fault::SlowClock => {
                let start = self.start.as_nanos();
                let nanos = start + (msg.timestamp.as_nanos() - start) / 2;
                msg.timestamp = Timestamp::from_nanos(nanos, TimestampSource::Hardware);
            }
            Fault::Shortens if msg.frame.len() == 8 => {
                let id = msg.frame.id().expect("data frames have one");
                msg.frame = canbus::DataFrame::new(id, &msg.frame.data()[..7])?.into();
            }
            Fault::ForgetsRemote => {
                if let Frame::Remote(_) = msg.frame {
                    let id = msg.frame.id().expect("remote frames have one");
                    msg.frame = canbus::DataFrame::new(id, &[])?.into();
                }
            }
            Fault::ForgetsBrs => {
                if let Frame::Fd(frame) = msg.frame {
                    msg.frame = frame.with_brs(false).into();
                }
            }
            Fault::Echoes if !self.own => msg.direction = Direction::Rx,
            Fault::MarksOwnWrong => msg.direction = Direction::Rx,
            _ => {}
        }
        Ok(Some(msg))
    }

    fn set_filters(&self, filters: &[Filter]) -> Result<()> {
        if self.fault == Fault::IgnoresFilters {
            return Ok(());
        }
        self.inner.set_filters(filters)
    }

    fn state(&self) -> Result<BusState> {
        Ok(if self.listening.load(Ordering::Relaxed) {
            BusState::ListenOnly
        } else {
            BusState::Active
        })
    }

    fn set_state(&self, state: BusState) -> Result<()> {
        self.listening
            .store(state == BusState::ListenOnly, Ordering::Relaxed);
        Ok(())
    }
}

/// Runs some checks on a bus with a fault, and returns the report.
fn report(fault: &str, only: &str) -> Value {
    static REGISTER: Once = Once::new();
    static NEXT: AtomicU32 = AtomicU32::new(0);
    REGISTER.call_once(|| {
        for (name, fault) in FAULTS {
            let fault = *fault;
            canbus::register(*name, move |config| Bad::open(config, fault)).unwrap();
        }
    });
    let number = NEXT.fetch_add(1, Ordering::Relaxed);
    let path = std::env::temp_dir().join(format!(
        "canbus-hwtest-{fault}-{number}-{}.json",
        std::process::id()
    ));
    let bus = |end| {
        format!("{fault}:hwtest-{number}-{end}@500k/2M")
            .parse()
            .unwrap()
    };
    let args = Args {
        first: bus('a'),
        second: bus('b'),
        report: Some(path.clone()),
        seconds: 0.5,
        disruptive: true,
        only: only.split_terminator(',').map(str::to_owned).collect(),
        bus_kwargs: Vec::new(),
    };
    let result = run(&args, &Env::new(io::sink()));
    let report: Value = serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
    std::fs::remove_file(&path).unwrap();
    let results = report["results"].as_array().unwrap();
    let failed = results.iter().any(|result| result["result"] == "failed");
    assert_eq!(result.is_err(), failed, "{report:#}");
    report
}

#[test]
fn good_adapters_pass_every_check() {
    let report = report("good", "");
    let results = report["results"].as_array().unwrap();
    assert_eq!(results.len(), 2 * CHECKS.len());
    for result in results {
        assert_eq!(result["result"], "passed", "{result}");
    }
    assert_eq!(report["passed"], true);
    let load = &results.iter().find(|r| r["check"] == "load_90").unwrap()["measured"];
    let percent = load["load_percent"].as_f64().unwrap();
    assert!((80.0..=100.0).contains(&percent), "{load}");
    // Nothing says on which computer.
    assert!(!report.to_string().contains("hwtest-"), "{report}");
}

#[test]
fn a_report_of_some_checks_is_none_of_the_adapter() {
    let report = report("good", "opening");
    assert_eq!(report["results"][0]["result"], "passed");
    assert_eq!(report["passed"], false);
}

/// Each check fails on a bus that is wrong in what it is about.
#[test]
fn every_check_notices_a_fault() {
    const NOTICES: &[(&str, &[&str])] = &[
        ("silence", &["noisy"]),
        ("opening", &["opens_once"]),
        (
            "classic_frames",
            &["drops", "reorders", "repeats", "shortens"],
        ),
        ("identifiers", &["drops", "reorders", "repeats"]),
        ("remote_frames", &["forgets_remote", "drops"]),
        ("fd_frames", &["forgets_brs", "drops", "reorders"]),
        ("load_50", &["drops", "reorders", "repeats", "shortens"]),
        ("load_90", &["drops", "reorders", "repeats", "shortens"]),
        ("timestamps", &["turns_back", "slow_clock"]),
        ("own_messages", &["echoes", "marks_own_wrong"]),
        ("listen_only", &["talks"]),
        ("filters", &["ignores_filters"]),
        ("periodic", &["drops", "repeats"]),
        ("bus_errors", &["hides_errors"]),
        ("bus_off", &["stays_off"]),
    ];
    assert!(
        NOTICES
            .iter()
            .map(|(name, _)| *name)
            .eq(CHECKS.iter().map(|c| c.name))
    );
    std::thread::scope(|scope| {
        for (check, faults) in NOTICES {
            for fault in *faults {
                scope.spawn(move || {
                    let report = report(fault, check);
                    let result = &report["results"][0];
                    assert_eq!(result["result"], "failed", "{check} on {fault}: {result}");
                    assert_ne!(result["reason"], "", "{check} on {fault}");
                });
            }
        }
    });
}

#[test]
fn a_bus_with_others_on_it_is_not_tested() {
    let report = report("noisy", "");
    let results = report["results"].as_array().unwrap();
    assert_eq!(results[0]["result"], "failed");
    assert!(
        results[2..]
            .iter()
            .all(|result| result["result"] == "skipped")
    );
}

/// They end, and don't collect frames without a limit.
#[test]
fn every_check_ends_on_a_bus_that_never_is_silent() {
    std::thread::scope(|scope| {
        for check in CHECKS {
            scope.spawn(|| report("noisy", check.name));
        }
    });
}

#[test]
fn one_adapter_is_not_enough() {
    let bus: BusConfig = "virtual:alone".parse().unwrap();
    let args = Args {
        first: bus.clone(),
        second: bus,
        report: None,
        seconds: 1.0,
        disruptive: false,
        only: Vec::new(),
        bus_kwargs: Vec::new(),
    };
    let error = run(&args, &Env::new(io::sink())).unwrap_err();
    assert_eq!(error.kind(), ErrorKind::InvalidInput);
}
