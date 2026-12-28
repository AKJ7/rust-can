use std::sync::atomic::{AtomicU32, Ordering};

use super::*;

fn add(name: &'static str, detector: impl Fn() -> Result<Vec<Detected>> + Send + Sync + 'static) {
    crate::register(name, |_| Err(Error::new(ErrorKind::Initialization, "no"))).unwrap();
    register_detector(name, move |_| detector()).unwrap();
}

fn run(names: &[&str], timeout: u64) -> Vec<(Outcome, Option<String>)> {
    let options = DetectOptions::default()
        .with_interfaces(names.iter().copied())
        .with_timeout(Duration::from_millis(timeout));
    let report = detect(&options);
    let found: Vec<&str> = report
        .backends
        .iter()
        .map(|b| b.interface.as_str())
        .collect();
    assert_eq!(found, names);
    let outcomes = report.backends.into_iter();
    outcomes
        .map(|b| (b.outcome, b.failed_with_others))
        .collect()
}

fn error(kind: ErrorKind) -> Result<Vec<Detected>> {
    Err(Error::new(kind, "why"))
}

#[test]
fn every_outcome() {
    let channel = || {
        Detected::new(
            BusConfig::new("detect-1", "7").with_extra("serial", 3),
            "it",
        )
    };
    add("detect-1", move || Ok(vec![channel().with_hint("careful")]));
    add("detect-2", || Ok(Vec::new()));
    add("detect-3", || error(ErrorKind::Unavailable));
    add("detect-4", || error(ErrorKind::Unsupported));
    add("detect-5", || error(ErrorKind::Operation));
    add("detect-6", || panic!("oh no"));
    add("detect-7", || {
        thread::sleep(Duration::from_secs(20));
        Ok(Vec::new())
    });
    crate::register("detect-8", |_| Err(Error::new(ErrorKind::Closed, ""))).unwrap();
    let names = [
        "detect-1",
        "detect-2",
        "detect-3",
        "detect-4",
        "detect-5",
        "detect-6",
        "detect-7",
        "detect-8",
        "detect-none",
    ];
    let start = Instant::now();
    let outcomes = run(&names, 300);
    assert!(start.elapsed() < Duration::from_secs(3));
    let outcomes: Vec<Outcome> = outcomes.into_iter().map(|(outcome, _)| outcome).collect();
    assert_eq!(
        outcomes[0],
        Outcome::Found(vec![channel().with_hint("careful")])
    );
    assert_eq!(outcomes[1], Outcome::Nothing);
    assert_eq!(outcomes[2], Outcome::Unavailable("why".into()));
    assert_eq!(outcomes[3], Outcome::Unsupported);
    assert_eq!(outcomes[4], Outcome::Failed("why".into()));
    assert_eq!(outcomes[5], Outcome::Failed("it panicked: oh no".into()));
    assert_eq!(outcomes[6], Outcome::TimedOut);
    assert_eq!(outcomes[7], Outcome::Unsupported);
    assert!(matches!(&outcomes[8], Outcome::Unavailable(why) if why.contains("unknown interface")));

    for outcome in outcomes {
        let json = Json::Object(outcome_to_json(&outcome));
        assert_eq!(outcome_from_json(&json), Some(outcome));
    }
}

#[test]
fn some_only_work_alone() {
    static BUSY: AtomicU32 = AtomicU32::new(0);

    fn lonely() -> Result<Vec<Detected>> {
        BUSY.fetch_add(1, Ordering::SeqCst);
        thread::sleep(Duration::from_millis(100));
        let alone = BUSY.load(Ordering::SeqCst) == 1;
        thread::sleep(Duration::from_millis(100));
        BUSY.fetch_sub(1, Ordering::SeqCst);
        if alone {
            Ok(vec![Detected::new(BusConfig::new("x", ""), "")])
        } else {
            error(ErrorKind::Operation)
        }
    }
    add("lonely-1", lonely);
    add("lonely-2", lonely);
    for (outcome, before) in run(&["lonely-1", "lonely-2"], 5_000) {
        assert_eq!(outcome.channels().len(), 1);
        assert_eq!(before.as_deref(), Some("why"));
    }
}

#[test]
fn only_registered_backends_get_a_detector() {
    let nothing = |_: &DetectOptions| Ok(Vec::new());
    for name in ["no-such-backend", "virtual", "elm327"] {
        let error = register_detector(name, nothing).unwrap_err();
        assert_eq!(error.kind(), ErrorKind::InvalidInput);
    }
    add("detector-twice", || Ok(Vec::new()));
    assert!(register_detector("detector-twice", nothing).is_err());
}

#[test]
fn everything_is_checked() {
    let checks = check(None);
    for name in registry::FEATURES {
        assert!(checks.iter().any(|c| c.interface == *name), "{name}");
    }
}

/// As Linux has them, with names that Windows doesn't allow.
#[cfg(unix)]
#[test]
fn network_interfaces_are_found() {
    use std::os::unix::fs::symlink;

    let root = std::env::temp_dir().join(format!("canbus-detect-{}", std::process::id()));
    let file = |path: &str, text: &str| {
        let path = root.join(path);
        fs::create_dir_all(path.parent().unwrap()).unwrap();
        fs::write(path, text).unwrap();
    };
    file("net/eth0/type", "1\n");
    file("net/vcan0/type", "280\n");
    file("net/can0/type", "280\n");
    file("usb/1-2/product", "candleLight\n");
    file("usb/1-2/1-2:1.0/dummy", "");
    file("drivers/gs_usb/dummy", "");
    symlink(root.join("usb/1-2/1-2:1.0"), root.join("net/can0/device")).unwrap();
    let driver = root.join("usb/1-2/1-2:1.0/driver");
    symlink(root.join("drivers/gs_usb"), driver).unwrap();
    let found = network_interfaces_in(&root.join("net"));
    fs::remove_dir_all(&root).unwrap();
    let names: Vec<&str> = found.iter().map(|i| i.name.as_str()).collect();
    assert_eq!(names, ["can0", "vcan0"]);
    assert_eq!(
        (&*found[0].driver, &*found[0].product),
        ("gs_usb", "candleLight")
    );
    assert_eq!((&*found[1].driver, &*found[1].product), ("", ""));
}

#[test]
fn tokens_are_not_in_reports() {
    let config = BusConfig::new("canexplorer_remote", "pi/a").with_extra("token", "hunter2");
    let outcome = Outcome::Found(vec![Detected::new(config, "")]);
    let json = Json::Object(outcome_to_json(&outcome)).to_string();
    assert!(!json.contains("hunter2"), "{json}");
}
