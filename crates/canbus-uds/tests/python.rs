//! Against `udsoncan`, and the simulated control unit of `CANExplorer`.
//!
//! The tests run if `CANBUS_TEST_PYTHON` is a Python that has udsoncan. The one with `CANExplorer`
//! runs if `CANEXPLORER_SOURCE` is its folder, with a `.venv` that has what it needs.

use std::collections::BTreeMap;
use std::env;
use std::ffi::OsString;
use std::io::{BufRead as _, BufReader, Write as _};
use std::path::PathBuf;
use std::process::{Child, ChildStdin, Command, Stdio};
use std::sync::mpsc::{self, Receiver, RecvTimeoutError};
use std::time::Duration;

use canbus::{Error, ErrorKind};
use canbus_uds::{
    AuthenticationRequest, Client, CommunicationControl, CommunicationType, DataItem, DataPart,
    Definition, Dtc, DtcCode, DtcQuery, DtcReport, Event, EventRequest, FileRequest, FileUpload,
    Flash, Image, LinkControl, MemoryArea, Nrc, PeriodicRate, Proof, Request, Reset, Response,
    Result, RoutineControl, Server, Service, Session, StatusMask, Transport, snapshots,
};

/// A Python script that messages go to and come from, as lines.
struct Script {
    child: Child,
    input: ChildStdin,
    lines: Receiver<String>,
}

impl Script {
    /// With the Python for tests, if there is one.
    fn start(name: &str) -> Option<Self> {
        let Some(python) = env::var_os("CANBUS_TEST_PYTHON") else {
            eprintln!("skipped: CANBUS_TEST_PYTHON is not set");
            return None;
        };
        Some(Self::run(python, name, None))
    }

    fn run(python: OsString, name: &str, argument: Option<OsString>) -> Self {
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("tests/python")
            .join(name);
        let mut child = Command::new(python)
            .arg(path)
            .args(argument)
            .env("PYTHONDONTWRITEBYTECODE", "1")
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .unwrap();
        let input = child.stdin.take().unwrap();
        let output = BufReader::new(child.stdout.take().unwrap());
        let (sender, lines) = mpsc::channel();
        std::thread::spawn(move || {
            for line in output.lines().map_while(std::result::Result::ok) {
                if sender.send(line).is_err() {
                    return;
                }
            }
        });
        Self {
            child,
            input,
            lines,
        }
    }
}

impl Drop for Script {
    fn drop(&mut self) {
        // It may have ended already.
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

fn from_hex(line: &str) -> Vec<u8> {
    let digits = line.as_bytes().chunks(2);
    digits
        .map(|d| u8::from_str_radix(std::str::from_utf8(d).unwrap(), 16).unwrap())
        .collect()
}

fn closed() -> Error {
    Error::new(ErrorKind::Closed, "the script ended")
}

impl Transport for Script {
    fn send(&mut self, message: &[u8]) -> Result<()> {
        let digits: Vec<_> = message.iter().map(|byte| format!("{byte:02x}")).collect();
        let digits = digits.concat();
        writeln!(self.input, "{digits}").map_err(|_| closed())?;
        Ok(())
    }

    fn recv(&mut self, timeout: Option<Duration>) -> Result<Option<Vec<u8>>> {
        let timeout = timeout.unwrap_or(Duration::from_secs(60));
        match self.lines.recv_timeout(timeout) {
            Ok(line) => Ok(Some(from_hex(&line))),
            Err(RecvTimeoutError::Timeout) => Ok(None),
            Err(RecvTimeoutError::Disconnected) => Err(closed().into()),
        }
    }
}

fn code(raw: u32) -> DtcCode {
    DtcCode::new(raw).unwrap()
}

/// Leaves the child to the test, so that it sees how it ended.
struct Pipes(Script);

impl Transport for Pipes {
    fn send(&mut self, message: &[u8]) -> Result<()> {
        self.0.send(message)
    }

    fn recv(&mut self, timeout: Option<Duration>) -> Result<Option<Vec<u8>>> {
        let received = self.0.recv(timeout);
        if received.is_err() {
            let status = self.0.child.wait().unwrap();
            RESULT.lock().unwrap().replace(status.success());
        }
        received
    }
}

static RESULT: std::sync::Mutex<Option<bool>> = std::sync::Mutex::new(None);

#[test]
fn udsoncan_uses_the_server() {
    let Some(script) = Script::start("udsoncan_client.py") else {
        return;
    };
    let first = code(0x0A_9B17);
    let server = Server::new()
        .with_data(0xF190, DataItem::new(*b"WVWZZZ1JZXW000001"))
        .with_data(0x0100, DataItem::new([1, 2]).with_level(1))
        .with_security([0x12, 0x34], |_, seed| seed.iter().map(|b| !b).collect())
        .with_authentication(|certificate, challenge, proof| {
            proof == [certificate, challenge].concat()
        })
        .with_dtc(
            Dtc::new(first)
                .with_status(StatusMask::CONFIRMED | StatusMask::FAILED_SINCE_CLEAR)
                .with_severity(0x40)
                .with_fault_counter(5),
        )
        .with_dtc(Dtc::new(code(0xC1_0000)).with_status(StatusMask::PENDING))
        .with_snapshot(first, 1, [(0x0100, vec![8, 9])])
        .with_extended_data(first, 2, [0xAB])
        .with_routine(0x0201, |_, data| Ok([&[1], data].concat()))
        .with_routine(0x0202, |_, _| Ok(vec![]))
        .with_delay(Service::ROUTINE_CONTROL, Duration::from_millis(200))
        .with_memory(0x1000, vec![0; 0x100]);
    let _server = server.start(Pipes(script)).unwrap();
    for _ in 0..600 {
        if let Some(success) = *RESULT.lock().unwrap() {
            assert!(success, "the script failed, see above");
            return;
        }
        std::thread::sleep(Duration::from_millis(100));
    }
    panic!("the script didn't end");
}

#[test]
#[allow(clippy::too_many_lines)] // a list
fn requests_are_those_of_udsoncan() {
    let Some(script) = Script::start("udsoncan_requests.py") else {
        return;
    };
    let one = code(0x12_3456);
    let status = StatusMask::from_bits_retain(0x28);
    let area = MemoryArea::new(0x1234, 0x100).with_lengths(2, 2);
    let mut algorithm = [0; 16];
    (0..16).for_each(|n| algorithm[usize::from(n)] = n);
    let part = |id, position, size| DataPart { id, position, size };
    let file = |format| FileUpload::new("/a/b", 0x1234).with_format(format, 0x0123);
    let auth = |request| Request::Authentication(request);
    let requests = [
        ("session", Request::SessionControl(Session::EXTENDED)),
        (
            "reset",
            Request::EcuReset(Reset::ENABLE_RAPID_POWER_SHUTDOWN),
        ),
        (
            "clear",
            Request::ClearDtcs {
                group: one,
                memory: None,
            },
        ),
        (
            "clear-memory",
            Request::ClearDtcs {
                group: one,
                memory: Some(1),
            },
        ),
        ("dtc-status", Request::ReadDtcs(DtcQuery::ByStatus(status))),
        (
            "dtc-snapshot",
            Request::ReadDtcs(DtcQuery::Snapshot {
                code: one,
                record: 0xFF,
            }),
        ),
        (
            "dtc-extended",
            Request::ReadDtcs(DtcQuery::ExtendedData {
                code: one,
                record: 2,
            }),
        ),
        (
            "dtc-severity",
            Request::ReadDtcs(DtcQuery::BySeverity {
                severity: 0x40,
                status,
            }),
        ),
        ("dtc-one", Request::ReadDtcs(DtcQuery::Severity(one))),
        (
            "dtc-memory",
            Request::ReadDtcs(DtcQuery::InMemory { status, memory: 3 }),
        ),
        (
            "dtc-memory-snapshot",
            Request::ReadDtcs(DtcQuery::SnapshotInMemory {
                code: one,
                record: 1,
                memory: 3,
            }),
        ),
        ("read-memory", Request::ReadMemory(area)),
        (
            "write-memory",
            Request::WriteMemory {
                area,
                data: vec![0; 0x100],
            },
        ),
        (
            "seed",
            Request::SecurityAccess {
                level: 3,
                data: vec![],
            },
        ),
        (
            "key",
            Request::SecurityAccess {
                level: 4,
                data: vec![1, 2],
            },
        ),
        (
            "communication",
            Request::CommunicationControl {
                control: CommunicationControl::DISABLE,
                kind: CommunicationType::BOTH,
                node: None,
            },
        ),
        (
            "communication-node",
            Request::CommunicationControl {
                control: CommunicationControl::DISABLE_SENDING_OF_NODE,
                kind: CommunicationType::BOTH,
                node: Some(0x0102),
            },
        ),
        (
            "auth-certificate",
            auth(AuthenticationRequest::VerifyCertificate {
                configuration: 0,
                certificate: b"abc".to_vec(),
                challenge: vec![],
            }),
        ),
        (
            "auth-both",
            auth(AuthenticationRequest::VerifyCertificateBoth {
                configuration: 1,
                certificate: b"abc".to_vec(),
                challenge: b"de".to_vec(),
            }),
        ),
        (
            "auth-prove",
            auth(AuthenticationRequest::ProveOwnership {
                proof: b"abc".to_vec(),
                ephemeral_key: vec![],
            }),
        ),
        (
            "auth-transmit",
            auth(AuthenticationRequest::TransmitCertificate {
                id: 0x0102,
                certificate: b"abc".to_vec(),
            }),
        ),
        (
            "auth-challenge",
            auth(AuthenticationRequest::RequestChallenge {
                configuration: 0,
                algorithm,
            }),
        ),
        (
            "auth-answer",
            auth(AuthenticationRequest::AnswerChallengeBoth(Proof {
                algorithm,
                proof: b"abc".to_vec(),
                challenge: b"de".to_vec(),
                additional: b"f".to_vec(),
            })),
        ),
        (
            "define",
            Request::DefineData(Definition::Data {
                id: 0xF301,
                parts: vec![part(0x1234, 1, 2), part(0x5678, 3, 4)],
            }),
        ),
        (
            "define-clear",
            Request::DefineData(Definition::Clear { id: Some(0xF301) }),
        ),
        (
            "routine",
            Request::RoutineControl {
                control: RoutineControl::START,
                id: 0x0203,
                data: vec![4],
            },
        ),
        ("download", Request::RequestDownload { format: 0x12, area }),
        ("upload", Request::RequestUpload { format: 0, area }),
        (
            "transfer",
            Request::TransferData {
                counter: 5,
                data: vec![1, 2],
            },
        ),
        ("exit", Request::TransferExit(vec![1])),
        (
            "file-add",
            Request::FileTransfer(FileRequest::Add(file(0x12))),
        ),
        (
            "file-delete",
            Request::FileTransfer(FileRequest::Delete {
                path: "/a/b".into(),
            }),
        ),
        (
            "file-read",
            Request::FileTransfer(FileRequest::Read {
                path: "/a/b".into(),
                format: 0,
            }),
        ),
        (
            "file-directory",
            Request::FileTransfer(FileRequest::ReadDirectory { path: "/a".into() }),
        ),
        (
            "file-resume",
            Request::FileTransfer(FileRequest::Resume(file(0))),
        ),
        ("tester-present", Request::TesterPresent),
        (
            "dtc-setting",
            Request::ControlDtcSetting {
                setting: 2,
                data: vec![1],
            },
        ),
        (
            "link-fixed",
            Request::LinkControl(LinkControl::VerifyFixed(0x12)),
        ),
        ("link", Request::LinkControl(LinkControl::Verify(150_000))),
    ];
    let mut theirs = BTreeMap::new();
    while let Ok(line) = script.lines.recv_timeout(Duration::from_secs(30)) {
        let (name, digits) = line.split_once(' ').unwrap();
        theirs.insert(name.to_string(), from_hex(digits));
    }
    let count = requests.len();
    for (name, request) in requests {
        let bytes = theirs
            .remove(name)
            .unwrap_or_else(|| panic!("there is no {name}"));
        assert_eq!(request.encode().unwrap(), bytes, "{name}");
        assert_eq!(Request::decode(&bytes).unwrap().0, request, "{name}");
    }
    assert!(theirs.is_empty(), "{theirs:?} after {count}");
}

#[test]
#[allow(clippy::too_many_lines)] // one service after the other
fn the_client_uses_the_control_unit_of_canexplorer() {
    let Some(folder) = env::var_os("CANEXPLORER_SOURCE") else {
        eprintln!("skipped: CANEXPLORER_SOURCE is not set");
        return;
    };
    let python = PathBuf::from(&folder)
        .join(".venv/bin/python")
        .into_os_string();
    let script = Script::run(python, "canexplorer_server.py", Some(folder));
    let ready = script.lines.recv_timeout(Duration::from_secs(60));
    assert_eq!(ready.as_deref(), Ok("ready"));
    let client = Client::new(script);
    let refused =
        |result: Result<Vec<u8>>, code| assert_eq!(result.unwrap_err().code(), Some(code));

    assert_eq!(client.read_data(0xF190).unwrap(), b"WDB1234567890ABCD");
    refused(client.read_data(1), Nrc::OUT_OF_RANGE);
    client.session(Session::EXTENDED).unwrap();
    client.keep_alive(Duration::from_millis(500)).unwrap();
    client
        .security_access(1, |seed| Ok(seed.iter().map(|byte| byte ^ 0xFF).collect()))
        .unwrap();
    client.write_data(0x0101, [0x5A]).unwrap();
    assert_eq!(client.read_data(0x0101).unwrap(), [0x5A]);
    assert_eq!(client.read_scaling(0x0100).unwrap(), [0x02, 0xA1, 0x20]);
    // After "response pending".
    assert_eq!(client.start_routine(0x0203, []).unwrap(), [0]);

    let dtcs = client.read_dtcs(StatusMask::CONFIRMED).unwrap();
    assert_eq!(dtcs.len(), 2);
    let queries = [
        DtcQuery::CountByStatus(StatusMask::all()),
        DtcQuery::Snapshots,
        DtcQuery::Supported,
        DtcQuery::FaultCounters,
        DtcQuery::InMemory {
            status: StatusMask::all(),
            memory: 1,
        },
        DtcQuery::WwhObd {
            group: 0x33,
            status: StatusMask::all(),
            severity: 0xFF,
        },
        DtcQuery::WwhObdPermanent { group: 0x33 },
        DtcQuery::ExtendedData {
            code: code(0x01_2345),
            record: 0xFF,
        },
    ];
    for query in queries {
        let report = client.query_dtcs(query.clone()).unwrap();
        assert_eq!(report.report(), query.report());
        match report {
            DtcReport::List { dtcs, .. } => assert!(!dtcs.is_empty(), "{query:?}"),
            DtcReport::Count { count, .. } => assert_eq!(count, 2),
            DtcReport::Details { records, .. } => assert_eq!(records, [1, 3, 2, 0x10, 0x20]),
            other => panic!("{other:?}"),
        }
    }
    let query = DtcQuery::Snapshot {
        code: code(0x01_2345),
        record: 0xFF,
    };
    let DtcReport::Details { records, .. } = client.query_dtcs(query).unwrap() else {
        panic!("these are details");
    };
    let split = snapshots(&records, |id| Some(if id == 0x0100 { 2 } else { 1 })).unwrap();
    assert_eq!((split.len(), &split[0].values[1].1[..]), (2, &[0x5A][..]));

    client.control_dtc_setting(false).unwrap();
    let kind = CommunicationType::NORMAL;
    client
        .control_communication(CommunicationControl::DISABLE, kind)
        .unwrap();
    client
        .define_data(
            0xF201,
            [DataPart {
                id: 0x0100,
                position: 2,
                size: 1,
            }],
        )
        .unwrap();
    assert_eq!(client.read_data(0xF201).unwrap(), [0xB8]);
    client.read_periodic(PeriodicRate::SLOW, [1]).unwrap();
    client.stop_periodic([]).unwrap();
    client.clear_definition(None).unwrap();
    client.verify_bitrate(500_000).unwrap();

    let event = EventRequest::new(Event::OnChange(0x0101)).with_response([0x22, 1, 1]);
    client.control_events(event).unwrap();
    client
        .control_events(EventRequest::new(Event::Start))
        .unwrap();
    client.write_data(0x0101, [0x5B]).unwrap();
    let message = client.listen(Duration::from_secs(5)).unwrap();
    assert!(
        matches!(message, Some(Response::ReadData(_))),
        "{message:?}"
    );
    client
        .control_events(EventRequest::new(Event::Clear))
        .unwrap();

    assert_eq!(
        client.read_file("/logs/trip.txt", |_| {}).unwrap(),
        b"trip 1\n"
    );
    let data: Vec<u8> = (0..=255).collect();
    client.write_file("/logs/b", &data, false, |_| {}).unwrap();
    assert_eq!(client.read_file("/logs/b", |_| {}).unwrap(), data);
    assert_eq!(
        client.read_directory("/logs").unwrap(),
        b"/logs/b\n/logs/trip.txt"
    );
    client.delete_file("/logs/b").unwrap();

    let image = Image::new([(0x0800_0000, vec![1; 1000]), (0x0801_0000, vec![2; 5])]).unwrap();
    let mut flash = Flash::new().with_check(0xFF01);
    assert_eq!(flash.run(&client, &image, |_| {}).unwrap(), [0]);
    let area = MemoryArea::new(0x0800_0000, 4);
    // It has no ReadMemoryByAddress.
    refused(client.read_memory(area), Nrc::SERVICE_NOT_SUPPORTED);
    client.clear_dtcs(DtcCode::ALL).unwrap();
    assert!(client.read_dtcs(StatusMask::all()).unwrap().is_empty());
}
