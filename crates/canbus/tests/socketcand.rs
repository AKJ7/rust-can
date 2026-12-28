//! The socketcand client, against a small server in this file on every system, and
//! against the real one on Linux.
#![cfg(feature = "socketcand")]

use std::collections::BTreeMap;
use std::io::{Read, Write};
use std::net::{Shutdown, TcpListener, TcpStream};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use canbus::conformance::Harness;
use canbus::socketcand::{SocketcandBus, SocketcandConfig};
use canbus::{
    Bus, BusConfig, DataFrame, ErrorClass, ErrorKind, FdConfig, Frame, RemoteFrame, id, open,
};

const SECOND: Option<Duration> = Some(Duration::from_secs(1));

/// Clients in raw mode, by number.
type Clients = Arc<Mutex<BTreeMap<usize, TcpStream>>>;

/// Speaks as much of the protocol as the client uses, as socketcand 0.6.1 does. Its one
/// CAN interface is `vcan0`.
struct Server {
    port: u16,
    clients: Clients,
    fd: bool,
}

impl Server {
    fn new(fd: bool) -> Self {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        let clients = Clients::default();
        thread::spawn({
            let clients = Arc::clone(&clients);
            move || {
                for (i, stream) in listener.incoming().enumerate() {
                    let clients = Arc::clone(&clients);
                    // It ends when the client disconnects, one way or another.
                    thread::spawn(move || serve(i, stream.unwrap(), &clients));
                }
            }
        });
        Self { port, clients, fd }
    }

    fn config(&self, channel: &str) -> BusConfig {
        BusConfig {
            fd: self.fd.then(FdConfig::default),
            ..BusConfig::new("socketcand", channel)
                .with_extra("host", "127.0.0.1")
                .with_extra("port", u32::from(self.port))
        }
    }

    /// Sends text to every client.
    fn say(&self, text: &str) {
        for mut client in self.clients.lock().unwrap().values() {
            client.write_all(text.as_bytes()).unwrap();
        }
    }
}

impl Harness for Server {
    fn open(&self, receive_own_messages: bool) -> Box<dyn Bus> {
        open(BusConfig {
            receive_own_messages,
            ..self.config("vcan0")
        })
        .unwrap()
    }
}

fn serve(number: usize, mut stream: TcpStream, clients: &Clients) -> Option<()> {
    stream.set_nodelay(true).ok()?;
    stream.write_all(b"< hi >").ok()?;
    let mut buffer = Vec::new();
    loop {
        let mut chunk = [0; 512];
        let n = stream.read(&mut chunk).ok().filter(|n| *n > 0);
        let Some(n) = n else {
            clients.lock().unwrap().remove(&number);
            return None;
        };
        buffer.extend_from_slice(&chunk[..n]);
        while let Some(end) = buffer.iter().position(|b| *b == b'>') {
            let element: Vec<u8> = buffer.drain(..=end).collect();
            let text = String::from_utf8(element).unwrap();
            let words: Vec<&str> = text.split_whitespace().collect();
            match words[1..words.len() - 1] {
                ["open", "vcan0"] => stream.write_all(b"< ok >").ok()?,
                ["open", _] => {
                    stream.shutdown(Shutdown::Both).ok()?;
                    return None;
                }
                ["rawmode"] => {
                    // Registered first: frames may follow the answer at once.
                    let mut clients = clients.lock().unwrap();
                    stream.write_all(b"< ok >").ok()?;
                    clients.insert(number, stream.try_clone().ok()?);
                }
                ["send", id, len, ref data @ ..] => {
                    assert_eq!(len.parse(), Ok(data.len()), "{text}");
                    relay(number, clients, &format!("frame {id}"), data);
                }
                ["fdsend", id, flags, len, ref data @ ..] => {
                    assert_eq!(len.parse(), Ok(data.len()), "{text}");
                    relay(number, clients, &format!("fdframe {id} {flags}"), data);
                }
                _ => stream.write_all(b"< error unknown command >").ok()?,
            }
        }
    }
}

fn relay(from: usize, clients: &Clients, start: &str, data: &[&str]) {
    // Held while sending, so that every client sees the same order.
    let clients = clients.lock().unwrap();
    let now = SystemTime::now().duration_since(UNIX_EPOCH).unwrap();
    let (secs, micros) = (now.as_secs(), now.subsec_micros());
    let data = data.concat().to_uppercase();
    let element = format!("< {start} {secs}.{micros:06} {data} >");
    for (_, mut client) in clients.iter().filter(|(n, _)| **n != from) {
        // One that is closing may not take it any more.
        let _ = client.write_all(element.as_bytes());
    }
}

mod classic {
    use super::*;

    canbus::conformance_tests!(Server::new(false));
}

mod fd {
    use super::*;

    canbus::conformance_tests!(Server::new(true));
}

#[test]
fn what_the_server_reports() {
    let server = Server::new(false);
    let bus = Harness::open(&server, false);
    server.say("< error unknown command >< error 040 5.000001 >< frame 00000001 6.5 >");
    let msg = bus.recv(SECOND).unwrap().unwrap();
    let Frame::Error(e) = msg.frame else {
        panic!("not an error frame: {msg:?}");
    };
    assert_eq!(e.class, ErrorClass::BUS_OFF);
    assert_eq!(msg.timestamp.as_nanos(), 5_000_001_000);
    assert_eq!(msg.channel.unwrap().to_string(), "vcan0");
    let msg = bus.recv(SECOND).unwrap().unwrap();
    let empty = DataFrame::new(id::extended(1).unwrap(), &[]).unwrap();
    assert_eq!(msg.frame, empty.into());
}

#[test]
fn remote_frames_are_refused() {
    let server = Server::new(false);
    let bus = Harness::open(&server, false);
    let remote = RemoteFrame::new(id::standard(1).unwrap(), 1).unwrap();
    let err = bus.send(&remote.into(), SECOND).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Unsupported);
}

#[test]
fn a_lost_connection_closes_the_bus() {
    let server = Server::new(false);
    let bus = Harness::open(&server, false);
    server.say("< frame 001 1.0 01 >");
    for client in server.clients.lock().unwrap().values() {
        client.shutdown(Shutdown::Both).unwrap();
    }
    // What arrived before is still delivered.
    assert!(bus.recv(SECOND).unwrap().is_some());
    for _ in 0..2 {
        assert_eq!(bus.recv(None).unwrap_err().kind(), ErrorKind::Closed);
    }
    let frame = DataFrame::new(id::standard(1).unwrap(), &[]).unwrap();
    let err = bus.send(&frame.into(), SECOND).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Closed);
}

#[test]
fn failures_to_open() {
    let server = Server::new(false);
    let kind = |config: BusConfig| open(config).err().unwrap().kind();

    let err = open(server.config("can7")).err().unwrap();
    assert_eq!(err.kind(), ErrorKind::Initialization);
    assert!(err.message().contains("does it offer can7"), "{err}");

    assert_eq!(kind(server.config("")), ErrorKind::InvalidInput);
    assert_eq!(kind(server.config("a >< b")), ErrorKind::InvalidInput);
    let no_host = BusConfig::new("socketcand", "vcan0");
    assert_eq!(kind(no_host), ErrorKind::InvalidInput);

    // A port that was free a moment ago.
    let port = TcpListener::bind("127.0.0.1:0")
        .and_then(|l| l.local_addr())
        .unwrap()
        .port();
    let mut config = SocketcandConfig::new("127.0.0.1", "vcan0");
    config.port = port;
    let start = Instant::now();
    let err = SocketcandBus::open(&config).unwrap_err();
    assert_eq!(err.kind(), ErrorKind::Initialization);
    assert!(start.elapsed() < Duration::from_secs(5));
}

/// The real socketcand on `vcan`. Runs if `CANBUS_TEST_SOCKETCAND` is the path of its
/// program, along with `CANBUS_TEST_VCAN`; see `tools/test-vcan.sh`.
#[cfg(target_os = "linux")]
mod real {
    use std::env;
    use std::process::{Child, Command, Stdio};
    use std::sync::atomic::{AtomicU32, Ordering};

    use canbus::{FdFrame, id};
    use socketcan::{CanInterface, Socket as _, nl::Mtu};

    use super::*;

    struct Daemon {
        process: Child,
        interface: Option<CanInterface>,
        name: String,
        port: u16,
    }

    impl Daemon {
        /// `None` if these tests are off.
        fn new() -> Option<Self> {
            static NEXT: AtomicU32 = AtomicU32::new(0);
            let Some(program) = env::var_os("CANBUS_TEST_SOCKETCAND") else {
                eprintln!("skipped: run tools/test-vcan.sh with socketcand installed");
                return None;
            };
            let number = NEXT.fetch_add(1, Ordering::Relaxed);
            let name = format!("cd{}x{number}", std::process::id());
            let interface = CanInterface::create_vcan(&name, None).unwrap();
            interface.set_mtu(Mtu::Fd).unwrap();
            interface.bring_up().unwrap();
            let port = TcpListener::bind("127.0.0.1:0")
                .and_then(|l| l.local_addr())
                .unwrap()
                .port();
            let process = Command::new(program)
                .args(["-n", "-l", "lo", "-e", "1FFFFFFF", "-i", &name, "-p"])
                .arg(port.to_string())
                .stdout(Stdio::null())
                .spawn()
                .expect("can't start socketcand");
            let deadline = Instant::now() + Duration::from_secs(5);
            while TcpStream::connect(("127.0.0.1", port)).is_err() {
                assert!(Instant::now() < deadline, "socketcand does not listen");
                thread::sleep(Duration::from_millis(10));
            }
            Some(Self {
                process,
                interface: Some(interface),
                name,
                port,
            })
        }
    }

    impl Drop for Daemon {
        fn drop(&mut self) {
            let _ = self.process.kill();
            let _ = self.process.wait();
            if let Some(interface) = self.interface.take() {
                let _ = interface.delete();
            }
        }
    }

    impl Harness for Daemon {
        fn open(&self, _receive_own_messages: bool) -> Box<dyn Bus> {
            let mut config = SocketcandConfig::new("127.0.0.1", &self.name);
            config.port = self.port;
            config.fd = true;
            let bus = SocketcandBus::open(&config).unwrap();
            // It answers before its CAN socket is open.
            thread::sleep(Duration::from_millis(50));
            Box::new(bus)
        }
    }

    macro_rules! daemon {
        () => {
            match Daemon::new() {
                Some(daemon) => daemon,
                None => return,
            }
        };
    }

    canbus::conformance_tests!(daemon!());

    #[test]
    fn talks_to_socketcan() {
        let daemon = daemon!();
        let remote = Harness::open(&daemon, false);
        let local = open(BusConfig::new("socketcan", &daemon.name)).unwrap();
        let frame = FdFrame::new(id::extended(0x42).unwrap(), &[1; 20])
            .unwrap()
            .with_brs(true)
            .into();
        remote.send(&frame, SECOND).unwrap();
        assert_eq!(local.recv(SECOND).unwrap().unwrap().frame, frame);
        local.send(&frame, SECOND).unwrap();
        assert_eq!(remote.recv(SECOND).unwrap().unwrap().frame, frame);

        // An error message, which the server passes on without its data.
        let socket = socketcan::CanSocket::open(&daemon.name).unwrap();
        let mut bytes = [0u8; 16];
        bytes[..4].copy_from_slice(&0x2000_0040u32.to_ne_bytes());
        bytes[4] = 8;
        socket.as_raw_socket().send(&bytes).unwrap();
        let Frame::Error(e) = remote.recv(SECOND).unwrap().unwrap().frame else {
            panic!("not an error frame");
        };
        assert_eq!(e.class, ErrorClass::BUS_OFF);
    }
}
