//! The client of can-servers, against a small server in this file, and against
//! `CANExplorer`'s own.
#![cfg(feature = "canexplorer_remote")]
// The type is tungstenite's.
#![allow(clippy::result_large_err)]

use std::env;
use std::io::{BufRead as _, BufReader};
use std::process::{Command, Stdio};
use std::sync::{Arc, Mutex, mpsc};
use std::thread;
use std::time::{Duration, Instant};

use canbus::conformance::Harness;
use canbus::detect::{DetectOptions, Outcome, detect};
use canbus::{
    Bus, BusConfig, BusState, DataFrame, Direction, ErrorKind, FdConfig, FdFrame, Frame, id, open,
};
use futures_util::{SinkExt as _, StreamExt as _};
use serde_json::{Value, json};
use tokio::io::{AsyncReadExt as _, AsyncWriteExt as _};
use tokio::net::{TcpListener, TcpStream};
use tokio::sync::mpsc::{UnboundedSender, unbounded_channel};
use tokio_tungstenite::accept_hdr_async;
use tokio_tungstenite::tungstenite::Message;
use tokio_tungstenite::tungstenite::handshake::server::{ErrorResponse, Request, Response};

const LONG: Option<Duration> = Some(Duration::from_secs(2));
const TOKEN: &str = "s&cret";

/// An open connection: its bus, whether it wants its own messages, and what to send to it.
struct Client {
    bus: String,
    own: bool,
    to: UnboundedSender<Message>,
}

/// Its buses are `classic`, `fd`, and some that misbehave.
struct Server {
    port: u16,
    clients: Arc<Mutex<Vec<Arc<Client>>>>,
    bus: &'static str,
}

impl Server {
    fn new(bus: &'static str) -> Self {
        let clients = Arc::<Mutex<Vec<Arc<Client>>>>::default();
        let (port, started) = mpsc::channel();
        thread::spawn({
            let clients = Arc::clone(&clients);
            move || {
                let runtime = tokio::runtime::Builder::new_current_thread()
                    .enable_all()
                    .build()
                    .unwrap();
                runtime.block_on(async {
                    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
                    port.send(listener.local_addr().unwrap().port()).unwrap();
                    loop {
                        let (stream, _) = listener.accept().await.unwrap();
                        tokio::spawn(serve(stream, Arc::clone(&clients)));
                    }
                });
            }
        });
        let port = started.recv().unwrap();
        Self { port, clients, bus }
    }

    fn config(&self, bus: &str) -> BusConfig {
        let channel = format!("127.0.0.1:{}/{bus}", self.port);
        BusConfig::new("canexplorer_remote", channel).with_extra("token", TOKEN)
    }

    /// Sends something to every client.
    fn say(&self, message: &Message) {
        for client in &*self.clients.lock().unwrap() {
            let _ = client.to.send(message.clone());
        }
    }
}

async fn serve(mut stream: TcpStream, clients: Arc<Mutex<Vec<Arc<Client>>>>) {
    let mut start = [0; 11];
    while stream.peek(&mut start).await.unwrap() < start.len() {
        tokio::task::yield_now().await;
    }
    if &start == b"GET /buses?" || &start == b"GET /buses " {
        let mut request = vec![0; 1000];
        let len = stream.read(&mut request).await.unwrap();
        let allowed = String::from_utf8_lossy(&request[..len]).contains("token=s%26cret ");
        let buses = json!([{"bus": "classic", "description": "a bus"}, {"bus": "my bus"}]);
        let answer = if allowed {
            format!("HTTP/1.0 200 OK\r\n\r\n{buses}")
        } else {
            "HTTP/1.0 401 Unauthorized\r\n\r\n".to_owned()
        };
        stream.write_all(answer.as_bytes()).await.unwrap();
        return;
    }
    let (mut name, mut own) = (String::new(), false);
    let check = |request: &Request, response: Response| {
        let refuse = |status: u16| {
            let mut response = ErrorResponse::new(None);
            *response.status_mut() = status.try_into().unwrap();
            Err(response)
        };
        let token = request.headers().get("authorization");
        if token.is_none_or(|t| t.as_bytes() != format!("Bearer {TOKEN}").as_bytes()) {
            return refuse(401);
        }
        request
            .uri()
            .path()
            .trim_start_matches("/bus/")
            .clone_into(&mut name);
        let query = request.uri().query().unwrap_or_default();
        assert!(query.contains("protocol=1"));
        own = query.contains("own=1");
        match name.as_str() {
            "missing" => refuse(404),
            "newer" => refuse(426),
            _ => Ok(response),
        }
    };
    let Ok(mut socket) = accept_hdr_async(stream, check).await else {
        return;
    };
    let info = json!({
        "type": "info", "protocol": if name == "other" { 2 } else { 1 }, "state": "active",
        "bus": name, "description": "virtual:x @ 500000 bit/s", "bitrate": 500_000,
        "fd": name == "fd", "data_bitrate": if name == "fd" { json!(2_000_000) } else { Value::Null },
    });
    match name.as_str() {
        "silent" => return tokio::time::sleep(Duration::from_secs(60)).await,
        "broken" => {
            let error = json!({"type": "error", "message": "Could not open x"}).to_string();
            socket.send(Message::text(error)).await.unwrap();
            return;
        }
        _ => socket.send(Message::text(info.to_string())).await.unwrap(),
    }
    let (to, mut outgoing) = unbounded_channel();
    let this = Arc::new(Client { bus: name, own, to });
    clients.lock().unwrap().push(Arc::clone(&this));
    let (mut output, mut input) = socket.split();
    loop {
        tokio::select! {
            message = outgoing.recv() => {
                if output.send(message.unwrap()).await.is_err() {
                    break;
                }
            }
            message = input.next() => {
                let Some(Ok(message)) = message else {
                    break;
                };
                let Message::Text(text) = message else {
                    continue;
                };
                pass_on(&this, &text, &clients.lock().unwrap());
            }
        }
    }
    clients.lock().unwrap().retain(|c| !Arc::ptr_eq(c, &this));
}

/// As the real one does.
fn pass_on(from: &Arc<Client>, text: &str, clients: &[Arc<Client>]) {
    const RX: u64 = 64;
    let message: Value = serde_json::from_str(text).unwrap();
    assert_eq!(message["type"], "send");
    let mut frame = message["frame"].clone();
    frame[0] = json!(canbus::Timestamp::now().as_secs_f64());
    let flags = frame[2].as_u64().unwrap();
    if frame[1] == 0x7FF {
        let error = json!({"type": "error", "message": "Could not send: bus off"});
        let _ = from.to.send(Message::text(error.to_string()));
        return;
    }
    for client in clients.iter().filter(|c| c.bus == from.bus) {
        let own = Arc::ptr_eq(client, from);
        if own && !client.own {
            continue;
        }
        frame[2] = json!(if own { flags & !RX } else { flags | RX });
        let frames = json!({"type": "frames", "frames": [frame]}).to_string();
        let _ = client.to.send(Message::text(frames));
    }
}

impl Harness for Server {
    fn open(&self, receive_own_messages: bool) -> Box<dyn Bus> {
        let config = BusConfig {
            receive_own_messages,
            ..self.config(self.bus)
        };
        open(config).unwrap()
    }
}

canbus::conformance_tests!(Server::new("classic"));

mod fd {
    use super::*;
    canbus::conformance_tests!(Server::new("fd"));
}

fn frame(raw: u16) -> Frame {
    DataFrame::new(id::standard(raw).unwrap(), &[1])
        .unwrap()
        .into()
}

#[test]
fn says_what_the_server_says() {
    let server = Server::new("fd");
    let bus = server.open(false);
    let info = bus.info();
    assert_eq!(info.bitrate, Some(500_000));
    assert_eq!(info.data_bitrate, Some(2_000_000));
    assert_eq!(info.device.as_deref(), Some("virtual:x @ 500000 bit/s"));
    assert!(info.channel.ends_with("/fd"), "{}", info.channel);
}

#[test]
fn why_opening_fails() {
    let server = Server::new("");
    let fails = |config: BusConfig, what: &str| {
        let start = Instant::now();
        let error = open(config).err().expect("it opened");
        assert_eq!(error.kind(), ErrorKind::Initialization, "{error}");
        assert!(error.message().contains(what), "{error}");
        assert!(!error.message().contains(TOKEN), "{error}");
        assert!(start.elapsed() < Duration::from_secs(4));
    };
    fails(server.config("missing"), "has no such bus");
    fails(server.config("newer"), "another version");
    fails(
        server.config("other"),
        "speaks version 2 of the protocol, this program version 1",
    );
    fails(server.config("broken"), "Could not open x");
    fails(
        server.config("silent").with_extra("timeout", 1),
        "no answer",
    );
    fails(
        server.config("classic").with_extra("token", "wrong"),
        "token",
    );
    let fd = BusConfig {
        fd: Some(FdConfig::default()),
        ..server.config("classic")
    };
    fails(fd, "not set up for CAN FD");
    let nobody = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
    let port = nobody.local_addr().unwrap().port();
    drop(nobody);
    let config = BusConfig::new("canexplorer_remote", format!("127.0.0.1:{port}/x"));
    fails(config, "refused");
}

#[test]
#[cfg(not(feature = "tls"))]
fn without_tls() {
    let error = open(BusConfig::new("canexplorer_remote", "wss://localhost/x"));
    assert_eq!(error.err().unwrap().kind(), ErrorKind::Unavailable);
}

/// A server that only takes encrypted connections isn't needed to see that this tries one.
#[test]
#[cfg(feature = "tls")]
fn with_tls() {
    let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
    let port = listener.local_addr().unwrap().port();
    let server = thread::spawn(move || {
        let (mut stream, _) = listener.accept().unwrap();
        let mut start = [0; 3];
        std::io::Read::read_exact(&mut stream, &mut start).unwrap();
        start
    });
    let config = BusConfig::new("canexplorer_remote", format!("wss://127.0.0.1:{port}/x"));
    assert_eq!(
        open(config).err().unwrap().kind(),
        ErrorKind::Initialization
    );
    // A handshake, in a version that starts with 3.
    assert_eq!(server.join().unwrap()[..2], [0x16, 3]);
}

#[test]
fn errors_and_states_after_opening() {
    let server = Server::new("classic");
    let bus = server.open(false);
    bus.send(&frame(0x7FF), LONG).unwrap();
    let error = bus.recv(LONG).unwrap_err();
    assert_eq!(error.kind(), ErrorKind::Operation);
    assert!(error.message().contains("bus off"), "{error}");
    // It goes on after that.
    for text in ["nonsense", "[]", r#"{"type": "frames", "frames": [7, []]}"#] {
        server.say(&Message::text(text));
    }
    server.say(&Message::text(
        json!({"type": "state", "state": "passive"}).to_string(),
    ));
    let frames = json!({"type": "frames", "frames": [[1.5, 5, 64, "01", 1]]});
    server.say(&Message::text(frames.to_string()));
    let msg = bus.recv(LONG).unwrap().unwrap();
    assert_eq!((msg.frame, msg.direction), (frame(5), Direction::Rx));
    assert_eq!(msg.channel, Some("classic".into()));
    assert_eq!(bus.state().unwrap(), BusState::Passive);
    let fd = FdFrame::new(id::standard(1).unwrap(), &[1]).unwrap();
    assert_eq!(
        bus.send(&fd.into(), LONG).unwrap_err().kind(),
        ErrorKind::InvalidInput
    );

    server.say(&Message::Close(None));
    assert_eq!(bus.recv(LONG).unwrap_err().kind(), ErrorKind::Closed);
    assert_eq!(
        bus.send(&frame(1), LONG).unwrap_err().kind(),
        ErrorKind::Closed
    );
    let start = Instant::now();
    drop(bus);
    assert!(start.elapsed() < Duration::from_secs(1));
}

fn outcome(servers: &[String]) -> Outcome {
    let options = DetectOptions::default()
        .with_interfaces(["canexplorer_remote"])
        .with_servers(servers);
    detect(&options).backends.remove(0).outcome
}

#[test]
fn servers_are_asked_for_their_buses() {
    let server = Server::new("classic");
    let address = format!("127.0.0.1:{}", server.port);
    let found = outcome(&[format!("{address}?token=s%26cret")]);
    let channels = found.channels();
    assert_eq!(channels.len(), 2, "{found:?}");
    assert_eq!(channels[0].description, "a bus");
    assert_eq!(channels[1].config.channel, format!("{address}/my%20bus"));
    let bus = open(channels[0].config.clone()).unwrap();
    bus.send(&frame(1), LONG).unwrap();

    assert_eq!(outcome(&[]), Outcome::Unsupported);
    let refused = outcome(&[address]);
    assert!(
        matches!(&refused, Outcome::Failed(why) if why.contains("token")),
        "{refused:?}"
    );
}

/// `CANExplorer`'s server. Runs if `CANBUS_TEST_CAN_SERVER` is a Python that has it.
#[test]
fn the_real_server() {
    const SCRIPT: &str = "
import sys
from can_server.core.server import BusSpec, ServerThread
specs = ['classic=virtual:rust-a:500000', 'fd=virtual:rust-b:500000:2000000']
server = ServerThread([BusSpec.parse(s) for s in specs], token='s&cret')
print(server.start(), flush=True)
sys.stdin.read()
server.stop()
";
    let Some(python) = env::var_os("CANBUS_TEST_CAN_SERVER") else {
        eprintln!("skipped: CANBUS_TEST_CAN_SERVER is not set");
        return;
    };
    let mut child = Command::new(python)
        .args(["-c", SCRIPT])
        .env("PYTHONDONTWRITEBYTECODE", "1")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    let mut line = String::new();
    let mut output = BufReader::new(child.stdout.take().unwrap());
    output.read_line(&mut line).unwrap();
    let mut server = Server {
        port: line.trim().parse().unwrap(),
        clients: Arc::default(),
        bus: "classic",
    };
    for bus in ["classic", "fd"] {
        server.bus = bus;
        canbus::conformance::send_and_receive(&server);
        canbus::conformance::own_messages(&server);
        canbus::conformance::filters(&server);
        canbus::conformance::fd_frames(&server);
    }
    let missing = open(server.config("missing")).err().unwrap();
    assert!(missing.message().contains("no such bus"), "{missing}");
    let wrong = open(server.config("fd").with_extra("token", "x"))
        .err()
        .unwrap();
    assert!(wrong.message().contains("token"), "{wrong}");
    let found = outcome(&[format!("127.0.0.1:{}?token=s%26cret", server.port)]);
    assert_eq!(found.channels().len(), 2, "{found:?}");
    drop(child.stdin.take());
    assert!(child.wait().unwrap().success());
}
