//! Buses that `CANExplorer`'s `can-server` shares, such as those of a Raspberry Pi in a
//! vehicle.
//!
//! The interface name is `canexplorer_remote`. The channel is `HOST[:PORT]/BUS`, where the
//! port is 8765 by default, or a URL that starts with `ws://` or `wss://`. A token that the
//! server asks for can follow, as in `raspberrypi/vehicle?token=secret`, or be the option
//! `token` in [`BusConfig::extra`]. `timeout` there is how many seconds connecting may take
//! (5).
//!
//! - **The server's bus** has the bitrate and protocol that the server was started with.
//! - **`wss://`** encrypts the connection, and needs the cargo feature `tls`. With `ws://`,
//!   everyone on the way can read the messages and the token.
//! - **Sending** succeeds when the message is on its way. If the server can't send it, the
//!   next [`recv`](Bus::recv) returns the error.
//! - **Times** are those of the server's clock.
//!
//! [`detect`](crate::detect::detect) lists the buses of
//! [`servers`](crate::detect::DetectOptions::servers).
//!
//! # Protocol
//!
//! Version 1: messages in JSON, as text over a WebSocket at `/bus/NAME`. The server starts
//! with `info`, then sends `frames`, `state` and `error`. The client sends `send`. A frame is
//! `[timestamp, id, flags, data in hex, length]`.

use std::fmt;
use std::fmt::Write as _;
use std::io::{Read as _, Write as _};
use std::net::{TcpStream, ToSocketAddrs};
use std::sync::atomic::{AtomicU8, Ordering};
use std::sync::mpsc::{RecvTimeoutError, SyncSender, sync_channel};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use futures_util::{SinkExt as _, StreamExt as _};
use serde_json::{Value as Json, json};
use tokio::sync::{mpsc, oneshot};
use tokio::time::Instant;
use tokio_tungstenite::tungstenite;
use tokio_tungstenite::tungstenite::client::IntoClientRequest as _;
use tokio_tungstenite::tungstenite::http::HeaderValue;
use tokio_tungstenite::tungstenite::http::header::AUTHORIZATION;
use tungstenite::Message as WsMessage;

use crate::detect::{DetectOptions, Detected};
use crate::wire::{Queue, lock};
use crate::{
    Bus, BusConfig, BusInfo, BusState, BusStats, Capabilities, DataFrame, Direction, Error,
    ErrorFrame, ErrorKind, FdFrame, Filter, Frame, IdExt as _, Message, Options, Protocol,
    RemoteFrame, Result, SoftwareFilters, Timestamp, TimestampSource, id,
};

const NAME: &str = "canexplorer_remote";
const DEFAULT_PORT: u16 = 8765;
const DEFAULT_TIMEOUT: Duration = Duration::from_secs(5);
/// The version of the protocol that this speaks.
const PROTOCOL: u64 = 1;
/// How often to ask the server whether it is still there. It has until the next time.
const HEARTBEAT: Duration = Duration::from_secs(20);
/// How long to wait for the server to agree when closing.
const CLOSE_TIMEOUT: Duration = Duration::from_millis(500);
/// Of the answer to the question which buses there are.
const MAX_ANSWER: u64 = 1 << 20;

const EXTENDED: u64 = 1 << 0;
const REMOTE: u64 = 1 << 1;
const FD: u64 = 1 << 2;
const BRS: u64 = 1 << 3;
const ESI: u64 = 1 << 4;
const ERROR: u64 = 1 << 5;
/// Received by the server's bus, not sent by this client.
const RX: u64 = 1 << 6;

/// How to open a [`RemoteBus`].
#[derive(Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct RemoteConfig {
    server: Server,
    /// The name of the bus on the server.
    pub bus: String,
    /// What the server asks for, if it does.
    pub token: Option<String>,
    /// Whether to ask for CAN FD. Opening fails if the server's bus doesn't have it.
    pub fd: bool,
    /// Whether to receive the frames this bus sends.
    pub receive_own_messages: bool,
    /// How long connecting may take.
    pub timeout: Duration,
}

impl fmt::Debug for RemoteConfig {
    /// Without the token.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("RemoteConfig")
            .field("server", &self.server)
            .field("bus", &self.bus)
            .field("token", &self.token.as_ref().map(|_| "…"))
            .field("fd", &self.fd)
            .field("receive_own_messages", &self.receive_own_messages)
            .field("timeout", &self.timeout)
            .finish()
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct Server {
    tls: bool,
    /// An IPv6 address is in brackets.
    host: String,
    port: u16,
}

impl fmt::Display for Server {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let scheme = if self.tls { "wss://" } else { "" };
        write!(f, "{scheme}{}:{}", self.host, self.port)
    }
}

fn invalid(what: &str) -> Error {
    Error::new(ErrorKind::InvalidInput, format!("{NAME}: {what}"))
}

/// Splits `[SCHEME://]HOST[:PORT][/PATH][?token=TOKEN]` into the server, the path and the
/// token.
fn parse(text: &str) -> Result<(Server, String, Option<String>)> {
    let text = text.trim();
    let (scheme, rest) = text.split_once("://").unwrap_or(("ws", text));
    let tls = match scheme {
        "ws" | "http" => false,
        "wss" | "https" => true,
        _ => return Err(invalid("the channel can start with ws:// or wss://")),
    };
    let (rest, query) = rest.split_once('?').unwrap_or((rest, ""));
    let (host, path) = rest.split_once('/').unwrap_or((rest, ""));
    // The colons of an IPv6 address are in brackets.
    let (host, port) = match host.rsplit_once(':') {
        Some((host, port)) if !port.ends_with(']') => {
            let port = port
                .parse()
                .map_err(|_| invalid("the port is not a number"))?;
            (host, port)
        }
        _ => (host, DEFAULT_PORT),
    };
    let allowed = |c: char| c.is_alphanumeric() || "-_.:[]%".contains(c);
    if host.is_empty() || !host.chars().all(allowed) {
        return Err(invalid("the channel has to be HOST[:PORT]/BUS"));
    }
    let mut token = None;
    for (key, value) in query.split('&').filter_map(|pair| pair.split_once('=')) {
        if key == "token" {
            token = Some(decode_url(value));
        }
    }
    let server = Server {
        tls,
        host: host.to_owned(),
        port,
    };
    Ok((server, decode_url(path.trim_matches('/')), token))
}

fn decode_url(text: &str) -> String {
    let mut bytes = Vec::new();
    let mut rest = text.as_bytes();
    while let [first, tail @ ..] = rest {
        rest = tail;
        let hex = |c: u8| {
            char::from(c)
                .to_digit(16)
                .and_then(|d| u8::try_from(d).ok())
        };
        match (*first, tail) {
            (b'%', [a, b, tail @ ..]) => match (hex(*a), hex(*b)) {
                (Some(a), Some(b)) => {
                    bytes.push(a << 4 | b);
                    rest = tail;
                }
                _ => bytes.push(b'%'),
            },
            (b'+', _) => bytes.push(b' '),
            (other, _) => bytes.push(other),
        }
    }
    String::from_utf8_lossy(&bytes).into_owned()
}

fn encode_url(text: &str) -> String {
    let mut out = String::new();
    for byte in text.bytes() {
        if byte.is_ascii_alphanumeric() || b"-_.~".contains(&byte) {
            out.push(byte.into());
        } else {
            let _ = write!(out, "%{byte:02X}");
        }
    }
    out
}

impl RemoteConfig {
    /// A bus on a server, by a channel as described [above](self).
    ///
    /// # Errors
    ///
    /// [`ErrorKind::InvalidInput`] if the channel isn't like that.
    pub fn new(channel: &str) -> Result<Self> {
        let (server, path, token) = parse(channel)?;
        let bus = path.strip_prefix("bus/").unwrap_or(&path);
        if bus.is_empty() || bus.contains('/') {
            return Err(invalid(
                "the channel has to be HOST[:PORT]/BUS, such as raspberrypi:8765/vehicle",
            ));
        }
        Ok(Self {
            server,
            bus: bus.to_owned(),
            token,
            fd: false,
            receive_own_messages: false,
            timeout: DEFAULT_TIMEOUT,
        })
    }

    /// Without the token, so that it can be shown.
    fn label(&self) -> String {
        format!("{}/{}", self.server, self.bus)
    }

    fn request(&self) -> Result<tungstenite::handshake::client::Request> {
        let scheme = if self.server.tls { "wss" } else { "ws" };
        let Server { host, port, .. } = &self.server;
        let mut url = format!("{scheme}://{host}:{port}/bus/{}", encode_url(&self.bus));
        let _ = write!(url, "?protocol={PROTOCOL}");
        if self.receive_own_messages {
            url.push_str("&own=1");
        }
        // Rather in a header, as addresses end up in logs.
        let header = self.token.as_ref().map(|token| {
            let value = HeaderValue::from_str(&format!("Bearer {token}"));
            value.map_err(|_| token)
        });
        if let Some(Err(token)) = &header {
            let _ = write!(url, "&token={}", encode_url(token));
        }
        let mut request = url
            .into_client_request()
            .map_err(|e| invalid(&format!("this is not a proper channel: {e}")))?;
        if let Some(Ok(value)) = header {
            request.headers_mut().insert(AUTHORIZATION, value);
        }
        Ok(request)
    }
}

impl TryFrom<&BusConfig> for RemoteConfig {
    type Error = Error;

    fn try_from(config: &BusConfig) -> Result<Self> {
        let mut this = Self::new(&config.channel)?;
        let mut options = Options::new(config);
        if let Some(token) = options.string("token") {
            this.token = Some(token);
        }
        if let Some(seconds) = options.int::<u64>("timeout")? {
            this.timeout = Duration::from_secs(seconds);
        }
        options.finish();
        this.fd = config.is_fd();
        this.receive_own_messages = config.receive_own_messages;
        Ok(this)
    }
}

/// The registry's entry point.
pub(crate) fn open(config: &BusConfig) -> Result<Box<dyn Bus>> {
    let bus = RemoteBus::open(&config.try_into()?)?;
    if let (Some(wanted), Some(has)) = (config.nominal_bitrate(), bus.info.bitrate) {
        if wanted != has {
            log::warn!("{NAME}: the server's bus has {has} bit/s, not {wanted}");
        }
    }
    Ok(Box::new(bus))
}

/// The buses of the servers that were given.
pub(crate) fn detect(options: &DetectOptions) -> Result<Vec<Detected>> {
    if options.servers.is_empty() {
        let message = "can-servers can't be found by themselves, only asked";
        return Err(Error::new(ErrorKind::Unsupported, message));
    }
    let mut all = Vec::new();
    for text in &options.servers {
        let (server, _, token) = parse(text)?;
        let failed = |why: &dyn fmt::Display| {
            Error::new(
                ErrorKind::Operation,
                format!("asking {server} failed: {why}"),
            )
        };
        if server.tls {
            return Err(failed(&"this only works without TLS"));
        }
        let answer = ask(&server, token.as_deref(), options.timeout).map_err(|e| failed(&e))?;
        let buses = answer
            .as_array()
            .ok_or_else(|| failed(&"it is no can-server"))?;
        for bus in buses {
            let text = |key| bus.get(key).and_then(Json::as_str);
            let Some(name) = text("bus") else {
                continue;
            };
            let channel = format!("{server}/{}", encode_url(name));
            let mut config = BusConfig::new(NAME, channel);
            if let Some(token) = &token {
                config = config.with_extra("token", token.as_str());
            }
            let description = text("description").unwrap_or("bus of a can-server");
            all.push(Detected::new(config, description));
        }
    }
    Ok(all)
}

/// Which buses a server has.
fn ask(
    server: &Server,
    token: Option<&str>,
    timeout: Duration,
) -> std::result::Result<Json, String> {
    let Server { host, port, .. } = server;
    // Without the brackets of an IPv6 address.
    let name = host.trim_matches(['[', ']']);
    let timeout = timeout.min(DEFAULT_TIMEOUT).max(Duration::from_millis(1));
    let mut stream = (name, *port)
        .to_socket_addrs()
        .map_err(|e| e.to_string())?
        .find_map(|address| TcpStream::connect_timeout(&address, timeout).ok())
        .ok_or("it can't be reached")?;
    let token = token.map_or_else(String::new, |t| format!("?token={}", encode_url(t)));
    // In this version, the answer isn't sent in pieces.
    let request = format!("GET /buses{token} HTTP/1.0\r\nHost: {host}:{port}\r\n\r\n");
    let mut answer = Vec::new();
    stream
        .set_read_timeout(Some(timeout))
        .and_then(|()| stream.set_write_timeout(Some(timeout)))
        .and_then(|()| stream.write_all(request.as_bytes()))
        .and_then(|()| stream.take(MAX_ANSWER).read_to_end(&mut answer))
        .map_err(|e| e.to_string())?;
    let answer = String::from_utf8_lossy(&answer);
    let (head, body) = answer.split_once("\r\n\r\n").ok_or("it is no can-server")?;
    match head.split_whitespace().nth(1) {
        Some("200") => serde_json::from_str(body).map_err(|_| "it is no can-server".into()),
        Some("401") => Err("it asks for a token; add ?token=…".into()),
        status => Err(format!("it answers {}", status.unwrap_or("nothing"))),
    }
}

/// A bus of a can-server.
pub struct RemoteBus {
    info: BusInfo,
    shared: Arc<Shared>,
    filters: SoftwareFilters,
    outgoing: mpsc::UnboundedSender<Outgoing>,
    /// Dropping it ends the connection.
    stop: Option<oneshot::Sender<()>>,
    thread: Option<JoinHandle<()>>,
}

impl fmt::Debug for RemoteBus {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("RemoteBus")
            .field("info", &self.info)
            .finish_non_exhaustive()
    }
}

struct Shared {
    /// Without the token.
    label: String,
    channel: String,
    queue: Queue,
    state: Mutex<BusState>,
}

/// A message to send, and who waits for that.
struct Outgoing {
    text: String,
    /// Whether it still waits, is being sent, or isn't wanted any more.
    progress: Arc<AtomicU8>,
    done: SyncSender<()>,
}

const WAITING: u8 = 0;
const SENDING: u8 = 1;
const GIVEN_UP: u8 = 2;

type Socket =
    tokio_tungstenite::WebSocketStream<tokio_tungstenite::MaybeTlsStream<tokio::net::TcpStream>>;

impl RemoteBus {
    /// Connects to the server and opens the bus there.
    ///
    /// # Errors
    ///
    /// - [`ErrorKind::Initialization`] if the server can't be reached, wants another token,
    ///   has no such bus, or speaks another version of the protocol.
    /// - [`ErrorKind::Unavailable`] for `wss://` without the feature `tls`.
    pub fn open(config: &RemoteConfig) -> Result<Self> {
        if config.server.tls && !cfg!(feature = "tls") {
            let message = format!("{NAME}: built without the `tls` feature, which wss:// needs");
            return Err(Error::new(ErrorKind::Unavailable, message));
        }
        let failed = |e: std::io::Error| {
            let message = format!("{NAME}: can't start the connection: {e}");
            Error::new(ErrorKind::Initialization, message).with_source(e)
        };
        let request = config.request()?;
        let runtime = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .map_err(failed)?;
        let shared = Arc::new(Shared {
            label: config.label(),
            channel: config.bus.clone(),
            queue: Queue::new(NAME),
            state: Mutex::new(BusState::Active),
        });
        let (outgoing, to_send) = mpsc::unbounded_channel();
        let (stop, stopped) = oneshot::channel();
        let (ready, opened) = sync_channel(1);
        let thread = thread::Builder::new()
            .name("canbus-remote".into())
            .spawn({
                let (shared, config) = (Arc::clone(&shared), config.clone());
                move || {
                    runtime.block_on(async {
                        let connecting = connect(request, &shared, &config);
                        let connected = tokio::time::timeout(config.timeout, connecting).await;
                        let result = connected.unwrap_or_else(|_| {
                            let after = format!("no answer within {:?}", config.timeout);
                            Err(shared.cannot_open(&after))
                        });
                        match result {
                            Ok((socket, info)) => {
                                let _ = ready.send(Ok(info));
                                run(socket, &shared, to_send, stopped).await;
                            }
                            Err(e) => drop(ready.send(Err(e))),
                        }
                    });
                    // Looking up a name can take longer than anyone waits.
                    runtime.shutdown_background();
                }
            })
            .map_err(failed)?;
        let opened = opened.recv();
        let info = opened.unwrap_or_else(|_| Err(shared.cannot_open(&"its thread ended")))?;
        Ok(Self {
            info,
            shared,
            filters: SoftwareFilters::new(),
            outgoing,
            stop: Some(stop),
            thread: Some(thread),
        })
    }
}

impl Drop for RemoteBus {
    fn drop(&mut self) {
        self.stop = None;
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

impl Bus for RemoteBus {
    fn info(&self) -> &BusInfo {
        &self.info
    }

    fn send(&self, frame: &Frame, timeout: Option<Duration>) -> Result<()> {
        self.info.check_send(frame)?;
        let queue = &self.shared.queue;
        queue.check_open()?;
        let progress = Arc::new(AtomicU8::new(WAITING));
        let (done, sent) = sync_channel(1);
        let message = Outgoing {
            text: json!({"type": "send", "frame": encode(frame)}).to_string(),
            progress: Arc::clone(&progress),
            done,
        };
        let closed = || {
            let closed = queue.check_open().err();
            closed.unwrap_or_else(|| Error::new(ErrorKind::Closed, "the connection is closed"))
        };
        self.outgoing.send(message).map_err(|_| closed())?;
        let Some(timeout) = timeout else {
            return sent.recv().map_err(|_| closed());
        };
        // Handing it over takes a moment even if nothing is in the way.
        match sent.recv_timeout(timeout.max(Duration::from_millis(50))) {
            Ok(()) => Ok(()),
            Err(RecvTimeoutError::Disconnected) => Err(closed()),
            Err(RecvTimeoutError::Timeout) => {
                let given_up = progress.compare_exchange(
                    WAITING,
                    GIVEN_UP,
                    Ordering::AcqRel,
                    Ordering::Acquire,
                );
                let message = match given_up {
                    Ok(_) => "the connection to the server is too slow",
                    Err(_) => {
                        "the connection to the server is too slow; the frame may be sent later"
                    }
                };
                Err(Error::new(ErrorKind::Timeout, message))
            }
        }
    }

    fn recv(&self, timeout: Option<Duration>) -> Result<Option<Message>> {
        self.filters.recv(timeout, |t| self.shared.queue.pop(t))
    }

    fn recv_batch(
        &self,
        messages: &mut Vec<Message>,
        max: usize,
        timeout: Option<Duration>,
    ) -> Result<usize> {
        self.filters
            .recv_batch(messages, max, timeout, |m, max, t| {
                self.shared.queue.pop_batch(m, max, t)
            })
    }

    fn stats(&self) -> Result<BusStats> {
        Ok(self.shared.queue.stats())
    }

    fn set_filters(&self, filters: &[Filter]) -> Result<()> {
        self.filters.set(filters, false);
        Ok(())
    }

    fn state(&self) -> Result<BusState> {
        self.shared.queue.check_open()?;
        Ok(*lock(&self.shared.state))
    }
}

impl Shared {
    fn cannot_open(&self, why: &dyn fmt::Display) -> Error {
        let message = format!("{NAME}: can't open {}: {why}", self.label);
        Error::new(ErrorKind::Initialization, message)
    }

    fn set_state(&self, message: &Json) {
        let state = match message.get("state").and_then(Json::as_str) {
            Some("passive") => BusState::Passive,
            Some("error") => BusState::BusOff,
            _ => BusState::Active,
        };
        *lock(&self.state) = state;
    }

    /// Takes a message from the server.
    fn take(&self, text: &str) {
        let Ok(message) = serde_json::from_str::<Json>(text) else {
            return log::debug!("{NAME}: skipped a message that is no JSON");
        };
        match message.get("type").and_then(Json::as_str) {
            Some("frames") => {
                let frames = message.get("frames").and_then(Json::as_array);
                for frame in frames.into_iter().flatten() {
                    match decode(frame) {
                        Some(msg) => self.queue.push(msg.with_channel(self.channel.as_str())),
                        None => log::debug!("{NAME}: skipped a frame that makes no sense"),
                    }
                }
            }
            Some("state" | "info") => self.set_state(&message),
            Some("error") => {
                let why = format!("{NAME}: {}", error_text(&message));
                self.queue.push_error(Error::new(ErrorKind::Operation, why));
            }
            _ => {}
        }
    }
}

fn error_text(message: &Json) -> &str {
    let text = message.get("message").and_then(Json::as_str);
    text.unwrap_or("the server reports an error")
}

/// Connects, and waits for the server to say which bus it is.
async fn connect(
    request: tungstenite::handshake::client::Request,
    shared: &Shared,
    config: &RemoteConfig,
) -> Result<(Socket, BusInfo)> {
    let connected = tokio_tungstenite::connect_async_with_config(request, None, true).await;
    let (mut socket, _) = connected.map_err(|e| match &e {
        tungstenite::Error::Http(response) => match response.status().as_u16() {
            401 => shared.cannot_open(&"the server asks for a token, or for another one"),
            404 => shared.cannot_open(&"the server has no such bus"),
            426 => shared.cannot_open(&format!(
                "the server speaks another version of the protocol than this program, which \
                 speaks version {PROTOCOL}; update the older one"
            )),
            status => shared.cannot_open(&format!("the server answers {status}")),
        },
        _ => shared.cannot_open(&e),
    })?;
    loop {
        let text = match socket.next().await {
            Some(Ok(WsMessage::Text(text))) => text,
            Some(Ok(WsMessage::Close(_))) | None => {
                return Err(shared.cannot_open(&"the server closed the connection"));
            }
            Some(Ok(_)) => continue,
            Some(Err(e)) => return Err(shared.cannot_open(&e)),
        };
        let message: Json = serde_json::from_str(&text)
            .map_err(|_| shared.cannot_open(&"the server is no can-server"))?;
        match message.get("type").and_then(Json::as_str) {
            Some("info") => {
                shared.set_state(&message);
                let info = info(&message, shared, config)?;
                return Ok((socket, info));
            }
            Some("error") => return Err(shared.cannot_open(&error_text(&message))),
            _ => {}
        }
    }
}

fn info(message: &Json, shared: &Shared, config: &RemoteConfig) -> Result<BusInfo> {
    let version = message.get("protocol").and_then(Json::as_u64);
    if version != Some(PROTOCOL) {
        let theirs =
            version.map_or_else(|| "an unknown version".into(), |v| format!("version {v}"));
        return Err(shared.cannot_open(&format!(
            "the server speaks {theirs} of the protocol, this program version {PROTOCOL}; \
             update the older one"
        )));
    }
    let fd = message.get("fd").and_then(Json::as_bool).unwrap_or(false);
    if config.fd && !fd {
        return Err(shared.cannot_open(&"the server's bus is not set up for CAN FD"));
    }
    let number = |key| {
        let number = message.get(key).and_then(Json::as_u64)?;
        u32::try_from(number).ok()
    };
    let mut capabilities = Capabilities::OWN_MESSAGES | Capabilities::ERROR_FRAMES;
    capabilities.set(Capabilities::FD, fd);
    let protocol = if fd { Protocol::Fd } else { Protocol::Classic };
    let mut info =
        BusInfo::new(NAME, shared.label.clone(), protocol).with_capabilities(capabilities);
    info.bitrate = number("bitrate");
    info.data_bitrate = number("data_bitrate").filter(|_| fd);
    let description = message.get("description").and_then(Json::as_str);
    info.device = description.map(str::to_owned);
    Ok(info)
}

/// Passes messages on in both directions, until the bus or the server closes the connection.
async fn run(
    socket: Socket,
    shared: &Shared,
    mut to_send: mpsc::UnboundedReceiver<Outgoing>,
    stopped: oneshot::Receiver<()>,
) {
    let (mut output, mut input) = socket.split();
    // Apart, so that a server that takes nothing doesn't keep messages from arriving.
    let sending = async {
        let mut heartbeat = tokio::time::interval_at(Instant::now() + HEARTBEAT, HEARTBEAT);
        loop {
            tokio::select! {
                message = to_send.recv() => {
                    let Some(Outgoing { text, progress, done }) = message else {
                        // The bus is being closed, which is noticed elsewhere.
                        std::future::pending::<()>().await;
                        continue;
                    };
                    let wanted = progress
                        .compare_exchange(WAITING, SENDING, Ordering::AcqRel, Ordering::Acquire)
                        .is_ok();
                    if wanted {
                        if let Err(e) = output.send(WsMessage::text(text)).await {
                            return e.to_string();
                        }
                        let _ = done.send(());
                    }
                }
                _ = heartbeat.tick() => {
                    if let Err(e) = output.send(WsMessage::Ping(Vec::new().into())).await {
                        return e.to_string();
                    }
                }
            }
        }
    };
    let receiving = async {
        loop {
            match tokio::time::timeout(2 * HEARTBEAT, input.next()).await {
                Ok(Some(Ok(WsMessage::Text(text)))) => shared.take(&text),
                Ok(Some(Ok(WsMessage::Close(_))) | None) => return "the server closed it".into(),
                Ok(Some(Ok(_))) => {}
                Ok(Some(Err(e))) => return e.to_string(),
                Err(_) => return "the server doesn't answer any more".into(),
            }
        }
    };
    let lost: Option<String> = tokio::select! {
        why = sending => Some(why),
        why = receiving => Some(why),
        _ = stopped => None,
    };
    if let Some(why) = lost {
        let why = format!("{NAME}: lost the connection to {}: {why}", shared.label);
        return shared.queue.close(why);
    }
    if let Ok(mut socket) = output.reunite(input) {
        let closing = async {
            let _ = socket.close(None).await;
            while let Some(Ok(_)) = socket.next().await {}
        };
        let _ = tokio::time::timeout(CLOSE_TIMEOUT, closing).await;
    }
}

fn encode(frame: &Frame) -> Json {
    let (id, mut flags) = frame.id().map_or((0, 0), |id| {
        (id.as_raw(), if id.is_extended() { EXTENDED } else { 0 })
    });
    let len = match frame {
        Frame::Remote(f) => {
            flags |= REMOTE;
            f.dlc().into()
        }
        Frame::Fd(f) => {
            flags |= FD;
            flags |= if f.brs() { BRS } else { 0 };
            flags |= if f.esi() { ESI } else { 0 };
            frame.len()
        }
        _ => frame.len(),
    };
    let data = frame.data().iter().fold(String::new(), |mut text, byte| {
        let _ = write!(text, "{byte:02x}");
        text
    });
    // The server puts its time in place of 0.
    json!([0, id, flags, data, len])
}

fn decode(frame: &Json) -> Option<Message> {
    let [time, raw, flags, data, len] = frame.as_array()?.as_slice() else {
        return None;
    };
    let (raw, flags) = (u32::try_from(raw.as_u64()?).ok()?, flags.as_u64()?);
    let has = |flag| flags & flag != 0;
    let hex = data.as_str()?.as_bytes();
    if hex.len() % 2 != 0 || hex.len() > 128 {
        return None;
    }
    let digit = |c: u8| {
        char::from(c)
            .to_digit(16)
            .and_then(|d| u8::try_from(d).ok())
    };
    let bytes = hex
        .chunks(2)
        .map(|c| Some(digit(c[0])? << 4 | digit(c[1])?));
    let data: Vec<u8> = bytes.collect::<Option<_>>()?;
    let frame: Frame = if has(ERROR) {
        let mut details = [0; 8];
        let len = data.len().min(8);
        details[..len].copy_from_slice(&data[..len]);
        ErrorFrame::from_linux(raw & 0x1FFF_FFFF, details).into()
    } else {
        let id = if has(EXTENDED) {
            id::extended(raw).ok()?
        } else {
            id::standard(u16::try_from(raw).ok()?).ok()?
        };
        if has(REMOTE) {
            let len = u8::try_from(len.as_u64()?).ok()?;
            RemoteFrame::new(id, len).ok()?.into()
        } else if has(FD) {
            let frame = FdFrame::new(id, &data).ok()?;
            frame.with_brs(has(BRS)).with_esi(has(ESI)).into()
        } else {
            DataFrame::new(id, &data).ok()?.into()
        }
    };
    let time = Timestamp::from_secs_f64(time.as_f64()?, TimestampSource::Software);
    Some(Message::new(frame, time).with_direction(if has(RX) {
        Direction::Rx
    } else {
        Direction::Tx
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn channels() {
        let parts = |text: &str| {
            let config = RemoteConfig::new(text).unwrap();
            let url = config.request().unwrap().uri().to_string();
            (url, config.token)
        };
        let url = |rest: &str| format!("{rest}?protocol=1");
        assert_eq!(
            parts("raspberrypi/vehicle"),
            (url("ws://raspberrypi:8765/bus/vehicle"), None)
        );
        assert_eq!(
            parts("wss://[::1]:9000/bus/my%20bus?token=a%2Fb+c"),
            (url("wss://[::1]:9000/bus/my%20bus"), Some("a/b c".into()))
        );
        assert_eq!(parts("[::1]/b").0, url("ws://[::1]:8765/bus/b"));
        for bad in [
            "",
            "host",
            "host/",
            "host/a/b",
            "ftp://host/a",
            "host:x/a",
            "a b/c",
        ] {
            let error = RemoteConfig::new(bad).unwrap_err();
            assert_eq!(error.kind(), ErrorKind::InvalidInput, "{bad}");
        }
    }

    #[test]
    fn tokens_are_not_shown() {
        let config = RemoteConfig::new("host/bus?token=hunter2").unwrap();
        assert!(!format!("{config:?}{}", config.label()).contains("hunter2"));
        let request = config.request().unwrap();
        assert!(!request.uri().to_string().contains("hunter2"));
        assert_eq!(request.headers()[AUTHORIZATION], "Bearer hunter2");
        // A header can't have this.
        let config = RemoteConfig::new("host/bus?token=%C3%BC%0A").unwrap();
        let request = config.request().unwrap();
        assert!(request.uri().to_string().ends_with("&token=%C3%BC%0A"));
    }

    #[test]
    fn frames() {
        let (standard, extended) = (id::standard(1).unwrap(), id::extended(0x1ABC_DEF0).unwrap());
        let frames: [Frame; 4] = [
            DataFrame::new(standard, &[0xAB, 1]).unwrap().into(),
            RemoteFrame::new(extended, 8).unwrap().into(),
            FdFrame::new(extended, &[9; 48])
                .unwrap()
                .with_brs(true)
                .into(),
            FdFrame::new(standard, &[]).unwrap().with_esi(true).into(),
        ];
        assert_eq!(encode(&frames[0]), json!([0, 1, 0, "ab01", 2]));
        for frame in frames {
            assert_eq!(decode(&encode(&frame)).unwrap().frame, frame);
        }
        let received = decode(&json!([1.5, 1, RX, "", 0])).unwrap();
        assert_eq!(received.direction, Direction::Rx);
        assert_eq!(received.timestamp.as_nanos(), 1_500_000_000);
        for bad in [
            json!([]),
            json!([1.5, 1, 0, "a", 0]),
            json!([1.5, 1, 0, "éé", 0]),
            json!([1.5, 0x800, 0, "", 0]),
            json!([1.5, 1, 0, "000000000000000000", 9]),
        ] {
            assert!(decode(&bad).is_none(), "{bad}");
        }
    }
}
