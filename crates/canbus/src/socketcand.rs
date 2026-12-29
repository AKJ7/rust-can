//! A client for [socketcand](https://github.com/linux-can/socketcand), which offers a
//! Linux computer's CAN interfaces over TCP. Works on every system.
//!
//! Opened through [`open`](crate::open), the interface name is `socketcand`, the
//! channel is the CAN interface on the server, and these options are read from
//! [`BusConfig::extra`]:
//!
//! | Option | Default | |
//! | --- | --- | --- |
//! | `host` | required | the server's name or address |
//! | `port` | 29536 | |
//!
//! What the protocol lacks, this bus lacks too:
//!
//! - The bitrate is the server's business, and own messages are not reported back.
//! - Remote frames can't be sent, and received ones are not passed on.
//! - The server doesn't answer when it can't send a frame, such as a CAN FD frame on a
//!   classic interface. CAN FD needs socketcand 0.6.1 or later.
//! - Error frames say what kind of error it was, but not the details, and only arrive
//!   if the server was started with an error mask (`-e`).

use std::fmt::Write as _;
use std::io::{self, Read, Write};
use std::net::{Ipv4Addr, Shutdown, TcpStream, ToSocketAddrs, UdpSocket};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use crate::detect::{DetectOptions, Detected};
use crate::wire::{Queue, is_timeout, lock, write_command};
use crate::{
    Bus, BusConfig, BusInfo, BusStats, Capabilities, Channel, DataFrame, Error, ErrorFrame,
    ErrorKind, FdFrame, Filter, Frame, Id, IdExt as _, Message, Options, Protocol, Result,
    SoftwareFilters, Timestamp, TimestampSource, id,
};

const DEFAULT_PORT: u16 = 29536;
/// How long connecting and each answer while opening may take.
const OPEN_TIMEOUT: Duration = Duration::from_secs(10);
/// The longest element the server sends is a CAN FD frame of about 180 bytes.
const MAX_ELEMENT: usize = 4096;
/// Where servers report themselves, and a bit more than how often they do.
const BEACON_PORT: u16 = 42000;
const BEACON_INTERVAL: Duration = Duration::from_millis(3100);

/// How to open a [`SocketcandBus`].
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct SocketcandConfig {
    /// The server's name or address.
    pub host: String,
    /// Its port.
    pub port: u16,
    /// The CAN interface on the server, such as `can0`.
    pub channel: String,
    /// Whether to allow sending CAN FD frames. Received ones always arrive.
    pub fd: bool,
}

impl SocketcandConfig {
    /// A classic bus on the default port.
    pub fn new(host: impl Into<String>, channel: impl Into<String>) -> Self {
        Self {
            host: host.into(),
            port: DEFAULT_PORT,
            channel: channel.into(),
            fd: false,
        }
    }
}

impl TryFrom<&BusConfig> for SocketcandConfig {
    type Error = Error;

    fn try_from(config: &BusConfig) -> Result<Self> {
        let mut options = Options::new(config);
        let host = options.string("host").ok_or_else(|| {
            Error::new(
                ErrorKind::InvalidInput,
                "socketcand needs the `host` option",
            )
        })?;
        let port = options.int("port")?.unwrap_or(DEFAULT_PORT);
        // python-can's option for low latency, which is always on here.
        options.bool("tcp_tune")?;
        options.finish();
        if config.nominal_bitrate().is_some() {
            log::warn!("socketcand: the bitrate is set on the server; the one given is ignored");
        }
        if config.receive_own_messages {
            log::warn!("socketcand: the server doesn't report own messages");
        }
        Ok(Self {
            port,
            fd: config.is_fd(),
            ..Self::new(host, &config.channel)
        })
    }
}

/// The registry's entry point.
pub(crate) fn open(config: &BusConfig) -> Result<Box<dyn Bus>> {
    Ok(Box::new(SocketcandBus::open(&config.try_into()?)?))
}

/// The interfaces of the servers that report themselves in the local network.
pub(crate) fn detect(options: &DetectOptions) -> Result<Vec<Detected>> {
    let failed = |e: io::Error| {
        let message = format!("socketcand: can't listen for servers on port {BEACON_PORT}: {e}");
        Error::new(ErrorKind::Operation, message).with_source(e)
    };
    let socket = UdpSocket::bind((Ipv4Addr::UNSPECIFIED, BEACON_PORT)).map_err(failed)?;
    // With some time left to answer.
    let patience = BEACON_INTERVAL.min(options.timeout.mul_f32(0.9));
    listen(&socket, Instant::now() + patience).map_err(failed)
}

fn listen(socket: &UdpSocket, deadline: Instant) -> io::Result<Vec<Detected>> {
    let mut buffer = [0; MAX_ELEMENT];
    let mut found: Vec<Detected> = Vec::new();
    loop {
        let left = deadline.saturating_duration_since(Instant::now());
        if left.is_zero() {
            return Ok(found);
        }
        socket.set_read_timeout(Some(left))?;
        let len = match socket.recv(&mut buffer) {
            Ok(len) => len,
            Err(e) if is_timeout(&e) || e.kind() == io::ErrorKind::Interrupted => continue,
            Err(e) => return Err(e),
        };
        let beacon = String::from_utf8_lossy(&buffer[..len]);
        for detected in parse_beacon(&beacon).unwrap_or_default() {
            if !found.contains(&detected) {
                found.push(detected);
            }
        }
    }
}

/// `<CANBeacon name="pi" …><URL>can://10.0.0.1:29536</URL><Bus name="can0"/></CANBeacon>`
fn parse_beacon(text: &str) -> Option<Vec<Detected>> {
    let attribute = |element: &str| {
        let (_, value) = element.split_once("name=\"")?;
        Some(value.split_once('"')?.0.to_owned())
    };
    let (_, beacon) = text.split_once("<CANBeacon")?;
    let (head, body) = beacon.split_once('>')?;
    let server = attribute(head).unwrap_or_default();
    let (_, url) = body.split_once("<URL>")?;
    let (url, _) = url.split_once("</URL>")?;
    let (host, port) = url
        .trim()
        .strip_prefix("can://")?
        .trim_end_matches('/')
        .rsplit_once(':')?;
    let port: u16 = port.parse().ok()?;
    let buses = body.split("<Bus").skip(1).filter_map(|bus| {
        let name = attribute(bus.split('>').next()?)?;
        let config = BusConfig::new("socketcand", name)
            .with_extra("host", host)
            .with_extra("port", i64::from(port));
        Some(Detected::new(config, format!("on the server {server}")))
    });
    Some(buses.collect())
}

/// A CAN interface of a socketcand server.
#[derive(Debug)]
pub struct SocketcandBus {
    info: BusInfo,
    /// Locked for each whole command.
    writer: Mutex<TcpStream>,
    /// The same connection, to shut it down while a send holds the lock.
    connection: TcpStream,
    queue: Arc<Queue>,
    filters: SoftwareFilters,
    thread: Option<JoinHandle<()>>,
}

impl SocketcandBus {
    /// Connects to a server and opens a CAN interface there.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Initialization`] if the server can't be reached or refuses.
    pub fn open(config: &SocketcandConfig) -> Result<Self> {
        let channel = config.channel.as_str();
        if channel.is_empty() || channel.contains(|c: char| c.is_whitespace() || "<>".contains(c)) {
            return Err(Error::new(
                ErrorKind::InvalidInput,
                format!("socketcand needs a CAN interface of the server, not `{channel}`"),
            ));
        }
        let server = format!("{}:{}", config.host, config.port);
        let failed = |doing: &str, e: io::Error| {
            Error::new(
                ErrorKind::Initialization,
                format!("{doing} socketcand at {server} failed: {e}"),
            )
            .with_source(e)
        };
        let stream = connect(config).map_err(|e| failed("connecting to", e))?;
        let mut elements = Elements::new(stream);
        handshake(&mut elements, channel).map_err(|e| failed("opening the bus on", e))?;

        let clone = || elements.stream.try_clone();
        let writer = clone().map_err(|e| failed("using", e))?;
        let connection = clone().map_err(|e| failed("using", e))?;
        let queue = Arc::new(Queue::new("socketcand"));
        let thread = thread::Builder::new()
            .name("canbus-socketcand".into())
            .spawn({
                let (queue, channel) = (Arc::clone(&queue), Channel::from(channel));
                move || {
                    let why = receive(&mut elements, &queue, &channel);
                    queue.close(why);
                }
            })
            .map_err(|e| failed("receiving from", e))?;

        let protocol = if config.fd {
            Protocol::Fd
        } else {
            Protocol::Classic
        };
        let mut capabilities = Capabilities::ERROR_FRAMES;
        capabilities.set(Capabilities::FD, config.fd);
        Ok(Self {
            info: BusInfo::new("socketcand", channel, protocol).with_capabilities(capabilities),
            writer: Mutex::new(writer),
            connection,
            queue,
            filters: SoftwareFilters::new(),
            thread: Some(thread),
        })
    }
}

impl Drop for SocketcandBus {
    fn drop(&mut self) {
        // Ends the thread's read.
        let _ = self.connection.shutdown(Shutdown::Both);
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

impl Bus for SocketcandBus {
    fn info(&self) -> &BusInfo {
        &self.info
    }

    fn send(&self, frame: &Frame, timeout: Option<Duration>) -> Result<()> {
        self.info.check_send(frame)?;
        let command = encode(frame).ok_or_else(|| {
            Error::new(
                ErrorKind::Unsupported,
                "socketcand can only send data and CAN FD frames",
            )
        })?;
        self.queue.check_open()?;
        let mut writer = lock(&self.writer);
        write_command(&mut *writer, command.as_bytes(), timeout).map_err(|e| {
            if is_timeout(&e) {
                return Error::new(ErrorKind::Timeout, "the connection to socketcand is stuck");
            }
            let why = format!("the connection to socketcand broke: {e}");
            self.queue.close(why.clone());
            let _ = self.connection.shutdown(Shutdown::Both);
            Error::new(ErrorKind::Closed, why).with_source(e)
        })
    }

    fn recv(&self, timeout: Option<Duration>) -> Result<Option<Message>> {
        self.filters.recv(timeout, |t| self.queue.pop(t))
    }

    fn recv_batch(
        &self,
        messages: &mut Vec<Message>,
        max: usize,
        timeout: Option<Duration>,
    ) -> Result<usize> {
        self.filters
            .recv_batch(messages, max, timeout, |m, max, t| {
                self.queue.pop_batch(m, max, t)
            })
    }

    fn stats(&self) -> Result<BusStats> {
        Ok(self.queue.stats())
    }

    fn set_filters(&self, filters: &[Filter]) -> Result<()> {
        self.filters.set(filters, false);
        Ok(())
    }
}

fn connect(config: &SocketcandConfig) -> io::Result<TcpStream> {
    let mut last = None;
    for address in (config.host.as_str(), config.port).to_socket_addrs()? {
        match TcpStream::connect_timeout(&address, OPEN_TIMEOUT) {
            Ok(stream) => {
                stream.set_nodelay(true)?;
                return Ok(stream);
            }
            Err(e) => last = Some(e),
        }
    }
    Err(last.unwrap_or_else(|| io::Error::new(io::ErrorKind::NotFound, "no such host")))
}

/// Opens the CAN interface and switches to raw mode, where every frame is reported.
fn handshake(elements: &mut Elements<TcpStream>, channel: &str) -> io::Result<()> {
    elements.stream.set_read_timeout(Some(OPEN_TIMEOUT))?;
    elements.stream.set_write_timeout(Some(OPEN_TIMEOUT))?;
    let mut expect = |command: &str, answer: &str| {
        elements.stream.write_all(command.as_bytes())?;
        let got = elements.next()?.ok_or_else(|| {
            // This is all it does about an interface it doesn't offer.
            io::Error::new(
                io::ErrorKind::ConnectionAborted,
                format!("the server closed the connection; does it offer {channel}?"),
            )
        })?;
        if got == answer {
            return Ok(());
        }
        Err(io::Error::other(format!("the server answered `{got}`")))
    };
    expect("", "hi")?;
    expect(&format!("< open {channel} >"), "ok")?;
    expect("< rawmode >", "ok")?;
    elements.stream.set_read_timeout(None)
}

/// Queues what arrives until the connection closes, and returns why it did.
fn receive(elements: &mut Elements<TcpStream>, queue: &Queue, channel: &Channel) -> String {
    loop {
        match elements.next() {
            Ok(Some(element)) => match parse(&element) {
                Some(msg) => queue.push(msg.with_channel(channel.clone())),
                None => log::warn!("socketcand: ignored `{element}` from the server"),
            },
            Ok(None) => return "socketcand closed the connection".into(),
            Err(e) => return format!("the connection to socketcand broke: {e}"),
        }
    }
}

/// Splits what the server sends into its `< … >` elements.
#[derive(Debug)]
struct Elements<S> {
    stream: S,
    buffer: Vec<u8>,
}

impl<S: Read> Elements<S> {
    fn new(stream: S) -> Self {
        Self {
            stream,
            buffer: Vec::new(),
        }
    }

    /// The next element without its brackets; `None` when the connection is closed.
    fn next(&mut self) -> io::Result<Option<String>> {
        loop {
            if let Some(end) = self.buffer.iter().position(|&b| b == b'>') {
                let element: Vec<u8> = self.buffer.drain(..=end).collect();
                let start = element
                    .iter()
                    .rposition(|&b| b == b'<')
                    .map_or(0, |i| i + 1);
                let text = String::from_utf8_lossy(&element[start..end]);
                return Ok(Some(text.trim().to_owned()));
            }
            if self.buffer.len() > MAX_ELEMENT {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    "this is not socketcand's protocol",
                ));
            }
            let mut chunk = [0; 4096];
            match self.stream.read(&mut chunk) {
                Ok(0) => return Ok(None),
                Ok(n) => self.buffer.extend_from_slice(&chunk[..n]),
                Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
                Err(e) => return Err(e),
            }
        }
    }
}

/// The command that sends a frame, if there is one.
fn encode(frame: &Frame) -> Option<String> {
    // The number of digits tells the server the format.
    let digits = |id: Id| {
        if id.is_extended() {
            format!("{:08X}", id.as_raw())
        } else {
            format!("{:03X}", id.as_raw())
        }
    };
    let mut command = match frame {
        Frame::Data(f) => format!("< send {} {} ", digits(f.id()), f.len()),
        Frame::Fd(f) => {
            let flags = u8::from(f.brs()) | u8::from(f.esi()) << 1;
            format!("< fdsend {} {flags:02X} {} ", digits(f.id()), f.len())
        }
        _ => return None,
    };
    for byte in frame.data() {
        let _ = write!(command, "{byte:02x} ");
    }
    command.push('>');
    Some(command)
}

/// The message in an element that reports a frame or an error.
fn parse(element: &str) -> Option<Message> {
    let mut words = element.split_ascii_whitespace();
    let kind = words.next()?;
    let digits = words.next()?;
    let raw = u32::from_str_radix(digits, 16).ok()?;
    if kind == "error" {
        let timestamp = parse_timestamp(words.next()?)?;
        let error = ErrorFrame::from_linux(raw, [0; 8]);
        return Some(Message::new(error.into(), timestamp));
    }
    let id = if digits.len() > 3 {
        id::extended(raw)
    } else {
        id::standard(u16::try_from(raw).ok()?)
    }
    .ok()?;
    let flags = match kind {
        "frame" => None,
        "fdframe" => Some(u8::from_str_radix(words.next()?, 16).ok()?),
        _ => return None,
    };
    let timestamp = parse_timestamp(words.next()?)?;
    let data = parse_hex(words)?;
    let frame: Frame = match flags {
        None => DataFrame::new(id, &data).ok()?.into(),
        Some(flags) => FdFrame::new(id, &data)
            .ok()?
            .with_brs(flags & 1 != 0)
            .with_esi(flags & 2 != 0)
            .into(),
    };
    Some(Message::new(frame, timestamp))
}

/// Pairs of hex digits, with or without spaces between them.
fn parse_hex<'a>(words: impl Iterator<Item = &'a str>) -> Option<Vec<u8>> {
    let digits: Vec<u8> = words
        .flat_map(str::chars)
        .map(|c| c.to_digit(16).and_then(|d| u8::try_from(d).ok()))
        .collect::<Option<_>>()?;
    let pairs = digits.chunks_exact(2);
    pairs
        .remainder()
        .is_empty()
        .then(|| pairs.map(|p| p[0] << 4 | p[1]).collect())
}

/// Seconds with a fraction, read exactly: an `f64` would round it.
fn parse_timestamp(text: &str) -> Option<Timestamp> {
    let (secs, fraction) = text.split_once('.').unwrap_or((text, "0"));
    if fraction.is_empty() || fraction.len() > 9 {
        return None;
    }
    let scale = 10u64.pow(9 - u32::try_from(fraction.len()).ok()?);
    let nanos = fraction.parse::<u64>().ok()? * scale;
    let total = secs
        .parse::<u64>()
        .ok()?
        .checked_mul(1_000_000_000)?
        .checked_add(nanos)?;
    Some(Timestamp::from_nanos(total, TimestampSource::Driver))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{ErrorClass, RemoteFrame};

    #[test]
    fn commands() {
        let (std, ext) = (id::standard(0x12).unwrap(), id::extended(0x12).unwrap());
        let command = |f: Frame| encode(&f).unwrap();
        assert_eq!(
            command(DataFrame::new(std, &[1, 0xAB]).unwrap().into()),
            "< send 012 2 01 ab >"
        );
        assert_eq!(
            command(DataFrame::new(ext, &[]).unwrap().into()),
            "< send 00000012 0 >"
        );
        let fd = FdFrame::new(std, &[7]).unwrap().with_brs(true);
        assert_eq!(command(fd.into()), "< fdsend 012 01 1 07 >");
        assert!(encode(&RemoteFrame::new(std, 1).unwrap().into()).is_none());
    }

    #[test]
    fn elements() {
        let msg = parse("frame 123 23.424242 1A220344").unwrap();
        let id = id::standard(0x123).unwrap();
        let frame = DataFrame::new(id, &[0x1A, 0x22, 0x03, 0x44]).unwrap();
        assert_eq!(msg.frame, frame.into());
        assert_eq!(msg.timestamp.as_nanos(), 23_424_242_000);
        // As older versions send it.
        let spaced = parse("frame 123 23.424242 1A 22 03 44").unwrap();
        assert_eq!(spaced, msg);

        let msg = parse("fdframe 18DAF110 03 1.5 000102030405060708090A0B").unwrap();
        let Frame::Fd(fd) = msg.frame else {
            panic!("not an FD frame")
        };
        assert!(fd.id().is_extended() && fd.brs() && fd.esi());
        assert_eq!((fd.len(), msg.timestamp.as_nanos()), (12, 1_500_000_000));

        let Frame::Error(e) = parse("error 040 1.0").unwrap().frame else {
            panic!("not an error frame")
        };
        assert_eq!(e.class, ErrorClass::BUS_OFF);

        for bad in [
            "",
            "ok",
            "error unknown command",
            "frame 123",
            "frame 800 1.0 00",
            "frame 123 1.0 0",
            "frame 123 1.0 zz",
            "frame 123 1. 00",
            "frame 123 1.0 000102030405060708",
        ] {
            assert!(parse(bad).is_none(), "{bad}");
        }
    }

    #[test]
    fn servers_report_themselves() {
        let beacon = "<CANBeacon name=\"pi\" type=\"SocketCAN\" description=\"socketcand\">\n\
             <URL>can://10.0.0.1:28600</URL><Bus name=\"can0\"/><Bus name=\"vcan1\"/></CANBeacon>";
        let input = UdpSocket::bind("127.0.0.1:0").unwrap();
        let output = UdpSocket::bind("127.0.0.1:0").unwrap();
        output.connect(input.local_addr().unwrap()).unwrap();
        for datagram in ["nonsense", "<CANBeacon", beacon, beacon] {
            output.send(datagram.as_bytes()).unwrap();
        }
        let found = listen(&input, Instant::now() + Duration::from_millis(200)).unwrap();
        let channels: Vec<&str> = found.iter().map(|d| d.config.channel.as_str()).collect();
        assert_eq!(channels, ["can0", "vcan1"]);
        let config = SocketcandConfig::try_from(&found[1].config).unwrap();
        assert_eq!((config.host.as_str(), config.port), ("10.0.0.1", 28600));
        for end in 0..beacon.len() {
            let _ = parse_beacon(&beacon[..end]);
        }
    }

    #[test]
    fn elements_are_split_anywhere() {
        /// Returns one byte at a time.
        struct Slow(&'static [u8]);
        impl Read for Slow {
            fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
                let n = usize::from(!self.0.is_empty());
                buf[..n].copy_from_slice(&self.0[..n]);
                self.0 = &self.0[n..];
                Ok(n)
            }
        }
        let mut elements = Elements::new(Slow(b"< hi >< ok >junk< a b >< cut"));
        for want in [Some("hi"), Some("ok"), Some("a b"), None] {
            assert_eq!(elements.next().unwrap().as_deref(), want);
        }
        let mut endless = Elements::new(io::repeat(b'x'));
        assert!(endless.next().is_err());
    }
}
