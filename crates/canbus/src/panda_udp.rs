//! The CAN stream that comma.ai's original (white) panda sends over Wi-Fi.
//!
//! The interface name is `panda_udp`. The channel is the panda's address, or empty for
//! 192.168.0.10, which it has in its own network. The port (1338) and a bus can follow:
//! `192.168.0.10:1338@1`. Without a bus, all of them are received, each message with its bus
//! as the channel.
//!
//! - **It only receives:** sending is [`ErrorKind::Unsupported`]. The bitrate is what the
//!   panda is set to.
//! - **Classic CAN only,** and the times are those of arrival.
//! - **No answer is no error,** as a panda on a quiet bus sends nothing either.
//! - **Own messages** are those the panda sent for someone else.
//!
//! The protocol was part of the panda's firmware until 2020: any datagram asks for the stream
//! for some seconds.

use std::io;
use std::net::{IpAddr, Ipv4Addr, SocketAddr, ToSocketAddrs, UdpSocket};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use crate::detect::{DetectOptions, Detected};
use crate::udp;
use crate::wire::{Queue, is_timeout};
use crate::{
    Bus, BusConfig, BusInfo, BusStats, Capabilities, DataFrame, Direction, Error, ErrorKind,
    Filter, Frame, Message, Options, Protocol, Result, SoftwareFilters, Timestamp, id,
};

const NAME: &str = "panda_udp";
const DEFAULT_HOST: Ipv4Addr = Ipv4Addr::new(192, 168, 0, 10);
const DEFAULT_PORT: u16 = 1338;
/// How often to ask for the stream, which the panda sends for 5 s then.
const ASK_EVERY: Duration = Duration::from_secs(1);
const READ_TIMEOUT: Duration = Duration::from_millis(50);
const RECORD: usize = 16;
const MAX_DATAGRAM: usize = 512 * RECORD;

/// How to open a [`PandaUdpBus`].
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct PandaUdpConfig {
    /// The panda's name or address.
    pub host: String,
    /// Its port.
    pub port: u16,
    /// Which of its buses to receive, or `None` for all.
    pub bus: Option<u8>,
    /// Whether to receive what the panda sends.
    pub receive_own_messages: bool,
}

impl PandaUdpConfig {
    /// All buses of a panda, on the default port.
    pub fn new(host: impl Into<String>) -> Self {
        Self {
            host: host.into(),
            port: DEFAULT_PORT,
            bus: None,
            receive_own_messages: false,
        }
    }
}

impl TryFrom<&BusConfig> for PandaUdpConfig {
    type Error = Error;

    fn try_from(config: &BusConfig) -> Result<Self> {
        let text = config.channel.trim();
        let invalid = || {
            let message = format!("{NAME}: `{text}` is not ADDRESS[:PORT][@BUS]");
            Error::new(ErrorKind::InvalidInput, message)
        };
        if config.is_fd() {
            let message = format!("{NAME}: the panda only sends classic CAN");
            return Err(Error::new(ErrorKind::Unsupported, message));
        }
        let (address, bus) = match text.rsplit_once('@') {
            Some((address, bus)) => (address, Some(bus.parse().map_err(|_| invalid())?)),
            None => (text, None),
        };
        let (host, port) = match address.rsplit_once(':') {
            Some((host, port)) => (host, port.parse().map_err(|_| invalid())?),
            None => (address, DEFAULT_PORT),
        };
        if config.nominal_bitrate().is_some() {
            log::warn!("{NAME}: the panda keeps its bitrate; the one given is ignored");
        }
        Options::new(config).finish();
        let default = DEFAULT_HOST.to_string();
        Ok(Self {
            port,
            bus,
            receive_own_messages: config.receive_own_messages,
            ..Self::new(if host.is_empty() { &default } else { host })
        })
    }
}

/// The registry's entry point.
pub(crate) fn open(config: &BusConfig) -> Result<Box<dyn Bus>> {
    Ok(Box::new(PandaUdpBus::open(&config.try_into()?)?))
}

/// The panda's own network can be recognised by its addresses, although others have them
/// too. Nothing is sent.
#[allow(clippy::unnecessary_wraps)] // as every backend's
pub(crate) fn detect(_: &DetectOptions) -> Result<Vec<Detected>> {
    let address = || {
        let socket = UdpSocket::bind((Ipv4Addr::UNSPECIFIED, 0)).ok()?;
        socket.connect((DEFAULT_HOST, DEFAULT_PORT)).ok()?;
        Some(socket.local_addr().ok()?.ip())
    };
    let Some(IpAddr::V4(address)) = address() else {
        return Ok(Vec::new());
    };
    if address == DEFAULT_HOST || address.octets()[..3] != DEFAULT_HOST.octets()[..3] {
        return Ok(Vec::new());
    }
    let config = BusConfig::new(NAME, DEFAULT_HOST.to_string());
    let detected = Detected::new(config, "white panda, if this is its Wi-Fi network");
    Ok(vec![detected.with_hint(
        "only guessed from this computer's address; many networks have such",
    )])
}

/// The CAN stream of a panda.
#[derive(Debug)]
pub struct PandaUdpBus {
    info: BusInfo,
    queue: Arc<Queue>,
    filters: SoftwareFilters,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl PandaUdpBus {
    /// Starts to ask for the stream.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Initialization`] if there is no way to the address. That there is no
    /// panda isn't noticed.
    pub fn open(config: &PandaUdpConfig) -> Result<Self> {
        let failed = |e: io::Error| {
            let message = format!("{NAME}: can't reach {}:{}: {e}", config.host, config.port);
            Error::new(ErrorKind::Initialization, message).with_source(e)
        };
        let address = (config.host.as_str(), config.port)
            .to_socket_addrs()
            .map_err(failed)?
            .find(SocketAddr::is_ipv4)
            .ok_or_else(|| failed(io::Error::new(io::ErrorKind::NotFound, "no such address")))?;
        let socket = UdpSocket::bind((Ipv4Addr::UNSPECIFIED, 0)).map_err(failed)?;
        // Then only the panda's datagrams are received.
        socket.connect(address).map_err(failed)?;
        udp::set_timeout(&socket, READ_TIMEOUT).map_err(failed)?;
        socket.send(b"hello").map_err(failed)?;
        let queue = Arc::new(Queue::new(NAME));
        let stop = Arc::<AtomicBool>::default();
        let receiver = Receiver {
            socket,
            bus: config.bus,
            own_messages: config.receive_own_messages,
            queue: Arc::clone(&queue),
            stop: Arc::clone(&stop),
        };
        let thread = thread::Builder::new()
            .name("canbus-panda-udp".into())
            .spawn(move || receiver.run())
            .map_err(failed)?;
        let channel = match config.bus {
            Some(bus) => format!("{address}@{bus}"),
            None => address.to_string(),
        };
        Ok(Self {
            info: BusInfo::new(NAME, channel, Protocol::Classic)
                .with_capabilities(Capabilities::OWN_MESSAGES)
                .with_device("panda (Wi-Fi, receives only)"),
            queue,
            filters: SoftwareFilters::new(),
            stop,
            thread: Some(thread),
        })
    }
}

impl Drop for PandaUdpBus {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

impl Bus for PandaUdpBus {
    fn info(&self) -> &BusInfo {
        &self.info
    }

    fn send(&self, _frame: &Frame, _timeout: Option<Duration>) -> Result<()> {
        Err(Error::new(
            ErrorKind::Unsupported,
            "a panda can't send what it gets over Wi-Fi; connect it by USB",
        ))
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

struct Receiver {
    socket: UdpSocket,
    bus: Option<u8>,
    own_messages: bool,
    queue: Arc<Queue>,
    stop: Arc<AtomicBool>,
}

impl Receiver {
    fn run(&self) {
        let mut buffer = vec![0; MAX_DATAGRAM];
        let mut asked = Instant::now();
        let mut refused = false;
        while !self.stop.load(Ordering::Relaxed) {
            if asked.elapsed() >= ASK_EVERY {
                asked = Instant::now();
                // It may be starting, or out of reach for a moment, so this goes on.
                if let Err(e) = self.socket.send(b"hello") {
                    log::debug!("{NAME}: asking for the stream failed: {e}");
                }
            }
            let received = udp::readable(&self.socket, READ_TIMEOUT)
                .and_then(|()| self.socket.recv(&mut buffer));
            let len = match received {
                Ok(len) => len,
                Err(e) if is_timeout(&e) => continue,
                Err(e) => {
                    if !std::mem::replace(&mut refused, true) {
                        log::warn!("{NAME}: no stream: {e}; is it a white panda?");
                    }
                    thread::sleep(READ_TIMEOUT);
                    continue;
                }
            };
            let now = Timestamp::now();
            for record in buffer[..len].chunks_exact(RECORD).filter_map(decode) {
                let wanted = self.bus.is_none_or(|bus| bus == record.bus);
                if !wanted || (record.sent && !self.own_messages) {
                    continue;
                }
                let msg = Message::new(record.frame, now).with_channel(u32::from(record.bus));
                self.queue.push(if record.sent {
                    msg.with_direction(Direction::Tx)
                } else {
                    msg
                });
            }
        }
    }
}

#[derive(Debug, PartialEq)]
struct Record {
    frame: Frame,
    bus: u8,
    /// By the panda.
    sent: bool,
}

/// The layout is that of the registers of the panda's CAN controller.
fn decode(bytes: &[u8]) -> Option<Record> {
    const SENT: u8 = 0x80;
    let word = |at: usize| Some(u32::from_le_bytes(*bytes.get(at..)?.first_chunk()?));
    let (first, second) = (word(0)?, word(4)?);
    let id = if first & 4 != 0 {
        id::extended(first >> 3).ok()?
    } else {
        id::standard(u16::try_from(first >> 21).ok()?).ok()?
    };
    let len = (second & 0xF) as usize;
    let data = bytes.get(8..8 + len.min(8))?;
    let [_, bus, ..] = (second << 4).to_le_bytes();
    (len <= 8).then_some(Record {
        frame: DataFrame::new(id, data).ok()?.into(),
        bus: bus & !SENT,
        sent: bus & SENT != 0,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn record(id: u32, extended: bool, bus: u32, data: &[u8]) -> Vec<u8> {
        let first = if extended { id << 3 | 4 } else { id << 21 };
        let second = u32::try_from(data.len()).unwrap() | bus << 4 | 0xABCD << 16;
        let mut bytes = first.to_le_bytes().to_vec();
        bytes.extend(second.to_le_bytes());
        bytes.extend(data);
        bytes.resize(RECORD, 0);
        bytes
    }

    fn channel(text: &str) -> Result<PandaUdpConfig> {
        PandaUdpConfig::try_from(&BusConfig::new(NAME, text))
    }

    #[test]
    fn channels() {
        let parts = |text| channel(text).map(|c| (c.host, c.port, c.bus)).unwrap();
        assert_eq!(parts(""), ("192.168.0.10".into(), 1338, None));
        assert_eq!(parts("@2"), ("192.168.0.10".into(), 1338, Some(2)));
        assert_eq!(parts("panda:5000@1"), ("panda".into(), 5000, Some(1)));
        for bad in ["a:b", "a@b", "a@"] {
            assert!(channel(bad).is_err(), "{bad}");
        }
    }

    #[test]
    fn records() {
        let got = decode(&record(0x1234_5678, true, 0x81, &[1, 2])).unwrap();
        let want = DataFrame::new(id::extended(0x1234_5678).unwrap(), &[1, 2]).unwrap();
        assert_eq!((got.frame, got.bus, got.sent), (want.into(), 1, true));
        let mut long = record(0x123, false, 0, &[0; 8]);
        long[4] = 9;
        assert_eq!(decode(&long), None);
    }

    #[test]
    fn receives_the_stream() {
        let panda = UdpSocket::bind("127.0.0.1:0").unwrap();
        panda
            .set_read_timeout(Some(Duration::from_secs(5)))
            .unwrap();
        let port = panda.local_addr().unwrap().port();
        let open = |bus: &str, own| {
            let config = channel(&format!("127.0.0.1:{port}{bus}")).unwrap();
            let bus = PandaUdpBus::open(&PandaUdpConfig {
                receive_own_messages: own,
                ..config
            });
            let mut hello = [0; 10];
            let (len, address) = panda.recv_from(&mut hello).unwrap();
            assert_eq!(&hello[..len], b"hello");
            (bus.unwrap(), address)
        };
        let mut datagram = record(0x100, false, 0, &[1]);
        datagram.extend(record(0x101, false, 0x81, &[2]));
        datagram.extend(record(0x102, false, 1, &[3; 8]));
        datagram.extend([0; 7]); // half a record

        let ids = |bus: &PandaUdpBus, count: usize| {
            let mut all = Vec::new();
            for _ in 0..count {
                let msg = bus.recv(Some(Duration::from_secs(2))).unwrap().unwrap();
                let id = canbus_core::IdExt::as_raw(&msg.frame.id().unwrap());
                all.push((id, msg.channel, msg.direction));
            }
            assert!(bus.recv(Some(Duration::from_millis(50))).unwrap().is_none());
            all
        };
        let (all, address) = open("", true);
        panda.send_to(&datagram, address).unwrap();
        let want = [
            (0x100, Some(0.into()), Direction::Rx),
            (0x101, Some(1.into()), Direction::Tx),
            (0x102, Some(1.into()), Direction::Rx),
        ];
        assert_eq!(ids(&all, 3), want);
        let frame = DataFrame::new(id::standard(1).unwrap(), &[])
            .unwrap()
            .into();
        let error = all.send(&frame, None).unwrap_err();
        assert_eq!(error.kind(), ErrorKind::Unsupported);
        drop(all);

        let (one, address) = open("@1", false);
        panda.send_to(&datagram, address).unwrap();
        assert_eq!(ids(&one, 1), want[2..]);
        // It goes on asking. Those of the bus before may still be there.
        let asked = (0..5).any(|_| {
            let from = panda.recv_from(&mut [0; 10]).unwrap().1;
            from == address
        });
        assert!(asked);
    }
}
