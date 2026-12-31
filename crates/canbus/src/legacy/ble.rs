//! Adapters with Bluetooth Low Energy (BLE), which have a GATT service in place of a serial
//! port: one characteristic takes the commands, and one notifies of the answers.
//!
//! Ported from `CANExplorer`'s `elm327_ble.py`, whose table of known services comes from
//! `ha-elm327-ble` (MIT), with these differences:
//!
//! - Services that every device has are not taken for the adapter's.
//! - Always 20 bytes are written at once, which every device takes. Commands are short, and
//!   what the operating systems say about the size is not reliable.

use std::collections::VecDeque;
use std::future::Future;
use std::io;
use std::sync::mpsc::{Receiver, RecvTimeoutError, Sender, channel};
use std::time::{Duration, Instant};

use btleplug::api::{
    Central as _, CentralEvent, CentralState, CharPropFlags, Manager as _, Peripheral as _,
    PeripheralProperties, ScanFilter, WriteType,
};
use btleplug::platform;
use futures_util::{StreamExt as _, future, stream};
use tokio::runtime::Runtime;

use super::Transport;
use crate::detect::Detected;
use crate::serial::Port;
use crate::{BusConfig, Error, ErrorKind, Result};

/// What the smallest packet has room for.
const CHUNK: usize = 20;
/// How long the adapter is looked for, and then how long connecting may take.
const FIND_TIMEOUT: Duration = Duration::from_secs(20);
const CONNECT_TIMEOUT: Duration = Duration::from_secs(20);
/// For listing the services, writing and everything else.
const TIMEOUT: Duration = Duration::from_secs(10);
/// How long detecting listens for adapters.
const SCAN_TIME: Duration = Duration::from_secs(5);
const POLL: Duration = Duration::from_millis(200);

/// Known services, with the characteristics that notify and that are written.
const LAYOUTS: [[u16; 3]; 3] = [
    // The most common one, such as Veepeak's
    [0xFFF0, 0xFFF1, 0xFFF2],
    // Modules in the manner of the HM-10
    [0xFFE0, 0xFFE1, 0xFFE1],
    [0x18F0, 0x18F1, 0x18F2],
];
/// Generic access, generic attribute, and device information.
const NOT_THE_ADAPTER: [u16; 3] = [0x1800, 0x1801, 0x180A];
/// In the names of adapters, in lower case.
const NAMES: [&str; 5] = ["obd", "elm", "vlink", "v-link", "veepeak"];

/// The full UUID of a short one.
const fn uuid(short: u32) -> u128 {
    ((short as u128) << 96) | 0x0000_0000_0000_1000_8000_0080_5F9B_34FB
}

/// Parses a UUID of 4, 8 or 32 digits.
fn parse_uuid(text: &str) -> Option<u128> {
    if !text.bytes().all(|b| b.is_ascii_hexdigit() || b == b'-') {
        return None;
    }
    match text.len() {
        4 | 8 => u32::from_str_radix(text, 16).ok().map(uuid),
        36 => {
            let groups: Vec<_> = text.split('-').map(str::len).collect();
            let digits = text.replace('-', "");
            (groups == [8, 4, 4, 4, 12]).then(|| u128::from_str_radix(&digits, 16).ok())?
        }
        _ => None,
    }
}

/// What comes after `ble://`.
#[derive(Debug, PartialEq, Eq)]
struct Target {
    /// The address, the identifier that macOS gives, or the name.
    device: String,
    /// The characteristics that notify and that are written, if they are given.
    characteristics: Option<(u128, u128)>,
}

impl Target {
    fn parse(text: &str) -> std::result::Result<Self, String> {
        let (device, query) = text.split_once('?').unwrap_or((text, ""));
        let device = device.trim().trim_end_matches('/');
        if device.is_empty() {
            return Err("give the adapter's address or name, as in ble://OBDII".into());
        }
        let (mut notify, mut write) = (None, None);
        for option in query.split('&').filter(|o| !o.is_empty()) {
            let (name, value) = option.split_once('=').unwrap_or((option, ""));
            let place = match name {
                "notify" => &mut notify,
                "write" => &mut write,
                _ => return Err(format!("`{name}` is neither `notify` nor `write`")),
            };
            *place = Some(parse_uuid(value).ok_or_else(|| format!("`{value}` is not a UUID"))?);
        }
        let characteristics = match (notify, write) {
            (Some(notify), Some(write)) => Some((notify, write)),
            (None, None) => None,
            _ => return Err("`notify` and `write` need each other".into()),
        };
        Ok(Self {
            device: device.to_owned(),
            characteristics,
        })
    }

    /// Whether this is what is meant, which has these addresses and names.
    fn is(&self, known_as: &[Option<String>]) -> bool {
        let mut known_as = known_as.iter().flatten();
        known_as.any(|name| name.trim().eq_ignore_ascii_case(&self.device))
    }
}

/// A characteristic, and what it can do.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Characteristic {
    service: u128,
    uuid: u128,
    notifies: bool,
    /// With a response.
    writes: bool,
    writes_without_response: bool,
}

/// Those that notify and that are written.
fn choose(
    all: &[Characteristic],
    wanted: Option<(u128, u128)>,
) -> std::result::Result<(Characteristic, Characteristic), String> {
    if let Some((notify, write)) = wanted {
        let find = |uuid| {
            let found = all.iter().find(|c| c.uuid == uuid).copied();
            found.ok_or_else(|| format!("it has no characteristic {uuid:032x}"))
        };
        return Ok((find(notify)?, find(write)?));
    }
    for [service, notify, write] in LAYOUTS.map(|layout| layout.map(|short| uuid(short.into()))) {
        let find = |uuid| {
            let mut all = all.iter();
            all.find(|c| (c.service, c.uuid) == (service, uuid))
                .copied()
        };
        if let (Some(notify), Some(write)) = (find(notify), find(write)) {
            return Ok((notify, write));
        }
    }
    for notify in all.iter().filter(|c| c.notifies) {
        if NOT_THE_ADAPTER
            .map(|s| uuid(s.into()))
            .contains(&notify.service)
        {
            continue;
        }
        let mut of_service = all.iter().filter(|c| c.service == notify.service);
        if let Some(write) = of_service.find(|c| c.writes || c.writes_without_response) {
            return Ok((*notify, *write));
        }
    }
    Err("it has no service to write to and be notified by, so it may not be an adapter".into())
}

/// Whether something in range looks like an adapter.
fn is_adapter(name: Option<&str>, mut services: impl Iterator<Item = u128>) -> bool {
    let name = name.unwrap_or_default().to_lowercase();
    NAMES.iter().any(|hint| name.contains(hint))
        || services.any(|service| LAYOUTS.iter().any(|l| uuid(l[0].into()) == service))
}

/// A connected device. A simulated one takes its place in tests.
trait Device: Send {
    fn characteristics(&self) -> Vec<Characteristic>;

    /// Sends on what a characteristic notifies. The sender is dropped when the connection is
    /// lost.
    fn subscribe(&mut self, to: &Characteristic, incoming: Sender<Vec<u8>>) -> io::Result<()>;

    /// Writes up to [`CHUNK`] bytes.
    fn write(&mut self, to: &Characteristic, bytes: &[u8], response: bool) -> io::Result<()>;
}

/// The two characteristics as something like a serial port.
struct Ble<D> {
    device: D,
    write: Characteristic,
    incoming: Receiver<Vec<u8>>,
    /// Received, but not read yet.
    rest: VecDeque<u8>,
}

impl<D: Device> Ble<D> {
    fn new(mut device: D, wanted: Option<(u128, u128)>) -> std::result::Result<Self, String> {
        let (notify, write) = choose(&device.characteristics(), wanted)?;
        let (sender, incoming) = channel();
        let subscribed = device.subscribe(&notify, sender);
        subscribed.map_err(|e| format!("can't receive from it: {e}"))?;
        Ok(Self {
            device,
            write,
            incoming,
            rest: VecDeque::new(),
        })
    }
}

impl<D: Device> Transport for Ble<D> {
    fn read(&mut self, bytes: &mut [u8], timeout: Duration) -> io::Result<usize> {
        let deadline = Instant::now() + timeout;
        while self.rest.is_empty() {
            let left = deadline.saturating_duration_since(Instant::now());
            match self.incoming.recv_timeout(left) {
                Ok(received) => self.rest.extend(received),
                Err(RecvTimeoutError::Timeout) => return Err(io::ErrorKind::TimedOut.into()),
                Err(RecvTimeoutError::Disconnected) => return Ok(0),
            }
        }
        io::Read::read(&mut self.rest, bytes)
    }

    fn write(&mut self, bytes: &[u8]) -> io::Result<()> {
        // Without waiting for responses, if possible.
        let response = !self.write.writes_without_response;
        for chunk in bytes.chunks(CHUNK) {
            self.device.write(&self.write, chunk, response)?;
        }
        Ok(())
    }
}

/// Runs btleplug, which is async, on a thread of its own. So this also works inside of async
/// programs.
struct Background(Option<Runtime>);

impl Background {
    fn start() -> io::Result<Self> {
        let runtime = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(1)
            .thread_name("canbus-ble")
            .enable_all()
            .build()?;
        Ok(Self(Some(runtime)))
    }

    /// Waits for something, but not for longer than the timeout.
    fn run<T: Send + 'static>(
        &self,
        timeout: Duration,
        task: impl Future<Output = btleplug::Result<T>> + Send + 'static,
    ) -> btleplug::Result<T> {
        let (sender, result) = channel();
        if let Some(runtime) = &self.0 {
            runtime.spawn(async move {
                let task = tokio::time::timeout(timeout, task).await;
                let _ = sender.send(task.unwrap_or(Err(btleplug::Error::TimedOut(timeout))));
            });
        }
        // Only fails if btleplug panicked.
        let ended = || btleplug::Error::RuntimeError("it ended unexpectedly".into());
        result.recv().unwrap_or_else(|_| Err(ended()))
    }
}

impl Drop for Background {
    fn drop(&mut self) {
        if let Some(runtime) = self.0.take() {
            // Waiting for it is not allowed in async programs.
            runtime.shutdown_background();
        }
    }
}

/// A device that the operating system is connected to.
struct Connected {
    adapter: platform::Adapter,
    peripheral: platform::Peripheral,
    background: Background,
}

/// Starts looking for devices, with every Bluetooth adapter that is on.
async fn scan() -> btleplug::Result<Vec<platform::Adapter>> {
    let mut failed = btleplug::Error::NoAdapterAvailable;
    let mut scanning = Vec::new();
    for adapter in platform::Manager::new().await?.adapters().await? {
        // On Linux, btleplug would switch it on.
        if adapter.adapter_state().await? == CentralState::PoweredOff {
            failed = btleplug::Error::Other("Bluetooth is off".into());
            continue;
        }
        match adapter.start_scan(ScanFilter::default()).await {
            Ok(()) => scanning.push(adapter),
            Err(e) => failed = e,
        }
    }
    if scanning.is_empty() {
        return Err(failed);
    }
    Ok(scanning)
}

async fn stop_scan(adapters: &[platform::Adapter]) {
    for adapter in adapters {
        if let Err(e) = adapter.stop_scan().await {
            log::debug!("can't stop looking for Bluetooth devices: {e}");
        }
    }
}

/// Looks until the device is found or the time is up.
async fn find(
    target: &Target,
    adapters: &[platform::Adapter],
) -> btleplug::Result<(platform::Adapter, platform::Peripheral)> {
    let deadline = Instant::now() + FIND_TIMEOUT;
    while Instant::now() < deadline {
        for adapter in adapters {
            for peripheral in adapter.peripherals().await? {
                let address = peripheral.address().to_string();
                let mut known_as = vec![Some(address), Some(peripheral.id().to_string())];
                // Fails if the device was just forgotten.
                if let Ok(Some(properties)) = peripheral.properties().await {
                    known_as.push(properties.local_name);
                    known_as.push(properties.advertisement_name);
                }
                if target.is(&known_as) {
                    return Ok((adapter.clone(), peripheral));
                }
            }
        }
        tokio::time::sleep(POLL).await;
    }
    Err(btleplug::Error::DeviceNotFound)
}

/// Why a device can't be used.
enum Failure {
    /// `BlueZ` only connected to this address by classic Bluetooth, which these adapters have
    /// too, and then found nothing that it knows.
    #[cfg_attr(not(target_os = "linux"), allow(dead_code))]
    Classic {
        address: String,
        what: String,
    },
    Other(String),
}

impl From<btleplug::Error> for Failure {
    fn from(error: btleplug::Error) -> Self {
        Self::Other(match error {
            btleplug::Error::DeviceNotFound => "it is not in range, or is connected already".into(),
            btleplug::Error::NoAdapterAvailable => "this computer has no Bluetooth".into(),
            other => other.to_string(),
        })
    }
}

/// Whether `BlueZ` says that it tried classic Bluetooth.
fn is_classic(error: &btleplug::Error) -> bool {
    // The name of the error is only in this form.
    let error = format!("{error} {error:?}");
    error.contains("org.bluez.Error.BREDR") || error.contains("br-connection")
}

impl Connected {
    fn open(target: Target) -> std::result::Result<Self, Failure> {
        let background = Background::start().map_err(|e| Failure::Other(e.to_string()))?;
        let found = background.run(FIND_TIMEOUT + TIMEOUT, async move {
            let adapters = scan().await?;
            let found = find(&target, &adapters).await;
            // Some can't connect while they look for devices.
            stop_scan(&adapters).await;
            found
        });
        let (adapter, peripheral) = found?;
        // From here on, dropping it disconnects.
        let this = Self {
            adapter,
            peripheral,
            background,
        };
        let peripheral = this.peripheral.clone();
        let connected = this
            .background
            .run(CONNECT_TIMEOUT, async move { peripheral.connect().await });
        if let Err(e) = connected {
            if cfg!(target_os = "linux") && is_classic(&e) {
                let address = this.peripheral.address().to_string();
                let what = e.to_string();
                return Err(Failure::Classic { address, what });
            }
            return Err(e.into());
        }
        let peripheral = this.peripheral.clone();
        let services = async move { peripheral.discover_services().await };
        this.background.run(TIMEOUT, services)?;
        Ok(this)
    }

    fn find(&self, wanted: &Characteristic) -> io::Result<btleplug::api::Characteristic> {
        let all = self.peripheral.characteristics();
        let mut all = all.into_iter();
        all.find(|c| (c.service_uuid.as_u128(), c.uuid.as_u128()) == (wanted.service, wanted.uuid))
            .ok_or_else(|| io::ErrorKind::NotFound.into())
    }
}

impl Device for Connected {
    fn characteristics(&self) -> Vec<Characteristic> {
        let all = self.peripheral.characteristics();
        all.iter()
            .map(|c| Characteristic {
                service: c.service_uuid.as_u128(),
                uuid: c.uuid.as_u128(),
                notifies: c
                    .properties
                    .intersects(CharPropFlags::NOTIFY | CharPropFlags::INDICATE),
                writes: c.properties.contains(CharPropFlags::WRITE),
                writes_without_response: c
                    .properties
                    .contains(CharPropFlags::WRITE_WITHOUT_RESPONSE),
            })
            .collect()
    }

    fn subscribe(&mut self, to: &Characteristic, incoming: Sender<Vec<u8>>) -> io::Result<()> {
        let characteristic = self.find(to)?;
        let (adapter, peripheral) = (self.adapter.clone(), self.peripheral.clone());
        let subscribing = async move {
            let id = peripheral.id();
            let events = adapter.events().await?.filter_map(move |event| {
                let lost = matches!(event, CentralEvent::DeviceDisconnected(which) if which == id);
                future::ready(lost.then_some(None))
            });
            let wanted = characteristic.uuid;
            let values = peripheral.notifications().await?.filter_map(move |value| {
                future::ready((value.uuid == wanted).then_some(Some(value.value)))
            });
            peripheral.subscribe(&characteristic).await?;
            tokio::spawn(async move {
                let mut both = stream::select(values, events);
                while let Some(Some(value)) = both.next().await {
                    if incoming.send(value).is_err() {
                        break;
                    }
                }
            });
            // It may have been lost before anyone listened.
            if peripheral.is_connected().await? {
                Ok(())
            } else {
                Err(btleplug::Error::NotConnected)
            }
        };
        let subscribed = self.background.run(TIMEOUT, subscribing);
        subscribed.map_err(io::Error::other)
    }

    fn write(&mut self, to: &Characteristic, bytes: &[u8], response: bool) -> io::Result<()> {
        let characteristic = self.find(to)?;
        let (peripheral, bytes) = (self.peripheral.clone(), bytes.to_vec());
        let kind = if response {
            WriteType::WithResponse
        } else {
            WriteType::WithoutResponse
        };
        let writing = async move { peripheral.write(&characteristic, &bytes, kind).await };
        let written = self.background.run(TIMEOUT, writing);
        written.map_err(io::Error::other)
    }
}

impl Drop for Connected {
    fn drop(&mut self) {
        // The operating system may stay connected otherwise, and then nobody finds it.
        let peripheral = self.peripheral.clone();
        let disconnecting = async move { peripheral.disconnect().await };
        if let Err(e) = self.background.run(TIMEOUT, disconnecting) {
            log::debug!("can't disconnect from a Bluetooth device: {e}");
        }
    }
}

/// Connects to what comes after `ble://`.
pub(super) fn open(port: &Port, rest: &str) -> Result<Box<dyn Transport>> {
    let target = Target::parse(rest)
        .map_err(|what| Error::new(ErrorKind::InvalidInput, format!("{}: {what}", port.address)))?;
    let characteristics = target.characteristics;
    match Connected::open(target) {
        Ok(device) => {
            let ble = Ble::new(device, characteristics).map_err(|what| port.failed(&what))?;
            Ok(Box::new(ble))
        }
        Err(Failure::Classic { address, what }) => {
            log::info!("{}: {what}; trying classic Bluetooth", port.address);
            super::transport::classic(port, &address)
        }
        Err(Failure::Other(what)) => Err(port.failed(&what)),
    }
}

fn detected(
    interface: &str,
    address: String,
    id: String,
    properties: PeripheralProperties,
) -> Option<Detected> {
    // Without a signal, it is only remembered from before.
    properties.rssi?;
    let name = properties.local_name.or(properties.advertisement_name);
    #[allow(clippy::redundant_closure_for_method_calls)] // `uuid` isn't a dependency
    let services = properties.services.iter().map(|s| s.as_u128());
    if !is_adapter(name.as_deref(), services) {
        return None;
    }
    // macOS keeps addresses to itself.
    let device = if cfg!(target_vendor = "apple") {
        id
    } else {
        address
    };
    let name = name.unwrap_or_else(|| "adapter without a name".into());
    let config = BusConfig::new(interface, format!("ble://{device}"));
    Some(Detected::new(
        config,
        format!("{name}, Bluetooth Low Energy"),
    ))
}

/// The adapters in range that look like one.
pub(super) fn detect(interface: &'static str) -> Vec<Detected> {
    let looking = async move {
        let adapters = scan().await?;
        tokio::time::sleep(SCAN_TIME).await;
        let mut found = Vec::new();
        for adapter in &adapters {
            for peripheral in adapter.peripherals().await? {
                if let Ok(Some(properties)) = peripheral.properties().await {
                    let address = peripheral.address().to_string();
                    let id = peripheral.id().to_string();
                    found.extend(detected(interface, address, id, properties));
                }
            }
        }
        stop_scan(&adapters).await;
        Ok(found)
    };
    let background = Background::start().map_err(|e| btleplug::Error::Other(e.into()));
    let found = background.and_then(|b| b.run(SCAN_TIME + TIMEOUT, looking));
    let mut found = found.unwrap_or_else(|e| {
        // Many computers have no Bluetooth, or it is off.
        log::debug!("can't look for Bluetooth adapters: {e}");
        Vec::new()
    });
    found.sort_by(|a, b| a.config.channel.cmp(&b.config.channel));
    found.dedup_by(|a, b| a.config.channel == b.config.channel);
    found
}

#[cfg(test)]
mod tests {
    use std::sync::{Arc, Mutex};

    use super::*;
    use crate::legacy::elm327::Elm327Config;

    fn characteristic(service: u16, short: u16, can: &str) -> Characteristic {
        Characteristic {
            service: uuid(service.into()),
            uuid: uuid(short.into()),
            notifies: can.contains('n'),
            writes: can.contains('w'),
            writes_without_response: can.contains('c'),
        }
    }

    /// What was written, and whether with a response.
    type Written = Vec<(Vec<u8>, bool)>;

    /// Answers every command with `OK`, a few bytes at a time.
    struct Simulated {
        characteristics: Vec<Characteristic>,
        incoming: Arc<Mutex<Option<Sender<Vec<u8>>>>>,
        written: Arc<Mutex<Written>>,
        line: Vec<u8>,
    }

    impl Simulated {
        fn new(characteristics: &[Characteristic]) -> Self {
            Self {
                characteristics: characteristics.to_vec(),
                incoming: Arc::default(),
                written: Arc::default(),
                line: Vec::new(),
            }
        }
    }

    impl Device for Simulated {
        fn characteristics(&self) -> Vec<Characteristic> {
            self.characteristics.clone()
        }

        fn subscribe(&mut self, to: &Characteristic, incoming: Sender<Vec<u8>>) -> io::Result<()> {
            assert!(to.notifies);
            *self.incoming.lock().unwrap() = Some(incoming);
            Ok(())
        }

        fn write(&mut self, to: &Characteristic, bytes: &[u8], response: bool) -> io::Result<()> {
            assert!(bytes.len() <= CHUNK);
            assert!(if response {
                to.writes
            } else {
                to.writes_without_response
            });
            let incoming = self.incoming.lock().unwrap();
            let Some(incoming) = &*incoming else {
                return Err(io::ErrorKind::NotConnected.into());
            };
            self.written
                .lock()
                .unwrap()
                .push((bytes.to_vec(), response));
            for &byte in bytes {
                if byte != b'\r' {
                    self.line.push(byte);
                    continue;
                }
                let line = String::from_utf8(std::mem::take(&mut self.line)).unwrap();
                let answer = match line.replace(' ', "").as_str() {
                    "ATZ" | "ATI" => "ELM327 v1.5",
                    "STI" | "STDI" => "?",
                    _ => "OK",
                };
                for piece in format!("{answer}\r\r>").as_bytes().chunks(3) {
                    let _ = incoming.send(piece.to_vec());
                }
            }
            Ok(())
        }
    }

    const USUAL: [(u16, u16, &str); 2] = [(0xFFF0, 0xFFF1, "n"), (0xFFF0, 0xFFF2, "wc")];

    fn usual() -> Vec<Characteristic> {
        USUAL.map(|(s, c, can)| characteristic(s, c, can)).to_vec()
    }

    #[test]
    fn channels() {
        let target = |device: &str, characteristics| {
            Ok(Target {
                device: device.into(),
                characteristics,
            })
        };
        assert_eq!(Target::parse("OBDLink CX"), target("OBDLink CX", None));
        assert_eq!(
            Target::parse("AA:BB:CC:DD:EE:FF/"),
            target("AA:BB:CC:DD:EE:FF", None)
        );
        assert_eq!(
            Target::parse("X?notify=FFF1&write=0000fff2-0000-1000-8000-00805f9b34fb"),
            target("X", Some((uuid(0xFFF1), uuid(0xFFF2))))
        );
        for bad in [
            "",
            "?notify=FFF1&write=FFF2",
            "X?notify=FFF1",
            "X?notify=FFF1&write=+FF2",
            "X?notify=FFF1&write=FFF",
            "X?notify=FFF1&write=0000fff20-000-1000-8000-00805f9b34fb",
            "X?speed=1",
        ] {
            assert!(Target::parse(bad).is_err(), "{bad}");
        }

        let target = Target::parse("obdii").unwrap();
        assert!(target.is(&[None, Some("OBDII ".into())]));
        assert!(!target.is(&[None, Some("OBDII 2".into())]));
    }

    #[test]
    fn choosing_characteristics() {
        let c = characteristic;
        // The known ones are better than others that would do.
        let mut all = vec![c(0xABCD, 1, "n"), c(0xABCD, 2, "w")];
        all.extend(usual());
        assert_eq!(choose(&all, None), Ok((all[2], all[3])));
        assert_eq!(choose(&all[..2], None), Ok((all[0], all[1])));
        let given = Some((uuid(1), uuid(2)));
        assert_eq!(choose(&all, given), Ok((all[0], all[1])));
        assert!(choose(&all, Some((uuid(1), uuid(3)))).is_err());

        let both = [c(0xFFE0, 0xFFE1, "nc")];
        assert_eq!(choose(&both, None), Ok((both[0], both[0])));

        // Every device can have these.
        let generic = [c(0x1801, 0x2A05, "n"), c(0x1801, 0x2B29, "w")];
        assert!(choose(&generic, None).is_err());
        assert!(choose(&[c(1, 1, "n"), c(2, 2, "w")], None).is_err());
    }

    #[test]
    fn telling_adapters_from_others() {
        let none = std::iter::empty;
        assert!(is_adapter(Some("OBDLink CX"), none()));
        assert!(is_adapter(Some("vLinker MC"), none()));
        assert!(is_adapter(None, [uuid(0xFFE0)].into_iter()));
        assert!(!is_adapter(Some("Headphones"), [uuid(0x180F)].into_iter()));
        assert!(!is_adapter(None, none()));
    }

    #[test]
    fn long_writes_and_answers_in_pieces() {
        let device = Simulated::new(&usual());
        let written = Arc::clone(&device.written);
        let mut ble = Ble::new(device, None).unwrap();
        let command = [b"AT".as_slice(), &[b'1'; 42], b"\r"].concat();
        ble.write(&command).unwrap();
        let lengths: Vec<_> = written.lock().unwrap().iter().map(|w| w.0.len()).collect();
        assert_eq!(lengths, [20, 20, 5]);

        let (mut all, mut bytes) = (Vec::<u8>::new(), [0; 2]);
        while all.len() < 5 {
            let len = ble.read(&mut bytes, Duration::from_secs(1)).unwrap();
            all.extend(&bytes[..len]);
        }
        assert_eq!(all, b"OK\r\r>");
        let err = ble.read(&mut bytes, Duration::from_millis(1)).unwrap_err();
        assert_eq!(err.kind(), io::ErrorKind::TimedOut);
        // `clear` is the trait's.
        ble.write(b"ATI\r").unwrap();
        ble.clear().unwrap();
        assert!(ble.read(&mut bytes, Duration::ZERO).is_err());
    }

    #[test]
    fn writes_with_a_response_only_if_needed() {
        for (can, expected) in [("w", true), ("wc", false), ("c", false)] {
            let all = [characteristic(1, 1, "n"), characteristic(1, 2, can)];
            let device = Simulated::new(&all);
            let written = Arc::clone(&device.written);
            Ble::new(device, None).unwrap().write(b"ATI\r").unwrap();
            assert_eq!(*written.lock().unwrap(), [(b"ATI\r".to_vec(), expected)]);
        }
    }

    #[test]
    fn a_lost_connection() {
        let device = Simulated::new(&usual());
        let incoming = Arc::clone(&device.incoming);
        let ble = Ble::new(device, None).unwrap();
        let config = Elm327Config::new("ble://simulated");
        let bus = config.open_on(Box::new(ble)).unwrap();
        *incoming.lock().unwrap() = None;
        let err = crate::Bus::recv(&bus, Some(Duration::from_secs(2))).unwrap_err();
        assert_eq!(err.kind(), ErrorKind::Closed);
    }

    /// What only shows with `BlueZ` itself, or rather the same script in its place as in
    /// `tests/legacy.rs`.
    #[cfg(target_os = "linux")]
    #[test]
    fn with_a_simulated_bluez() {
        let Some(python) = std::env::var_os("CANBUS_TEST_PYTHON") else {
            eprintln!("skipped: CANBUS_TEST_PYTHON is not set");
            return;
        };
        let script = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/python/fake_bluez.py");
        for off in [false, true] {
            let mut command = std::process::Command::new(&python);
            if off {
                command.env("BLUETOOTH_OFF", "1");
            }
            let status = command
                .args([script, "/dev/null"])
                .arg(std::env::current_exe().unwrap())
                .args(["--exact", "legacy::ble::tests::inside", "--ignored"])
                .status()
                .unwrap();
            assert!(status.success());
        }
    }

    #[cfg(target_os = "linux")]
    #[test]
    #[ignore = "started by `with_a_simulated_bluez`"]
    fn inside() {
        let opened = Connected::open(Target::parse("Dual OBD").unwrap());
        match opened.err().expect("it was opened") {
            Failure::Classic { address, .. } => assert_eq!(address, "AA:BB:CC:DD:EE:04"),
            Failure::Other(what) => {
                assert!(std::env::var_os("BLUETOOTH_OFF").is_some(), "{what}");
                assert_eq!(what, "Bluetooth is off");
            }
        }
    }
}
