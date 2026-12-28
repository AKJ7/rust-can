//! USB devices, as far as the backends need them, so that tests can put something else in
//! their place.

use std::collections::BTreeMap;
use std::io;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use nusb::MaybeFuture as _;
use nusb::transfer::{Buffer, Bulk, ControlIn, ControlOut, ControlType, In, Out, Recipient};
use nusb::transfer::{Direction, TransferError};

use crate::wire::lock;
use crate::{Error, ErrorKind, Options, Result};

const CONTROL_TIMEOUT: Duration = Duration::from_secs(1);
/// How many reads are waiting for data at a time, so that none is lost in between.
const PENDING_READS: usize = 16;
/// All of these have what is needed on their first interface.
const INTERFACE: u8 = 0;

/// A vendor's control request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(clippy::struct_field_names)] // USB's names
pub(super) struct Request {
    /// To the interface, or else to the device.
    pub(super) to_interface: bool,
    pub(super) request: u8,
    pub(super) value: u16,
    pub(super) index: u16,
}

/// An open device. Timeouts are errors of the kind [`io::ErrorKind::TimedOut`].
pub(super) trait Device: Send + Sync {
    /// Asks for up to `length` bytes.
    fn control_in(&self, request: Request, length: u16) -> io::Result<Vec<u8>>;
    fn control_out(&self, request: Request, data: &[u8]) -> io::Result<()>;
    /// Writes to a bulk endpoint, all or nothing. `None` is the first that there is.
    fn write(&self, endpoint: Option<u8>, data: &[u8], timeout: Duration) -> io::Result<()>;
    /// Reads one transfer from a bulk endpoint, of at most `size` bytes, which has to be the
    /// same each time.
    fn read(&self, endpoint: Option<u8>, size: usize, timeout: Duration) -> io::Result<Vec<u8>>;
}

/// A device that is there.
#[derive(Debug, Clone)]
pub(crate) struct Found {
    /// Tells it from every other one.
    pub(super) key: String,
    pub(super) product: String,
    pub(super) serial: String,
    /// The network interface that the kernel made of it.
    pub(super) network: Option<String>,
    /// Whether to take it from the kernel's driver.
    pub(super) detach: bool,
    source: Source,
}

#[derive(Clone)]
enum Source {
    Usb(Box<nusb::DeviceInfo>),
    #[cfg(test)]
    Simulated(Arc<dyn Device>),
}

impl std::fmt::Debug for Source {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Usb(info) => info.fmt(f),
            #[cfg(test)]
            Self::Simulated(_) => f.write_str("Simulated"),
        }
    }
}

/// The serial numbers of the connected devices, for backends whose libraries can't
/// list them.
#[cfg(feature = "usb2can")]
pub(crate) fn serial_numbers(interface: &str, ids: &[(u16, u16)]) -> Result<Vec<String>> {
    let found = list(interface, ids)?.into_iter().map(|found| found.serial);
    Ok(found.filter(|serial| !serial.is_empty()).collect())
}

/// Every device with one of these vendor and product IDs.
pub(super) fn list(interface: &str, ids: &[(u16, u16)]) -> Result<Vec<Found>> {
    let devices = nusb::list_devices().wait().map_err(|e| {
        let message = format!("{interface}: can't list the USB devices: {e}");
        Error::new(ErrorKind::Initialization, message).with_source(e)
    })?;
    Ok(devices
        .filter(|d| ids.contains(&(d.vendor_id(), d.product_id())))
        .map(|info| Found {
            key: format!("{}/{}", info.bus_id(), info.device_address()),
            product: info.product_string().unwrap_or_default().trim().to_owned(),
            serial: info.serial_number().unwrap_or_default().trim().to_owned(),
            network: network_interface(&info),
            detach: false,
            source: Source::Usb(Box::new(info)),
        })
        .collect())
}

#[cfg(target_os = "linux")]
fn network_interface(info: &nusb::DeviceInfo) -> Option<String> {
    let device = info.sysfs_path();
    let name = device.file_name()?.to_str()?;
    // The interface is a directory like `1-2:1.0`.
    let interfaces = std::fs::read_dir(device).ok()?.flatten();
    let mut names: Vec<String> = interfaces
        .filter(|entry| {
            let entry = entry.file_name();
            let entry = entry.to_string_lossy();
            entry.starts_with(name) && entry.contains(':')
        })
        .filter_map(|entry| std::fs::read_dir(entry.path().join("net")).ok())
        .flatten()
        .filter_map(|entry| entry.ok()?.file_name().into_string().ok())
        .collect();
    names.sort_unstable();
    (!names.is_empty()).then(|| names.join(", "))
}

#[cfg(not(target_os = "linux"))]
fn network_interface(_info: &nusb::DeviceInfo) -> Option<String> {
    None
}

/// Which of several devices to open.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub(crate) enum Selector {
    #[default]
    First,
    /// By its place in the list, from 0.
    Index(usize),
    Serial(String),
    /// By its numbers for the system, as `lsusb` shows them.
    Address {
        bus: Option<u32>,
        address: Option<u32>,
    },
}

impl Selector {
    /// The options `index`, `bus` and `address`, or else a text that is a place in the list
    /// or a serial number.
    pub(super) fn from_options(options: &mut Options<'_>, text: &str) -> Result<Self> {
        let index: Option<usize> = options.int("index")?;
        let (bus, address) = (options.int("bus")?, options.int("address")?);
        match (index, bus, address) {
            (Some(_), Some(_), _) | (Some(_), _, Some(_)) => Err(Error::new(
                ErrorKind::InvalidInput,
                "either `index` or `bus` and `address` can be given, not both",
            )),
            (Some(index), ..) => Ok(Self::Index(index)),
            (None, None, None) => Ok(Self::from_text(text)),
            _ => Ok(Self::Address { bus, address }),
        }
    }

    pub(super) fn from_text(text: &str) -> Self {
        // Serial numbers can also be digits only, but have many.
        match text.trim() {
            "" => Self::First,
            text if text.len() <= 3 => text
                .parse()
                .map_or_else(|_| Self::Serial(text.into()), Self::Index),
            text => Self::Serial(text.into()),
        }
    }

    pub(super) fn select(&self, interface: &str, found: Vec<Found>) -> Result<Found> {
        let count = found.len();
        let serials: Vec<&str> = found.iter().map(|f| &*f.serial).collect();
        let place = match self {
            Self::First => (count > 0).then_some(0),
            Self::Index(index) => (*index < count).then_some(*index),
            Self::Serial(serial) => {
                let serial = serial.to_lowercase();
                serials.iter().position(|s| s.to_lowercase() == serial)
            }
            Self::Address { bus, address } => found.iter().position(|f| {
                let numbers = f.key.split_once('/');
                let matches = |wanted: &Option<u32>, text: &str| {
                    wanted.is_none_or(|wanted| text.parse() == Ok(wanted))
                };
                numbers.is_some_and(|(b, a)| matches(bus, b) && matches(address, a))
            }),
        };
        let Some(place) = place else {
            let which = match self {
                Self::First => "no such adapter is connected".to_owned(),
                Self::Index(n) => format!("there is no adapter {n} (from 0)"),
                Self::Serial(s) => format!("no adapter has the serial number `{s}`"),
                Self::Address { .. } => "no adapter has this address".to_owned(),
            };
            let there = match count {
                0 => "none was found".to_owned(),
                _ => format!("found: {}", serials.join(", ")),
            };
            let message = format!("{interface}: {which}; {there}");
            return Err(Error::new(ErrorKind::Initialization, message));
        };
        Ok(found
            .into_iter()
            .nth(place)
            .unwrap_or_else(|| unreachable!()))
    }
}

impl Found {
    /// The adapter's name and serial number.
    pub(super) fn describe(&self, default: &str) -> String {
        let product = match self.product.as_str() {
            "" => default,
            product => product,
        };
        match self.serial.as_str() {
            "" => product.to_owned(),
            serial => format!("{product}, serial number {serial}"),
        }
    }

    pub(super) fn open(&self, interface: &str) -> Result<Arc<dyn Device>> {
        #[cfg_attr(not(test), allow(clippy::infallible_destructuring_match))]
        let info = match &self.source {
            Source::Usb(info) => info,
            #[cfg(test)]
            Source::Simulated(device) => return Ok(device.clone()),
        };
        let failed = |e: nusb::Error| {
            let hint = match (&self.network, e.kind()) {
                (Some(name), _) => format!(
                    "; the kernel's driver uses it: open {name} with the socketcan interface, or \
                     set `detach_kernel_driver`"
                ),
                (None, nusb::ErrorKind::PermissionDenied) if cfg!(target_os = "linux") => {
                    "; a udev rule can allow it".to_owned()
                }
                (None, _) if cfg!(windows) => "; does it have the WinUSB driver?".to_owned(),
                _ => String::new(),
            };
            let message = format!("{interface}: can't open the adapter: {e}{hint}");
            Error::new(ErrorKind::Initialization, message).with_source(e)
        };
        let device = info.open().wait().map_err(failed)?;
        let interface = if self.detach {
            device.detach_and_claim_interface(INTERFACE).wait()
        } else {
            device.claim_interface(INTERFACE).wait()
        }
        .map_err(failed)?;
        Ok(Arc::new(UsbDevice {
            reattach: (self.detach && self.network.is_some()).then_some(device),
            inputs: Mutex::default(),
            outputs: Mutex::default(),
            interface: Some(interface),
        }))
    }

    #[cfg(test)]
    pub(super) fn simulated(key: String, device: Arc<dyn Device>) -> Self {
        Self {
            key,
            product: "Simulated".into(),
            serial: "007".into(),
            network: None,
            detach: false,
            source: Source::Simulated(device),
        }
    }
}

type Endpoints<Dir> = Mutex<BTreeMap<u8, Arc<Mutex<nusb::Endpoint<Bulk, Dir>>>>>;

struct UsbDevice {
    /// The kernel's driver gets it back at the end.
    reattach: Option<nusb::Device>,
    inputs: Endpoints<In>,
    outputs: Endpoints<Out>,
    /// `None` only at the end.
    interface: Option<nusb::Interface>,
}

impl Drop for UsbDevice {
    fn drop(&mut self) {
        if let Some(device) = self.reattach.take() {
            // The interface is only free when everything that uses it is gone.
            lock(&self.inputs).clear();
            lock(&self.outputs).clear();
            self.interface = None;
            if let Err(e) = device.attach_kernel_driver(INTERFACE) {
                log::warn!("can't give the USB adapter back to the kernel's driver: {e}");
            }
        }
    }
}

fn io_error(e: TransferError) -> io::Error {
    match e {
        TransferError::Cancelled => io::Error::new(io::ErrorKind::TimedOut, e),
        e => e.into(),
    }
}

impl UsbDevice {
    fn interface(&self) -> io::Result<&nusb::Interface> {
        let interface = self.interface.as_ref();
        interface.ok_or_else(|| io::ErrorKind::NotConnected.into())
    }

    fn endpoint<Dir: nusb::transfer::EndpointDirection>(
        &self,
        endpoints: &Endpoints<Dir>,
        address: Option<u8>,
    ) -> io::Result<Arc<Mutex<nusb::Endpoint<Bulk, Dir>>>> {
        let missing = || io::Error::new(io::ErrorKind::NotFound, "it has no such USB endpoint");
        let interface = self.interface()?;
        let address = if let Some(address) = address {
            address
        } else {
            let descriptor = interface.descriptor().ok_or_else(missing)?;
            let mut all = descriptor.endpoints();
            all.find(|e| {
                e.direction() == Dir::DIR
                    && e.transfer_type() == nusb::descriptors::TransferType::Bulk
            })
            .ok_or_else(missing)?
            .address()
        };
        let mut endpoints = lock(endpoints);
        if let Some(endpoint) = endpoints.get(&address) {
            return Ok(Arc::clone(endpoint));
        }
        let endpoint = interface.endpoint::<Bulk, Dir>(address)?;
        let endpoint = Arc::new(Mutex::new(endpoint));
        endpoints.insert(address, Arc::clone(&endpoint));
        Ok(endpoint)
    }
}

const fn recipient(request: Request) -> Recipient {
    if request.to_interface {
        Recipient::Interface
    } else {
        Recipient::Device
    }
}

impl Device for UsbDevice {
    fn control_in(&self, request: Request, length: u16) -> io::Result<Vec<u8>> {
        let control = ControlIn {
            control_type: ControlType::Vendor,
            recipient: recipient(request),
            request: request.request,
            value: request.value,
            index: request.index,
            length,
        };
        let transfer = self.interface()?.control_in(control, CONTROL_TIMEOUT);
        transfer.wait().map_err(io_error)
    }

    fn control_out(&self, request: Request, data: &[u8]) -> io::Result<()> {
        let control = ControlOut {
            control_type: ControlType::Vendor,
            recipient: recipient(request),
            request: request.request,
            value: request.value,
            index: request.index,
            data,
        };
        let transfer = self.interface()?.control_out(control, CONTROL_TIMEOUT);
        transfer.wait().map_err(io_error)
    }

    fn write(&self, endpoint: Option<u8>, data: &[u8], timeout: Duration) -> io::Result<()> {
        let endpoint = self.endpoint(&self.outputs, endpoint)?;
        let completion = lock(&endpoint).transfer_blocking(data.to_vec().into(), timeout);
        match completion.status {
            Ok(()) => Ok(()),
            // It got part of it, which can't be taken back.
            Err(TransferError::Cancelled) if completion.actual_len > 0 => Err(io::Error::new(
                io::ErrorKind::BrokenPipe,
                "the adapter took only part of a frame",
            )),
            Err(e) => Err(io_error(e)),
        }
    }

    fn read(&self, endpoint: Option<u8>, size: usize, timeout: Duration) -> io::Result<Vec<u8>> {
        let endpoint = self.endpoint(&self.inputs, endpoint)?;
        let mut endpoint = lock(&endpoint);
        // It has to be whole packets.
        let size = size.next_multiple_of(endpoint.max_packet_size().max(1));
        while endpoint.pending() < PENDING_READS {
            endpoint.submit(Buffer::new(size));
        }
        let Some(completion) = endpoint.wait_next_complete(timeout) else {
            return Err(io::ErrorKind::TimedOut.into());
        };
        completion.status.map_err(io_error)?;
        Ok(completion.buffer.into_vec())
    }
}

// So that a wrong direction can't be asked for.
const _: () = assert!(Direction::In as u8 == 0x80);
