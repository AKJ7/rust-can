//! [`LinAsCan`]: LIN for programs that only know CAN.

use std::fmt;
use std::time::{Duration, Instant};

use super::{LinBus, LinEvent, LinFrame, LinId, LinMode};
use crate::{
    Bus, BusInfo, Capabilities, DataFrame, Error, ErrorClass, ErrorFrame, ErrorKind, Filter, Frame,
    Id, Message, Protocol, RemoteFrame, Result, SoftwareFilters, id,
};

/// A [`LinBus`] as a [`Bus`], in the convention of Linux's `sllin` driver, which `CANExplorer`
/// also follows. All frames are classic ones with a standard identifier up to 0x3F.
///
/// | Frame | Sent by a master | Sent by a slave | Received |
/// | --- | --- | --- | --- |
/// | data | a header and its response | the response to give from now on | a response |
/// | remote | a header; its DLC is the length of the response, or 0 | | a header without a response |
/// | error | | | an error, without its identifier |
///
/// Wake-up and sleep are left out. The checksums are those the bus was opened for.
pub struct LinAsCan {
    bus: Box<dyn LinBus>,
    info: BusInfo,
    filters: SoftwareFilters,
}

impl fmt::Debug for LinAsCan {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("LinAsCan")
            .field("info", &self.info)
            .finish_non_exhaustive()
    }
}

impl LinAsCan {
    /// Presents a bus.
    pub fn new(bus: Box<dyn LinBus>) -> Self {
        let lin = bus.info();
        let channel = format!("{}@{}", lin.channel, lin.mode);
        let mut info = BusInfo::new(lin.interface.clone(), channel, Protocol::Classic)
            .with_bitrate(lin.baudrate)
            .with_capabilities(Capabilities::OWN_MESSAGES | Capabilities::ERROR_FRAMES);
        info.device.clone_from(&lin.device);
        Self {
            bus,
            info,
            filters: SoftwareFilters::new(),
        }
    }

    /// The LIN bus itself.
    pub fn get_ref(&self) -> &dyn LinBus {
        &*self.bus
    }

    fn receive(&self, timeout: Option<Duration>) -> Result<Option<Message>> {
        // A timeout too long to represent is the same as none.
        let deadline = timeout.and_then(|t| Instant::now().checked_add(t));
        loop {
            let left = deadline.map(|d| d.saturating_duration_since(Instant::now()));
            let Some(msg) = self.bus.recv(left)? else {
                return Ok(None);
            };
            if let Some(frame) = to_can(&msg.frame)? {
                return Ok(Some(msg.map(|_| frame)));
            }
        }
    }
}

fn can_id(id: LinId) -> Result<Id> {
    Ok(id::standard(id.as_raw().into())?)
}

fn to_can(event: &LinEvent) -> Result<Option<Frame>> {
    Ok(Some(match event {
        LinEvent::Frame(f) => DataFrame::new(can_id(f.id())?, f.data())?.into(),
        LinEvent::NoResponse(id) => RemoteFrame::new(can_id(*id)?, 0)?.into(),
        LinEvent::Error(_) => ErrorFrame::new(ErrorClass::BUS_ERROR).into(),
        _ => return Ok(None),
    }))
}

fn lin_id(frame: &Frame) -> Result<LinId> {
    let raw = match frame.id() {
        Some(Id::Standard(id)) => u8::try_from(id.as_raw()).ok(),
        _ => None,
    };
    raw.and_then(|raw| LinId::new(raw).ok()).ok_or_else(|| {
        Error::new(
            ErrorKind::InvalidInput,
            "LIN frames have an identifier of 0 to 0x3F",
        )
    })
}

impl Bus for LinAsCan {
    fn info(&self) -> &BusInfo {
        &self.info
    }

    /// Doesn't wait: the adapters report a full queue as an error.
    fn send(&self, frame: &Frame, _timeout: Option<Duration>) -> Result<()> {
        self.info.check_send(frame)?;
        let id = lin_id(frame)?;
        if let Frame::Remote(f) = frame {
            return self.bus.send_header(id, Some(f.dlc()).filter(|n| *n > 0));
        }
        let lin = LinFrame::new(id, frame.data())?.with_checksum(self.bus.info().checksum);
        match self.bus.info().mode {
            LinMode::Master => self.bus.publish(&lin),
            LinMode::Slave => self.bus.set_response(&lin),
        }
    }

    fn recv(&self, timeout: Option<Duration>) -> Result<Option<Message>> {
        self.filters.recv(timeout, |t| self.receive(t))
    }

    fn set_filters(&self, filters: &[Filter]) -> Result<()> {
        self.filters.set(filters, false);
        Ok(())
    }
}
