//! Vector's LIN channels, through the same library.
//!
//! A master's own response stays set for its identifier, as the library can't send one only
//! once: a later header for it is answered with it again.

use std::ffi::CString;
use std::time::Duration;

use super::sys::{self, BUS_TYPE_LIN, Driver as Xl, LinParams, Port, Status};
use crate::detect::{self, DetectOptions, Detected};
use crate::lin::{
    self, Checksum, Driver, LinBus, LinChannel, LinError, LinErrorKind, LinEvent, LinFrame, LinId,
    LinInfo, LinMessage, LinMode, Settings, padded, response,
};
use crate::vendor::{self, Clock, Reading};
use crate::{BusConfig, Error, ErrorKind, Result};

const MASTER: u32 = 1;
const SLAVE: u32 = 2;
const VERSION_1_3: u32 = 1;
const VERSION_2_0: u32 = 2;
const CALC_CHECKSUM: u16 = 0x100;
const CALC_CHECKSUM_ENHANCED: u16 = 0x200;
/// A length that is left open.
const UNDEFINED_DLC: u8 = 0xFF;
/// How many events the driver keeps.
const QUEUE_SIZE: u32 = 256;

// The tags of the events, and what they hold.
const TAG_MSG: u8 = 20;
const TAG_ERRMSG: u8 = 21;
const TAG_SYNCERR: u8 = 22;
const TAG_NOANS: u8 = 23;
const TAG_WAKEUP: u8 = 24;
const TAG_SLEEP: u8 = 25;
const TAG_CRCINFO: u8 = 26;

const MSGFLAG_TX: u16 = 0x40;
const MSGFLAG_CRCERROR: u16 = 0x81;

struct VectorLin {
    port: Port,
    info: LinInfo,
    clock: Clock,
}

pub(crate) fn open(settings: &Settings) -> Result<Box<dyn LinBus>> {
    let info = &settings.info;
    let index: u32 = lin::channel_number(info, 0)?;
    let driver = Xl::open(settings.library.as_deref())?;
    let channels = driver.channels().map_err(|status| {
        let what = "can't list the channels";
        driver.error(ErrorKind::Initialization, what, status)
    })?;
    let has_lin = |c: &&sys::ChannelInfo| c.buses & BUS_TYPE_LIN != 0;
    let Some(channel) = channels.iter().filter(has_lin).find(|c| c.index == index) else {
        let known: Vec<_> = channels.iter().filter(has_lin).collect();
        let known: Vec<_> = known
            .iter()
            .map(|c| format!("{} ({})", c.index, c.name))
            .collect();
        let known = match known.join(", ") {
            none if none.is_empty() => "none".to_owned(),
            some => some,
        };
        return Err(Error::new(
            ErrorKind::Initialization,
            format!("channel {index} is not a Vector channel with LIN; those are: {known}"),
        ));
    };
    let device = format!("{}, S/N {}", channel.name, channel.serial);
    let app = CString::default();
    let (mut port, access) =
        driver.open_port(&app, channel.mask, true, QUEUE_SIZE, BUS_TYPE_LIN, false)?;
    if !access {
        return Err(Error::new(
            ErrorKind::Initialization,
            format!("another program set {device} up; close it first"),
        ));
    }
    let event = port.set_notification();
    let failed = |doing| {
        let driver = &port.driver;
        move |status| driver.error(ErrorKind::Initialization, doing, status)
    };
    event.map_err(failed("can't get the receive event"))?;
    port.set_lin_params(LinParams {
        mode: match info.mode {
            LinMode::Master => MASTER,
            LinMode::Slave => SLAVE,
        },
        // At most 20000, which was checked.
        baudrate: i32::try_from(info.baudrate).unwrap_or(i32::MAX),
        version: match info.checksum {
            Checksum::Classic => VERSION_1_3,
            Checksum::Enhanced => VERSION_2_0,
        },
        reserved: 0,
    })
    .map_err(failed("can't set the mode and baud rate"))?;
    port.set_lin_lengths(&[UNDEFINED_DLC; 64])
        .map_err(failed("can't leave the lengths of responses open"))?;
    port.activate().map_err(failed("can't go on the bus"))?;
    let clock = Clock::compare(|| port.time().map_err(failed("can't read the clock")))?;
    let vector = VectorLin {
        port,
        info: info.clone(),
        clock,
    };
    Ok(Box::new(
        LinChannel::new(settings, vector).with_device(device),
    ))
}

impl VectorLin {
    fn error(&self, doing: &str, status: Status) -> Error {
        let kind = match status.0 {
            // An unplugged adapter.
            sys::ERR_HW_NOT_PRESENT | sys::ERR_INVALID_PORT => ErrorKind::Closed,
            _ => ErrorKind::Operation,
        };
        self.port.driver.error(kind, doing, status)
    }
}

impl Driver for VectorLin {
    const CHECKSUM_PER_FRAME: bool = true;

    fn publish(&self, frame: &LinFrame) -> Result<()> {
        // The master answers its own header.
        self.set_response(frame)?;
        self.send_header(frame.id(), None)
    }

    fn send_header(&self, id: LinId, _: Option<u8>) -> Result<()> {
        self.port
            .send_lin_header(id.as_raw())
            .map_err(|s| self.error("can't send", s))
    }

    fn set_response(&self, frame: &LinFrame) -> Result<()> {
        let (data, len) = padded(frame);
        let checksum = match frame.checksum_type() {
            Checksum::Classic => CALC_CHECKSUM,
            Checksum::Enhanced => CALC_CHECKSUM_ENHANCED,
        };
        self.port
            .set_lin_response(frame.id().as_raw(), data, len, checksum)
            .map_err(|s| self.error("can't set a response", s))
    }

    fn read(&self, wait: Duration) -> Result<Reading<LinMessage>> {
        if !wait.is_zero() {
            self.port.wait(wait)?;
        }
        let received = self.port.receive_lin();
        let Some(received) = received.map_err(|s| self.error("can't receive", s))? else {
            return Ok(Reading::Empty);
        };
        let Some((event, own)) = event(&received, self.info.checksum) else {
            if received.after_loss {
                return Err(vendor::messages_lost());
            }
            return Ok(Reading::Skip);
        };
        let time = self.clock.timestamp(received.time);
        let msg = lin::message(&self.info, event, time, own);
        Ok(if received.after_loss {
            Reading::AfterLoss(msg)
        } else {
            Reading::Message(msg)
        })
    }
}

/// What happened, and whether this node sent the response.
fn event(received: &sys::LinEvent, checksum: Checksum) -> Option<(LinEvent, bool)> {
    let bytes = &received.bytes;
    // The first byte wherever there is an identifier.
    let id = LinId::from_low_bits(bytes[0]);
    let event = match received.tag {
        TAG_MSG => {
            // The identifier, the length, the flags, the data and the checksum.
            let data = &bytes[4..4 + usize::from(bytes[1]).min(8)];
            let flags = u16::from_le_bytes([bytes[2], bytes[3]]);
            if flags & MSGFLAG_CRCERROR == MSGFLAG_CRCERROR {
                let error = LinError::new(LinErrorKind::Checksum);
                error.with_id(id).with_data(data).into()
            } else {
                let own = flags & MSGFLAG_TX != 0;
                // The type isn't told, but follows from the value.
                let checksum = [Checksum::Classic, Checksum::Enhanced]
                    .into_iter()
                    .find(|c| c.compute(id, data) == bytes[12])
                    .unwrap_or(checksum);
                return Some((response(id, data, checksum), own));
            }
        }
        TAG_NOANS => LinEvent::NoResponse(id),
        TAG_CRCINFO => LinError::new(LinErrorKind::Checksum).with_id(id).into(),
        TAG_SYNCERR => LinError::new(LinErrorKind::Sync).into(),
        TAG_ERRMSG => LinError::new(LinErrorKind::Other(None)).into(),
        TAG_WAKEUP => LinEvent::WakeUp,
        TAG_SLEEP => LinEvent::Sleep,
        _ => return None,
    };
    Some((event, false))
}

/// The channels with LIN.
pub(crate) fn detect(_: &DetectOptions) -> Result<Vec<Detected>> {
    let driver = Xl::open(None)?;
    let channels = driver.channels().map_err(|status| {
        let what = "can't list the channels";
        driver.error(ErrorKind::Initialization, what, status)
    })?;
    let with_lin = channels.into_iter().filter(|c| c.buses & BUS_TYPE_LIN != 0);
    let detected = with_lin.map(|c| {
        Detected::new(
            BusConfig::new("vector_lin", c.index.to_string()),
            format!("{}, S/N {}", c.name, c.serial),
        )
    });
    Ok(detected.collect())
}

/// The library.
pub(crate) fn check() -> Result<String> {
    Ok(detect::library(Xl::open(None)?.path(), ""))
}
