//! [`Sllin`]: LIN over a CAN interface of Linux's `sllin` driver.

use std::fmt;
use std::sync::Mutex;
use std::time::Duration;

use super::{
    Checksum, Driver, LinBus, LinChannel, LinError, LinErrorKind, LinEvent, LinFrame, LinId,
    LinInfo, LinMessage, Settings, response,
};
use crate::vendor::{Reading, lock};
use crate::{Bus, DataFrame, Direction, Frame, Id, RemoteFrame, Result, id};

// `lin_bus.h`. Extended frames set up the driver's table of responses.
const CACHE_RESPONSE: u32 = 1 << 6;
const CHECKSUM_EXTENDED: u32 = 1 << 7;
// The same in received ones.
const ERR_RX_TIMEOUT: u32 = 1 << 14;
const ERR_CHECKSUM: u32 = 1 << 15;
const ERR_FRAMING: u32 = 1 << 16;

/// A LIN bus on a CAN interface that the `sllin` driver made of a serial LIN transceiver.
///
/// [`open`](super::open) does this for a `socketcan` channel. With [`Sllin::new`], the
/// interface can also be another computer's, through socketcand.
///
/// The driver itself is set to master or slave and to a baud rate when it is loaded. The
/// mode and baud rate given here have to be the same, and change nothing.
pub struct Sllin(LinChannel<Table>);

impl fmt::Debug for Sllin {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_tuple("Sllin").field(self.0.info()).finish()
    }
}

impl Sllin {
    /// Uses an open bus, which must not receive its own messages. `own_messages` is
    /// whether this one does.
    pub fn new(bus: Box<dyn Bus>, info: LinInfo, own_messages: bool) -> Self {
        let settings = Settings {
            info,
            listen_only: false,
            own_messages,
            library: None,
        };
        Self::with_settings(bus, &settings)
    }

    fn with_settings(bus: Box<dyn Bus>, settings: &Settings) -> Self {
        let table = Table {
            bus,
            info: settings.info.clone(),
            entries: Mutex::new([Entry::default(); 64]),
        };
        Self(LinChannel::new(settings, table))
    }
}

/// The registry's entry point.
#[cfg(all(feature = "socketcan", target_os = "linux"))]
pub(super) fn open(settings: &Settings) -> Result<Box<dyn LinBus>> {
    let bus = crate::BusConfig::new("socketcan", &settings.info.channel).open()?;
    Ok(Box::new(Sllin::with_settings(bus, settings)))
}

impl LinBus for Sllin {
    fn info(&self) -> &LinInfo {
        self.0.info()
    }

    fn publish(&self, frame: &LinFrame) -> Result<()> {
        self.0.publish(frame)
    }

    fn send_header(&self, id: LinId, len: Option<u8>) -> Result<()> {
        self.0.send_header(id, len)
    }

    fn set_response(&self, frame: &LinFrame) -> Result<()> {
        self.0.set_response(frame)
    }

    fn recv(&self, timeout: Option<Duration>) -> Result<Option<LinMessage>> {
        self.0.recv(timeout)
    }
}

/// What is known about an identifier.
#[derive(Debug, Clone, Copy, Default)]
struct Entry {
    /// The checksum and length that the driver was last told.
    told: Option<(Checksum, u8)>,
    /// How many frames were published and not received yet: the driver reports them like
    /// those of others.
    published: u32,
    /// Whether this slave answers it.
    answered: bool,
}

struct Table {
    bus: Box<dyn Bus>,
    info: LinInfo,
    entries: Mutex<[Entry; 64]>,
}

/// How long to wait for room in the interface's transmit queue. At this speed, a frame
/// takes up to 14 ms.
const SEND_TIMEOUT: Option<Duration> = Some(Duration::from_millis(500));

impl Table {
    /// Writes to the driver's table.
    fn tell(&self, id: LinId, flags: u32, checksum: Checksum, data: &[u8]) -> Result<()> {
        let checksum = match checksum {
            Checksum::Classic => 0,
            Checksum::Enhanced => CHECKSUM_EXTENDED,
        };
        let id = id::extended(u32::from(id.as_raw()) | flags | checksum)?;
        self.bus
            .send(&DataFrame::new(id, data)?.into(), SEND_TIMEOUT)
    }

    /// Tells the driver what to expect of an identifier, if it doesn't know.
    fn expect(&self, entry: &mut Entry, id: LinId, checksum: Checksum, len: u8) -> Result<()> {
        if entry.told != Some((checksum, len)) {
            self.tell(id, 0, checksum, &[0; 8][..usize::from(len)])?;
            entry.told = Some((checksum, len));
        }
        Ok(())
    }

    fn event(&self, frame: &Frame) -> Option<(LinEvent, bool)> {
        match (frame, frame.id()?) {
            (Frame::Data(f), Id::Standard(id)) => {
                let id = LinId::new(u8::try_from(id.as_raw()).ok()?).ok()?;
                let own = self.is_own(id);
                let checksum = self.info.checksum.for_id(id);
                Some((response(id, f.data(), checksum), own))
            }
            (Frame::Data(_), Id::Extended(id)) => {
                let raw = id.as_raw();
                let id = LinId::from_low_bits(raw.to_le_bytes()[0]);
                let error = |kind| LinError::new(kind).with_id(id).into();
                let event = if raw & ERR_RX_TIMEOUT != 0 {
                    LinEvent::NoResponse(id)
                } else if raw & ERR_CHECKSUM != 0 {
                    error(LinErrorKind::Checksum)
                } else if raw & ERR_FRAMING != 0 {
                    error(LinErrorKind::Framing)
                } else {
                    // Another program's change to the table.
                    return None;
                };
                self.is_own(id);
                Some((event, false))
            }
            // A slave is told of each header. What comes of it follows.
            _ => None,
        }
    }

    /// Whether this node sent the response that was received, which is then done with.
    fn is_own(&self, id: LinId) -> bool {
        let entry = &mut lock(&self.entries)[usize::from(id.as_raw())];
        if entry.published > 0 {
            entry.published -= 1;
            return true;
        }
        entry.answered
    }
}

impl Driver for Table {
    const CHECKSUM_PER_FRAME: bool = true;

    fn publish(&self, frame: &LinFrame) -> Result<()> {
        let id = frame.id();
        let can = DataFrame::new(id::standard(id.as_raw().into())?, frame.data())?.into();
        let entry = &mut lock(&self.entries)[usize::from(id.as_raw())];
        // The checksum is the only thing that counts here.
        let len = entry.told.map_or(0, |(_, len)| len);
        self.expect(entry, id, frame.checksum_type(), len)?;
        self.bus.send(&can, SEND_TIMEOUT)?;
        entry.published += 1;
        Ok(())
    }

    fn send_header(&self, id: LinId, len: Option<u8>) -> Result<()> {
        let can = RemoteFrame::new(id::standard(id.as_raw().into())?, 0)?.into();
        let entry = &mut lock(&self.entries)[usize::from(id.as_raw())];
        let checksum = self.info.checksum.for_id(id);
        self.expect(entry, id, checksum, len.unwrap_or(0))?;
        self.bus.send(&can, SEND_TIMEOUT)
    }

    fn set_response(&self, frame: &LinFrame) -> Result<()> {
        let id = frame.id();
        let entry = &mut lock(&self.entries)[usize::from(id.as_raw())];
        self.tell(id, CACHE_RESPONSE, frame.checksum_type(), frame.data())?;
        entry.answered = true;
        Ok(())
    }

    fn read(&self, wait: Duration) -> Result<Reading<LinMessage>> {
        let Some(msg) = self.bus.recv(Some(wait))? else {
            return Ok(Reading::Empty);
        };
        if msg.direction == Direction::Tx {
            return Ok(Reading::Skip);
        }
        Ok(match self.event(&msg.frame) {
            Some((event, own)) => {
                let time = msg.timestamp;
                Reading::Message(super::message(&self.info, event, time, own))
            }
            None => Reading::Skip,
        })
    }
}

#[cfg(all(test, feature = "virtual"))]
mod tests {
    use super::super::LinMode;
    use super::*;
    use crate::{BusConfig, IdExt as _};

    const LONG: Option<Duration> = Some(Duration::from_secs(2));
    const SHORT: Option<Duration> = Some(Duration::from_millis(50));

    /// A LIN bus, and the driver's side of its interface.
    fn sllin(name: &str, mode: LinMode, own: bool) -> (Sllin, Box<dyn Bus>) {
        let open = || BusConfig::virtual_(name).open().unwrap();
        let info = LinInfo::new("socketcan", "sllin0", mode, 19_200);
        (Sllin::new(open(), info, own), open())
    }

    fn lin(raw: u8, data: &[u8]) -> LinFrame {
        LinFrame::new(LinId::new(raw).unwrap(), data).unwrap()
    }

    fn data(raw: u16, bytes: &[u8]) -> Frame {
        DataFrame::new(id::standard(raw).unwrap(), bytes)
            .unwrap()
            .into()
    }

    fn control(raw: u32) -> Frame {
        DataFrame::new(id::extended(raw).unwrap(), &[])
            .unwrap()
            .into()
    }

    /// The identifier, whether it is extended, and the data of what the driver got.
    fn got(driver: &dyn Bus) -> (u32, bool, Vec<u8>) {
        let frame = driver.recv(LONG).unwrap().unwrap().frame;
        let id = frame.id().unwrap();
        (id.as_raw(), id.is_extended(), frame.data().to_vec())
    }

    #[test]
    fn a_master_publishes() {
        let (bus, driver) = sllin("sllin-publish", LinMode::Master, true);
        let frame = lin(0x10, &[1, 2]);
        for _ in 0..2 {
            bus.publish(&frame).unwrap();
        }
        // The checksum is set once.
        assert_eq!(got(&*driver), (0x10 | 1 << 7, true, vec![]));
        assert_eq!(got(&*driver), (0x10, false, vec![1, 2]));
        assert_eq!(got(&*driver), (0x10, false, vec![1, 2]));
        // The driver reports what was on the wire. After that, it is somebody else's.
        for own in [Direction::Tx, Direction::Tx, Direction::Rx] {
            driver.send(&data(0x10, &[1, 2]), LONG).unwrap();
            let msg = bus.recv(LONG).unwrap().unwrap();
            assert_eq!((msg.frame, msg.direction), (frame.into(), own));
        }
        bus.publish(&frame.with_checksum(Checksum::Classic))
            .unwrap();
        assert_eq!(got(&*driver), (0x10, true, vec![]));
    }

    #[test]
    fn a_master_asks() {
        let (bus, driver) = sllin("sllin-ask", LinMode::Master, false);
        let id = LinId::new(0x11).unwrap();
        bus.send_header(id, Some(4)).unwrap();
        assert_eq!(got(&*driver), (0x11 | 1 << 7, true, vec![0; 4]));
        let header = driver.recv(LONG).unwrap().unwrap().frame;
        assert!(matches!(header, Frame::Remote(_)));
        assert_eq!(header.id().unwrap().as_raw(), 0x11);

        driver.send(&control(0x11 | ERR_RX_TIMEOUT), LONG).unwrap();
        let event = bus.recv(LONG).unwrap().unwrap().frame;
        assert_eq!(event, LinEvent::NoResponse(id));
        for (flag, kind) in [
            (ERR_CHECKSUM, LinErrorKind::Checksum),
            (ERR_FRAMING, LinErrorKind::Framing),
        ] {
            driver.send(&control(0x11 | flag), LONG).unwrap();
            let event = bus.recv(LONG).unwrap().unwrap().frame;
            assert_eq!(event, LinError::new(kind).with_id(id).into());
        }
    }

    #[test]
    fn a_slave_answers() {
        let (bus, driver) = sllin("sllin-answer", LinMode::Slave, false);
        bus.set_response(&lin(0x12, &[7])).unwrap();
        assert_eq!(got(&*driver), (0x12 | 3 << 6, true, vec![7]));
        // The header, and this slave's own response.
        let header = RemoteFrame::new(id::standard(0x12).unwrap(), 0).unwrap();
        driver.send(&header.into(), LONG).unwrap();
        driver.send(&data(0x12, &[7]), LONG).unwrap();
        assert_eq!(bus.recv(SHORT).unwrap(), None);
        let err = bus.publish(&lin(1, &[1])).unwrap_err();
        assert_eq!(err.kind(), crate::ErrorKind::Unsupported);
    }
}
