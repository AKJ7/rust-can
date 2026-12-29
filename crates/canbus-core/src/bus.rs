//! The [`Bus`] trait: one interface over every CAN adapter.

use alloc::borrow::Cow;
use alloc::boxed::Box;
use alloc::string::String;
use alloc::vec::Vec;
use core::time::Duration;

use crate::error::{Error, ErrorKind, Result};
use crate::error_frame::ControllerState;
use crate::filter::Filter;
use crate::frame::{Frame, Protocol};
use crate::message::Message;

bitflags::bitflags! {
    /// What a bus can do, so programs can adapt (or grey out options) without
    /// finding out from errors.
    #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
    pub struct Capabilities: u32 {
        /// The adapter supports CAN FD.
        const FD = 1 << 0;
        /// The adapter supports CAN XL.
        const XL = 1 << 1;
        /// Filters are applied in hardware (at least partly).
        const HARDWARE_FILTERS = 1 << 2;
        /// Received frames carry hardware timestamps.
        const HARDWARE_TIMESTAMPS = 1 << 3;
        /// The bus can report its own sent frames back, with
        /// [`Direction::Tx`](crate::Direction::Tx).
        const OWN_MESSAGES = 1 << 4;
        /// The adapter can send frames periodically by itself.
        const PERIODIC = 1 << 5;
        /// The bus can be put in listen-only mode.
        const LISTEN_ONLY = 1 << 6;
        /// The bus reports error frames.
        const ERROR_FRAMES = 1 << 7;
        /// This program may configure the controller (bitrate, mode). Not set when
        /// another program holds that right, as with Vector's init access.
        const CONFIGURE = 1 << 8;
    }
}

/// The state of a bus.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum BusState {
    /// Error active: normal operation.
    Active,
    /// An error counter reached the warning level.
    Warning,
    /// Error passive.
    Passive,
    /// Bus-off: the controller no longer takes part in bus traffic.
    BusOff,
    /// Listen-only: receiving without acknowledging or sending.
    ListenOnly,
}

impl From<ControllerState> for BusState {
    fn from(s: ControllerState) -> Self {
        match s {
            ControllerState::Active => Self::Active,
            ControllerState::Warning => Self::Warning,
            ControllerState::Passive => Self::Passive,
            ControllerState::BusOff => Self::BusOff,
        }
    }
}

/// What an open bus is: its backend, channel, protocol and capabilities.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct BusInfo {
    /// The backend's interface name, as used to open it (`socketcan`, `pcan`, …).
    pub interface: Cow<'static, str>,
    /// The channel it was opened on, as given.
    pub channel: String,
    /// The protocol the bus is configured for.
    pub protocol: Protocol,
    /// The nominal bitrate, when known.
    pub bitrate: Option<u32>,
    /// The CAN FD data bitrate, when known.
    pub data_bitrate: Option<u32>,
    /// What the bus can do.
    pub capabilities: Capabilities,
    /// Which adapter it is, such as its name and serial number, when the driver tells.
    pub device: Option<String>,
    /// The version of the adapter's firmware, when the driver tells.
    pub firmware: Option<String>,
    /// The driver and its version, when it tells.
    pub driver: Option<String>,
}

impl BusInfo {
    /// Information about a bus with no known bitrates and no capabilities.
    pub fn new(
        interface: impl Into<Cow<'static, str>>,
        channel: impl Into<String>,
        protocol: Protocol,
    ) -> Self {
        Self {
            interface: interface.into(),
            channel: channel.into(),
            protocol,
            bitrate: None,
            data_bitrate: None,
            capabilities: Capabilities::empty(),
            device: None,
            firmware: None,
            driver: None,
        }
    }

    /// With the nominal bitrate.
    #[must_use]
    pub fn with_bitrate(mut self, bitrate: u32) -> Self {
        self.bitrate = Some(bitrate);
        self
    }

    /// With the CAN FD data bitrate.
    #[must_use]
    pub fn with_data_bitrate(mut self, bitrate: u32) -> Self {
        self.data_bitrate = Some(bitrate);
        self
    }

    /// With the capabilities.
    #[must_use]
    pub fn with_capabilities(mut self, capabilities: Capabilities) -> Self {
        self.capabilities = capabilities;
        self
    }

    /// With a description of the adapter.
    #[must_use]
    pub fn with_device(mut self, device: impl Into<String>) -> Self {
        self.device = Some(device.into());
        self
    }

    /// With the version of the adapter's firmware.
    #[must_use]
    pub fn with_firmware(mut self, version: impl Into<String>) -> Self {
        self.firmware = Some(version.into());
        self
    }

    /// With the driver and its version.
    #[must_use]
    pub fn with_driver(mut self, driver: impl Into<String>) -> Self {
        self.driver = Some(driver.into());
        self
    }

    /// Whether this bus can send the frame: error frames are never sent, and the
    /// frame's protocol must not be newer than the bus's.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::InvalidInput`], with a message saying why.
    pub fn check_send(&self, frame: &Frame) -> Result<()> {
        if let Frame::Error(_) = frame {
            return Err(Error::new(
                ErrorKind::InvalidInput,
                "error frames can't be sent",
            ));
        }
        if frame.protocol() > self.protocol {
            return Err(Error::new(
                ErrorKind::InvalidInput,
                alloc::format!(
                    "a {:?} frame can't be sent on a {:?} bus",
                    frame.protocol(),
                    self.protocol
                ),
            ));
        }
        Ok(())
    }
}

/// What was lost on the way to the program, counted since the bus was opened. From
/// [`Bus::stats`].
///
/// Each number is `None` if the bus can't tell.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[non_exhaustive]
pub struct BusStats {
    /// Received frames that the operating system, or this crate, dropped because the program
    /// didn't take them in time.
    pub rx_dropped: Option<u64>,
    /// How often the driver or adapter said that it lost frames. It doesn't say how many, so
    /// each stands for one or more. Receiving reports each as an error too.
    pub rx_overruns: Option<u64>,
}

impl BusStats {
    /// Nothing is known.
    pub const fn new() -> Self {
        Self {
            rx_dropped: None,
            rx_overruns: None,
        }
    }

    /// With the number of dropped frames.
    #[must_use]
    pub const fn with_rx_dropped(mut self, frames: u64) -> Self {
        self.rx_dropped = Some(frames);
        self
    }

    /// With the number of overruns.
    #[must_use]
    pub const fn with_rx_overruns(mut self, overruns: u64) -> Self {
        self.rx_overruns = Some(overruns);
        self
    }
}

/// The error of a bus that can't change its state.
pub(crate) fn unsupported_state(info: &BusInfo, state: BusState) -> Error {
    Error::new(
        ErrorKind::Unsupported,
        alloc::format!("{} can't change its state to {state:?}", info.interface),
    )
}

/// Frames that an adapter or driver sends periodically by itself, from
/// [`Bus::send_periodic`].
///
/// Dropping it stops it, and so does closing the bus.
pub trait CyclicTask: Send {
    /// Replaces the frames without disturbing the period. There must be as many as
    /// before, and each needs the same protocol as the one it replaces.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Closed`] if the bus was closed, and [`ErrorKind::Operation`] if the
    /// driver refuses.
    fn update(&mut self, frames: &[Frame]) -> Result<()>;

    /// Stops sending. Succeeds if it has stopped already.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Operation`] if the driver fails.
    fn stop(&mut self) -> Result<()>;

    /// Whether it is still sending, as far as can be told.
    fn is_running(&self) -> bool;
}

/// A CAN bus: one channel of an adapter, opened.
///
/// # Contract
///
/// - **Threads:** every method takes `&self`, and a bus is `Send + Sync`, so one
///   thread can receive while others send. Each backend does whatever locking its
///   driver needs.
/// - **Timeouts:** `None` waits forever, `Some(Duration::ZERO)` doesn't wait at
///   all, as in python-can.
/// - **Closing:** dropping a bus closes it. [`Bus::close`] does the same, and
///   reports errors that dropping has to ignore.
/// - **Object safety:** `Box<dyn Bus>` works, since the backend is usually chosen at
///   runtime.
pub trait Bus: Send + Sync {
    /// What this bus is.
    fn info(&self) -> &BusInfo;

    /// Sends a frame, waiting at most `timeout` for room in the transmit queue.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::InvalidInput`] for a frame this bus can't carry (see
    /// [`BusInfo::check_send`]), [`ErrorKind::Timeout`] if the queue stayed full, and
    /// [`ErrorKind::Operation`] for driver errors.
    fn send(&self, frame: &Frame, timeout: Option<Duration>) -> Result<()>;

    /// Receives the next message that passes the filters, waiting at most
    /// `timeout`. `Ok(None)` means the timeout ran out.
    ///
    /// Frames this bus sent are only received when own messages were asked for when
    /// opening it, with [`Direction::Tx`](crate::Direction::Tx).
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Operation`] for driver errors, [`ErrorKind::Closed`] if the bus
    /// was closed underneath (for example, a USB adapter was unplugged).
    fn recv(&self, timeout: Option<Duration>) -> Result<Option<Message>>;

    /// Receives several messages at once: waits at most `timeout` for the first, then takes
    /// what is already there, up to `max`. Adds them to the end of `messages`, and returns how
    /// many there were. 0 means that the timeout ran out.
    ///
    /// This is the same as calling [`Bus::recv`] often, and the default does so. Backends
    /// that can get many messages from their driver at a time do it faster. The two can be
    /// mixed.
    ///
    /// # Errors
    ///
    /// Those of [`Bus::recv`]. What was received before the error has been added to
    /// `messages` even so.
    fn recv_batch(
        &self,
        messages: &mut Vec<Message>,
        max: usize,
        timeout: Option<Duration>,
    ) -> Result<usize> {
        let mut timeout = timeout;
        for count in 0..max {
            match self.recv(timeout)? {
                Some(msg) => messages.push(msg),
                None => return Ok(count),
            }
            timeout = Some(Duration::ZERO);
        }
        Ok(max)
    }

    /// What was lost since the bus was opened. The default knows nothing.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Operation`] if the driver fails to report it.
    fn stats(&self) -> Result<BusStats> {
        Ok(BusStats::new())
    }

    /// Replaces the receive filters. An empty list receives everything.
    ///
    /// Backends apply filters in hardware where they can, and the rest in software
    /// with [`SoftwareFilters`](crate::SoftwareFilters), so the result is the same
    /// either way.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Operation`] if the driver rejects them.
    fn set_filters(&self, filters: &[Filter]) -> Result<()>;

    /// The bus state. Backends that can't tell report [`BusState::Active`], as
    /// python-can does.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Operation`] if the driver fails to report it.
    fn state(&self) -> Result<BusState> {
        Ok(BusState::Active)
    }

    /// Changes the bus state: [`BusState::Active`] for normal operation or
    /// [`BusState::ListenOnly`].
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Unsupported`] if the bus can't, which is the default.
    fn set_state(&self, state: BusState) -> Result<()> {
        Err(unsupported_state(self.info(), state))
    }

    /// Discards frames waiting to be sent. The default does nothing, as in
    /// python-can.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Operation`] if the driver fails.
    fn flush_tx(&self) -> Result<()> {
        Ok(())
    }

    /// Makes the adapter or driver send frames by itself: one every `period`, in turn,
    /// starting now, for `duration` or until stopped.
    ///
    /// `Ok(None)`, the default, means that it can't, at all or with these frames.
    /// Programs use `canbus::Periodic` instead, which then sends from a thread. Buses that
    /// implement this set [`Capabilities::PERIODIC`]. As with [`Bus::send`], this bus
    /// doesn't receive the frames unless own messages were asked for.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::InvalidInput`] for frames this bus can't carry, and
    /// [`ErrorKind::Operation`] if the driver fails.
    fn send_periodic(
        &self,
        frames: &[Frame],
        period: Duration,
        duration: Option<Duration>,
    ) -> Result<Option<Box<dyn CyclicTask>>> {
        let _ = (frames, period, duration);
        Ok(None)
    }

    /// Closes the bus.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Operation`] if the driver fails to close it cleanly. The bus is
    /// closed either way.
    fn close(self: Box<Self>) -> Result<()> {
        Ok(())
    }
}

impl<B: Bus + ?Sized> Bus for Box<B> {
    fn info(&self) -> &BusInfo {
        (**self).info()
    }

    fn send(&self, frame: &Frame, timeout: Option<Duration>) -> Result<()> {
        (**self).send(frame, timeout)
    }

    fn recv(&self, timeout: Option<Duration>) -> Result<Option<Message>> {
        (**self).recv(timeout)
    }

    fn recv_batch(
        &self,
        messages: &mut Vec<Message>,
        max: usize,
        timeout: Option<Duration>,
    ) -> Result<usize> {
        (**self).recv_batch(messages, max, timeout)
    }

    fn stats(&self) -> Result<BusStats> {
        (**self).stats()
    }

    fn set_filters(&self, filters: &[Filter]) -> Result<()> {
        (**self).set_filters(filters)
    }

    fn state(&self) -> Result<BusState> {
        (**self).state()
    }

    fn set_state(&self, state: BusState) -> Result<()> {
        (**self).set_state(state)
    }

    fn flush_tx(&self) -> Result<()> {
        (**self).flush_tx()
    }

    fn send_periodic(
        &self,
        frames: &[Frame],
        period: Duration,
        duration: Option<Duration>,
    ) -> Result<Option<Box<dyn CyclicTask>>> {
        (**self).send_periodic(frames, period, duration)
    }

    fn close(self: Box<Self>) -> Result<()> {
        B::close(*self)
    }
}

/// Methods every [`Bus`] gets, including `dyn Bus`.
pub trait BusExt: Bus {
    /// The received messages, waiting as long as it takes for each. Ends after the
    /// first error, which it yields.
    fn iter(&self) -> Messages<'_, Self> {
        Messages {
            bus: self,
            done: false,
        }
    }
}

impl<B: Bus + ?Sized> BusExt for B {}

/// The iterator returned by [`BusExt::iter`].
#[derive(Debug)]
pub struct Messages<'a, B: ?Sized> {
    bus: &'a B,
    done: bool,
}

impl<B: Bus + ?Sized> Iterator for Messages<'_, B> {
    type Item = Result<Message>;

    fn next(&mut self) -> Option<Self::Item> {
        if self.done {
            return None;
        }
        match self.bus.recv(None) {
            Ok(Some(msg)) => Some(Ok(msg)),
            Ok(None) => {
                self.done = true;
                None
            }
            Err(e) => {
                self.done = true;
                Some(Err(e))
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error_frame::{ErrorClass, ErrorFrame};
    use crate::frame::{DataFrame, FdFrame, XlFrame};
    use crate::id::standard;

    #[test]
    fn check_send() {
        let id = standard(1).unwrap();
        let classic = BusInfo::new("test", "0", Protocol::Classic);
        let fd = BusInfo::new("test", "0", Protocol::Fd);
        let data: Frame = DataFrame::new(id, &[1]).unwrap().into();
        let fd_frame: Frame = FdFrame::new(id, &[1]).unwrap().into();
        let xl_frame: Frame = XlFrame::new(1, &[1]).unwrap().into();
        assert!(classic.check_send(&data).is_ok());
        assert_eq!(
            classic.check_send(&fd_frame).unwrap_err().kind(),
            ErrorKind::InvalidInput
        );
        assert!(fd.check_send(&fd_frame).is_ok());
        assert!(fd.check_send(&xl_frame).is_err());
        assert!(
            fd.check_send(&ErrorFrame::new(ErrorClass::BUS_OFF).into())
                .is_err()
        );
    }
}
