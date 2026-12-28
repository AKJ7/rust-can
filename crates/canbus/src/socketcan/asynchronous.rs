//! `SocketCAN` on tokio's reactor, without a thread.
#![allow(unsafe_code)]

use std::time::Duration;

use tokio::io::Interest;
use tokio::io::unix::AsyncFd;

use super::{QUEUE_FULL_PAUSE, Sent, SocketCanBus};
use crate::{
    AsyncBus, Bus as _, BusInfo, BusState, CyclicTask, Error, ErrorKind, Filter, Frame, Message,
    Result,
};

/// What to watch the socket for. Errors are separate: when the interface goes away, the
/// socket has one to report but is not readable.
const INTEREST: Interest = Interest::READABLE
    .add(Interest::WRITABLE)
    .add(Interest::ERROR);

/// A [`SocketCanBus`] for async use, as `open_async` returns it.
///
/// It belongs to the tokio runtime it is made in, which must have I/O and time enabled.
#[derive(Debug)]
pub struct AsyncSocketCanBus {
    fd: AsyncFd<SocketCanBus>,
}

impl AsyncSocketCanBus {
    /// Makes a bus async.
    ///
    /// # Errors
    ///
    /// [`ErrorKind::Initialization`] if tokio can't watch the socket.
    pub fn new(bus: SocketCanBus) -> Result<Self> {
        // SAFETY: the bus owns its socket, and never replaces or closes it before it is
        // dropped.
        let fd = unsafe { AsyncFd::register_with_interest(bus, INTEREST) }.map_err(|e| {
            let e = std::io::Error::from(e);
            Error::new(
                ErrorKind::Initialization,
                format!("tokio can't watch the socket: {e}"),
            )
            .with_source(e)
        })?;
        Ok(Self { fd })
    }

    fn bus(&self) -> &SocketCanBus {
        self.fd.get_ref()
    }
}

impl AsyncBus for AsyncSocketCanBus {
    fn info(&self) -> &BusInfo {
        self.bus().info()
    }

    async fn send(&self, frame: &Frame) -> Result<()> {
        let bus = self.bus();
        let (bytes, len) = bus.encode(frame)?;
        loop {
            let ready = self.fd.ready(Interest::WRITABLE | Interest::ERROR).await;
            let mut ready = ready.map_err(|e| bus.failed("sending", e))?;
            match bus.try_send(&bytes[..len])? {
                Sent::Yes => return Ok(()),
                Sent::SocketFull => ready.clear_ready(),
                Sent::QueueFull => tokio::time::sleep(QUEUE_FULL_PAUSE).await,
            }
        }
    }

    async fn recv(&self) -> Result<Message> {
        let bus = self.bus();
        loop {
            // Nothing is awaited once a message is taken, so none can get lost.
            let ready = self.fd.ready(Interest::READABLE | Interest::ERROR).await;
            let mut ready = ready.map_err(|e| bus.failed("receiving", e))?;
            match bus.try_receive()? {
                Some(msg) if bus.filters.matches(&msg.frame) => return Ok(msg),
                Some(_) => {}
                None => ready.clear_ready(),
            }
        }
    }

    fn set_filters(&self, filters: &[Filter]) -> Result<()> {
        self.bus().set_filters(filters)
    }

    fn state(&self) -> Result<BusState> {
        self.bus().state()
    }

    fn send_periodic(
        &self,
        frames: &[Frame],
        period: Duration,
        duration: Option<Duration>,
    ) -> Result<Option<Box<dyn CyclicTask>>> {
        self.bus().send_periodic(frames, period, duration)
    }
}
