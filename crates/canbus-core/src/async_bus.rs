//! Async buses: [`AsyncBus`], and [`DynAsyncBus`] for choosing one at runtime.
//!
//! Neither depends on an async runtime.

use alloc::boxed::Box;
use alloc::vec::Vec;
use core::future::{Future, poll_fn};
use core::pin::{Pin, pin};
use core::task::Poll;
use core::time::Duration;

use crate::bus::{BusInfo, BusState, BusStats, CyclicTask, unsupported_state};
use crate::error::Result;
use crate::filter::Filter;
use crate::frame::Frame;
use crate::message::Message;

/// A boxed future, as [`DynAsyncBus`] returns them.
pub type BoxFuture<'a, T> = Pin<Box<dyn Future<Output = T> + Send + 'a>>;

/// A CAN bus whose sending and receiving don't block the thread.
///
/// The async counterpart of [`Bus`](crate::Bus), with the same contract, except that
/// there are no timeouts: race a call against a timer instead.
///
/// # Cancellation
///
/// Dropping the future of [`AsyncBus::recv`] never loses a message; the next call
/// returns it. Dropping the future of [`AsyncBus::send`] leaves open whether the frame
/// is sent.
///
/// `Box<dyn DynAsyncBus>` implements this trait too, so the same calls work on it.
pub trait AsyncBus: Send + Sync {
    /// What this bus is.
    fn info(&self) -> &BusInfo;

    /// Sends a frame, waiting for room in the transmit queue.
    ///
    /// # Errors
    ///
    /// Those of [`Bus::send`](crate::Bus::send), except for timeouts.
    fn send(&self, frame: &Frame) -> impl Future<Output = Result<()>> + Send;

    /// Receives the next message that passes the filters.
    ///
    /// # Errors
    ///
    /// Those of [`Bus::recv`](crate::Bus::recv).
    fn recv(&self) -> impl Future<Output = Result<Message>> + Send;

    /// Receives several messages at once: waits for the first, then takes what is already
    /// there, up to `max`. Adds them to the end of `messages`, and returns how many there
    /// were, which is only 0 if `max` is.
    ///
    /// Dropping the future loses nothing: what it received is in `messages`.
    ///
    /// # Errors
    ///
    /// Those of [`Bus::recv_batch`](crate::Bus::recv_batch).
    fn recv_batch(
        &self,
        messages: &mut Vec<Message>,
        max: usize,
    ) -> impl Future<Output = Result<usize>> + Send {
        async move {
            if max == 0 {
                return Ok(0);
            }
            messages.push(self.recv().await?);
            for count in 1..max {
                // Asks once. Dropping the future of `recv` loses no message.
                let next = poll_fn(|cx| {
                    Poll::Ready(match pin!(self.recv()).poll(cx) {
                        Poll::Ready(result) => Some(result),
                        Poll::Pending => None,
                    })
                });
                match next.await {
                    Some(msg) => messages.push(msg?),
                    None => return Ok(count),
                }
            }
            Ok(max)
        }
    }

    /// What was lost since the bus was opened.
    ///
    /// # Errors
    ///
    /// Those of [`Bus::stats`](crate::Bus::stats).
    fn stats(&self) -> Result<BusStats> {
        Ok(BusStats::new())
    }

    /// Replaces the receive filters. An empty list receives everything.
    ///
    /// # Errors
    ///
    /// Those of [`Bus::set_filters`](crate::Bus::set_filters).
    fn set_filters(&self, filters: &[Filter]) -> Result<()>;

    /// The bus state.
    ///
    /// # Errors
    ///
    /// Those of [`Bus::state`](crate::Bus::state).
    fn state(&self) -> Result<BusState> {
        Ok(BusState::Active)
    }

    /// Changes the bus state.
    ///
    /// # Errors
    ///
    /// Those of [`Bus::set_state`](crate::Bus::set_state).
    fn set_state(&self, state: BusState) -> Result<()> {
        Err(unsupported_state(self.info(), state))
    }

    /// Discards frames waiting to be sent.
    ///
    /// # Errors
    ///
    /// Those of [`Bus::flush_tx`](crate::Bus::flush_tx).
    fn flush_tx(&self) -> Result<()> {
        Ok(())
    }

    /// Makes the adapter or driver send frames by itself, if it can.
    ///
    /// # Errors
    ///
    /// Those of [`Bus::send_periodic`](crate::Bus::send_periodic).
    fn send_periodic(
        &self,
        frames: &[Frame],
        period: Duration,
        duration: Option<Duration>,
    ) -> Result<Option<Box<dyn CyclicTask>>> {
        let _ = (frames, period, duration);
        Ok(None)
    }

    /// Closes the bus. Dropping it does the same, but ignores errors.
    ///
    /// # Errors
    ///
    /// Those of [`Bus::close`](crate::Bus::close).
    fn close(self) -> impl Future<Output = Result<()>> + Send
    where
        Self: Sized,
    {
        async move {
            drop(self);
            Ok(())
        }
    }
}

/// The object-safe form of [`AsyncBus`], for `Box<dyn DynAsyncBus>`.
///
/// Every [`AsyncBus`] implements it. Its methods only have other names so that they
/// don't clash: call those of [`AsyncBus`], which the box implements.
pub trait DynAsyncBus: Send + Sync {
    /// [`AsyncBus::info`].
    fn dyn_info(&self) -> &BusInfo;
    /// [`AsyncBus::send`].
    fn dyn_send<'a>(&'a self, frame: &'a Frame) -> BoxFuture<'a, Result<()>>;
    /// [`AsyncBus::recv`].
    fn dyn_recv(&self) -> BoxFuture<'_, Result<Message>>;
    /// [`AsyncBus::recv_batch`].
    fn dyn_recv_batch<'a>(
        &'a self,
        messages: &'a mut Vec<Message>,
        max: usize,
    ) -> BoxFuture<'a, Result<usize>>;
    /// [`AsyncBus::stats`].
    #[allow(clippy::missing_errors_doc)]
    fn dyn_stats(&self) -> Result<BusStats>;
    /// [`AsyncBus::set_filters`].
    #[allow(clippy::missing_errors_doc)]
    fn dyn_set_filters(&self, filters: &[Filter]) -> Result<()>;
    /// [`AsyncBus::state`].
    #[allow(clippy::missing_errors_doc)]
    fn dyn_state(&self) -> Result<BusState>;
    /// [`AsyncBus::set_state`].
    #[allow(clippy::missing_errors_doc)]
    fn dyn_set_state(&self, state: BusState) -> Result<()>;
    /// [`AsyncBus::flush_tx`].
    #[allow(clippy::missing_errors_doc)]
    fn dyn_flush_tx(&self) -> Result<()>;
    /// [`AsyncBus::send_periodic`].
    #[allow(clippy::missing_errors_doc)]
    fn dyn_send_periodic(
        &self,
        frames: &[Frame],
        period: Duration,
        duration: Option<Duration>,
    ) -> Result<Option<Box<dyn CyclicTask>>>;
    /// [`AsyncBus::close`].
    fn dyn_close<'a>(self: Box<Self>) -> BoxFuture<'a, Result<()>>
    where
        Self: 'a;
}

impl<B: AsyncBus> DynAsyncBus for B {
    fn dyn_info(&self) -> &BusInfo {
        self.info()
    }

    fn dyn_send<'a>(&'a self, frame: &'a Frame) -> BoxFuture<'a, Result<()>> {
        Box::pin(self.send(frame))
    }

    fn dyn_recv(&self) -> BoxFuture<'_, Result<Message>> {
        Box::pin(self.recv())
    }

    fn dyn_recv_batch<'a>(
        &'a self,
        messages: &'a mut Vec<Message>,
        max: usize,
    ) -> BoxFuture<'a, Result<usize>> {
        Box::pin(self.recv_batch(messages, max))
    }

    fn dyn_stats(&self) -> Result<BusStats> {
        self.stats()
    }

    fn dyn_set_filters(&self, filters: &[Filter]) -> Result<()> {
        self.set_filters(filters)
    }

    fn dyn_state(&self) -> Result<BusState> {
        self.state()
    }

    fn dyn_set_state(&self, state: BusState) -> Result<()> {
        self.set_state(state)
    }

    fn dyn_flush_tx(&self) -> Result<()> {
        self.flush_tx()
    }

    fn dyn_send_periodic(
        &self,
        frames: &[Frame],
        period: Duration,
        duration: Option<Duration>,
    ) -> Result<Option<Box<dyn CyclicTask>>> {
        self.send_periodic(frames, period, duration)
    }

    fn dyn_close<'a>(self: Box<Self>) -> BoxFuture<'a, Result<()>>
    where
        Self: 'a,
    {
        Box::pin((*self).close())
    }
}

impl AsyncBus for Box<dyn DynAsyncBus> {
    fn info(&self) -> &BusInfo {
        (**self).dyn_info()
    }

    async fn send(&self, frame: &Frame) -> Result<()> {
        (**self).dyn_send(frame).await
    }

    async fn recv(&self) -> Result<Message> {
        (**self).dyn_recv().await
    }

    async fn recv_batch(&self, messages: &mut Vec<Message>, max: usize) -> Result<usize> {
        (**self).dyn_recv_batch(messages, max).await
    }

    fn stats(&self) -> Result<BusStats> {
        (**self).dyn_stats()
    }

    fn set_filters(&self, filters: &[Filter]) -> Result<()> {
        (**self).dyn_set_filters(filters)
    }

    fn state(&self) -> Result<BusState> {
        (**self).dyn_state()
    }

    fn set_state(&self, state: BusState) -> Result<()> {
        (**self).dyn_set_state(state)
    }

    fn flush_tx(&self) -> Result<()> {
        (**self).dyn_flush_tx()
    }

    fn send_periodic(
        &self,
        frames: &[Frame],
        period: Duration,
        duration: Option<Duration>,
    ) -> Result<Option<Box<dyn CyclicTask>>> {
        (**self).dyn_send_periodic(frames, period, duration)
    }

    async fn close(self) -> Result<()> {
        self.dyn_close().await
    }
}
