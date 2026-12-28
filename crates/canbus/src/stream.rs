//! [`Stream`] and [`Sink`] adapters for async buses.

use std::pin::Pin;

use futures_util::stream::BoxStream;
use futures_util::{Sink, sink, stream};

use crate::{AsyncBus, Error, Frame, Message, Result};

/// A boxed sink of frames, as [`AsyncBusExt::sink`] returns it.
pub type BoxSink<'a> = Pin<Box<dyn Sink<Frame, Error = Error> + Send + 'a>>;

/// Methods every [`AsyncBus`] gets.
pub trait AsyncBusExt: AsyncBus {
    /// The received messages, as a [`Stream`](futures_util::Stream). Ends after the
    /// first error, which it yields. Dropping the stream loses no message.
    fn stream(&self) -> BoxStream<'_, Result<Message>> {
        Box::pin(stream::unfold(Some(self), |bus| async move {
            let item = bus?.recv().await;
            let next = bus.filter(|_| item.is_ok());
            Some((item, next))
        }))
    }

    /// A [`Sink`] that sends frames, one at a time and in order.
    fn sink(&self) -> BoxSink<'_> {
        Box::pin(sink::unfold(self, |bus, frame: Frame| async move {
            bus.send(&frame).await.map(|()| bus)
        }))
    }
}

impl<B: AsyncBus> AsyncBusExt for B {}
