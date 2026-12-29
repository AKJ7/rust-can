"""Listeners, which get the messages that a `Notifier` receives."""

from __future__ import annotations

import abc
import asyncio
import queue
from collections.abc import AsyncIterator
from typing import TYPE_CHECKING, Any

from .message import Message

if TYPE_CHECKING:
    from .bus import BusABC


class Listener(abc.ABC):
    """Gets messages. Any function that takes one can be used instead."""

    @abc.abstractmethod
    def on_message_received(self, msg: Message) -> None:
        """Gets a message."""

    def __call__(self, msg: Message) -> None:
        self.on_message_received(msg)

    # Without a body to override, `Notifier` can tell that nobody handled the error.
    def on_error(self, exc: Exception) -> None:
        """Gets the error that ended receiving."""
        raise NotImplementedError

    def stop(self) -> None:  # noqa: B027
        """There will be no more messages."""


class RedirectReader(Listener):
    """Sends everything on another bus."""

    def __init__(self, bus: BusABC, *args: Any, **kwargs: Any) -> None:
        self.bus = bus

    def on_message_received(self, msg: Message) -> None:
        self.bus.send(msg)


class BufferedReader(Listener):
    """Keeps messages until somebody takes them."""

    def __init__(self) -> None:
        self.buffer: queue.SimpleQueue[Message] = queue.SimpleQueue()
        self.is_stopped = False

    def on_message_received(self, msg: Message) -> None:
        if self.is_stopped:
            raise RuntimeError("the reader was stopped already")
        self.buffer.put(msg)

    def get_message(self, timeout: float = 0.5) -> Message | None:
        """The next message, or `None` if there is none for so many seconds. After the reader
        was stopped, this doesn't wait."""
        try:
            if self.is_stopped:
                return self.buffer.get_nowait()
            return self.buffer.get(timeout=timeout)
        except queue.Empty:
            return None

    def stop(self) -> None:
        self.is_stopped = True


class AsyncBufferedReader(Listener, AsyncIterator[Message]):
    """Keeps messages for asyncio: `async for msg in reader`.

    Give the :class:`Notifier` the loop that this is used in.
    """

    def __init__(self, **kwargs: Any) -> None:
        self.buffer: asyncio.Queue[Message | None] = asyncio.Queue()
        self._is_stopped = False

    def on_message_received(self, msg: Message) -> None:
        if not self._is_stopped:
            self.buffer.put_nowait(msg)

    async def get_message(self) -> Message:
        """Waits for the next message.

        :raises StopAsyncIteration: if there are no more, as the reader was stopped.
        """
        msg = None
        if not self._is_stopped or not self.buffer.empty():
            msg = await self.buffer.get()
        if msg is None:
            # For others that wait too.
            self.buffer.put_nowait(None)
            raise StopAsyncIteration
        return msg

    def __aiter__(self) -> AsyncIterator[Message]:
        return self

    async def __anext__(self) -> Message:
        return await self.get_message()

    def stop(self) -> None:
        if not self._is_stopped:
            self._is_stopped = True
            self.buffer.put_nowait(None)
