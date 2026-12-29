"""`Notifier`, which receives messages and gives them to listeners."""

from __future__ import annotations

import asyncio
import contextlib
import logging
import threading
import time
from collections.abc import Awaitable, Callable, Iterable
from types import TracebackType
from typing import TYPE_CHECKING, Any, TypeAlias

from .listener import Listener
from .message import Message

if TYPE_CHECKING:
    from typing_extensions import Self

    from .bus import BusABC

MessageRecipient: TypeAlias = Listener | Callable[[Message], Awaitable[None] | None]

_log = logging.getLogger(__name__)

# The notifier of each bus that has one, by the bus's `id`.
_active: dict[int, Notifier] = {}
_active_lock = threading.Lock()


class Notifier:
    """Receives the messages of one or more buses and gives each to every listener.

    Listeners are called from a thread for each bus, but never two at a time. With a `loop`,
    they are called in that instead, and may be coroutine functions.
    """

    def __init__(
        self,
        bus: BusABC | list[BusABC],
        listeners: Iterable[MessageRecipient],
        timeout: float = 1.0,
        loop: asyncio.AbstractEventLoop | None = None,
    ) -> None:
        """
        :param listeners: each a `Listener` or a function that takes a message.
        :param timeout: how many seconds to wait for a message, before looking whether this was
            stopped.
        :raises ValueError: if another notifier receives from the bus.
        """
        self.listeners: list[MessageRecipient] = list(listeners)
        self.timeout = timeout
        #: What ended receiving, if something did.
        self.exception: Exception | None = None
        self._loop = loop
        self._buses: list[BusABC] = []
        self._threads: list[threading.Thread] = []
        # Reentrant, for listeners that call something here.
        self._lock = threading.RLock()
        self._stopping = threading.Event()
        try:
            for one in bus if isinstance(bus, list) else [bus]:
                self.add_bus(one)
        except BaseException:
            self._release()
            raise

    @property
    def bus(self) -> BusABC | tuple[BusABC, ...]:
        """The bus, or all of them if there isn't exactly one."""
        return self._buses[0] if len(self._buses) == 1 else tuple(self._buses)

    def add_bus(self, bus: BusABC) -> None:
        """Receives from one more bus.

        :raises ValueError: if another notifier does so.
        """
        with _active_lock:
            if id(bus) in _active:
                raise ValueError(f"another notifier receives from {bus} already")
            _active[id(bus)] = self
        self._buses.append(bus)
        thread = threading.Thread(
            target=self._receive, args=(bus,), name=f"notifier of {bus}", daemon=True
        )
        self._threads.append(thread)
        thread.start()

    def stop(self, timeout: float = 5.0) -> None:
        """Stops receiving, and then every listener.

        :param timeout: how many seconds to wait for the threads.
        """
        self._stopping.set()
        end = time.monotonic() + timeout
        for thread in self._threads:
            # A listener may stop its own notifier.
            if thread is not threading.current_thread():
                thread.join(max(end - time.monotonic(), 0))
        for listener in self.listeners:
            stop = getattr(listener, "stop", None)
            if stop is not None:
                stop()
        self._release()

    def _release(self) -> None:
        self._stopping.set()
        with _active_lock:
            for bus in self._buses:
                if _active.get(id(bus)) is self:
                    del _active[id(bus)]

    def _receive(self, bus: BusABC) -> None:
        """What the thread of a bus does."""
        while not self._stopping.is_set():
            try:
                msg = bus.recv(self.timeout)
                if msg is None:
                    continue
                if self._loop is None:
                    self._deliver(msg)
                else:
                    self._loop.call_soon_threadsafe(self._deliver, msg)
            except Exception as error:
                if self._stopping.is_set():
                    # Such as from a bus that was closed first.
                    _log.debug("ignored while stopping: %s", error)
                    return
                self.exception = error
                if self._loop is not None:
                    # The loop may be closed.
                    with contextlib.suppress(RuntimeError):
                        self._loop.call_soon_threadsafe(self._report, error)
                    raise
                if not self._report(error):
                    raise
                # Not at full speed, if it fails each time.
                self._stopping.wait(0.01)

    def _deliver(self, msg: Message) -> None:
        with self._lock:
            for listener in tuple(self.listeners):
                result = listener(msg)
                if self._loop is not None and asyncio.iscoroutine(result):
                    self._loop.create_task(result)

    def _report(self, error: Exception) -> bool:
        """Tells listeners about an error. Whether one of them handled it."""
        handled = False
        with self._lock:
            for listener in tuple(self.listeners):
                on_error = getattr(listener, "on_error", None)
                if on_error is not None:
                    with contextlib.suppress(NotImplementedError):
                        on_error(error)
                        handled = True
        return handled

    def add_listener(self, listener: MessageRecipient) -> None:
        """Gives further messages to this one too."""
        self.listeners.append(listener)

    def remove_listener(self, listener: MessageRecipient) -> None:
        """Gives no more messages to a listener.

        :raises ValueError: if it isn't there.
        """
        self.listeners.remove(listener)

    @property
    def stopped(self) -> bool:
        """Whether it was stopped."""
        return self._stopping.is_set()

    @staticmethod
    def find_instances(bus: BusABC) -> tuple[Notifier, ...]:
        """The notifier that receives from a bus, if there is one."""
        with _active_lock:
            found = _active.get(id(bus))
        return () if found is None else (found,)

    def __enter__(self) -> Self:
        return self

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc_value: BaseException | None,
        traceback: TracebackType | None,
    ) -> Any:
        if not self.stopped:
            self.stop()
