"""`BusABC`, the base of all buses, and `RustBus`, that of the interfaces here."""

from __future__ import annotations

import abc
import contextlib
import enum
import logging
import threading
import time
from collections.abc import Callable, Iterator, Sequence
from types import TracebackType
from typing import TYPE_CHECKING, Any

from ._native_bus import BusStats, NativeBus
from .broadcastmanager import CyclicSendTaskABC, PeriodicTask, _checked
from .message import Message
from .typechecking import AutoDetectedConfig, CanFilters, Channel

if TYPE_CHECKING:
    from typing_extensions import Self

__all__ = ["BusABC", "BusState", "BusStats", "CanProtocol", "RustBus"]

_log = logging.getLogger(__name__)


class BusState(enum.Enum):
    """How a controller takes part in its bus."""

    ACTIVE = 1
    #: It only listens, or is error passive.
    PASSIVE = 2
    #: It is off the bus.
    ERROR = 3


class CanProtocol(enum.Enum):
    """The newest protocol that a bus can carry."""

    CAN_20 = 1
    CAN_FD = 2
    CAN_FD_NON_ISO = 3
    CAN_XL = 4


class BusABC(abc.ABC):
    """A bus, with python-can's interface.

    For an interface of your own, write `send` and `_recv_internal`, and call this class's
    `__init__` at the end of yours.
    """

    #: What `str` shows.
    channel_info = "unknown"

    _is_shutdown = True
    _can_protocol = CanProtocol.CAN_20

    @abc.abstractmethod
    def __init__(
        self, channel: Channel | None, can_filters: CanFilters | None = None, **kwargs: object
    ) -> None:
        self._periodic_tasks: list[CyclicSendTaskABC] = []
        self._filters: CanFilters | None = None
        self.set_filters(can_filters)
        self._is_shutdown = False

    def __str__(self) -> str:
        return self.channel_info

    def recv(self, timeout: float | None = None) -> Message | None:
        """Receives a message.

        :param timeout: how many seconds to wait. Without it, as long as that takes.
        :return: `None` if there was none in time.
        :raises CanOperationError: if the driver fails.
        """
        end = None if timeout is None else time.monotonic() + timeout
        left = timeout
        while True:
            msg, filtered = self._recv_internal(left)
            if msg is not None and (filtered or self._matches_filters(msg)):
                return msg
            if end is not None:
                left = end - time.monotonic()
                if left <= 0:
                    return None

    def _recv_internal(self, timeout: float | None) -> tuple[Message | None, bool]:
        """Receives a message, if there is one in time, and says whether it was filtered."""
        raise NotImplementedError("this bus can't receive")

    @abc.abstractmethod
    def send(self, msg: Message, timeout: float | None = None) -> None:
        """Sends a message.

        :param timeout: how many seconds to wait for room in the transmit queue.
        :raises CanOperationError: if that fails.
        """

    def send_periodic(
        self,
        msgs: Message | Sequence[Message],
        period: float,
        duration: float | None = None,
        store_task: bool = True,
        autostart: bool = True,
        modifier_callback: Callable[[Message], None] | None = None,
    ) -> CyclicSendTaskABC:
        """Sends messages again and again.

        :param msgs: a message, or several with the same identifier that take turns.
        :param period: the seconds from one to the next.
        :param duration: for how many seconds. Without it, until the task is stopped or the
            bus is closed.
        :param store_task: whether the bus stops the task when it is closed. If not, keep the
            task yourself.
        :param autostart: whether to start now, instead of with the task's `start`.
        :param modifier_callback: gets each message before it is sent, and can change it.
        """
        task = self._send_periodic_internal(
            _checked(msgs), period, duration, autostart, modifier_callback
        )
        if store_task:
            self._keep_task(task)
        return task

    def _keep_task(self, task: CyclicSendTaskABC) -> None:
        """Stops a task with the bus, unless it is stopped before and not started again."""
        stop = task.stop
        start = getattr(task, "start", None)

        def stop_and_forget(remove_task: bool = True) -> None:
            stop()
            if remove_task and task in self._periodic_tasks:
                self._periodic_tasks.remove(task)

        def start_and_keep() -> None:
            assert start is not None
            start()
            if task not in self._periodic_tasks:
                self._periodic_tasks.append(task)

        task.stop = stop_and_forget  # type: ignore[method-assign]
        if start is not None:
            task.start = start_and_keep  # type: ignore[attr-defined]
        self._periodic_tasks.append(task)

    def _send_periodic_internal(
        self,
        msgs: Sequence[Message] | Message,
        period: float,
        duration: float | None = None,
        autostart: bool = True,
        modifier_callback: Callable[[Message], None] | None = None,
    ) -> CyclicSendTaskABC:
        """Makes the task. Here, a Python thread sends."""
        from ._thread_task import ThreadTask

        return ThreadTask(
            self, self._send_lock(), msgs, period, duration, autostart, modifier_callback
        )

    def _send_lock(self) -> threading.Lock:
        """So that several tasks don't call `send` at the same time."""
        lock: threading.Lock = self.__dict__.setdefault("_lock_send_periodic", threading.Lock())
        return lock

    def stop_all_periodic_tasks(self, remove_tasks: bool = True) -> None:
        """Stops what `send_periodic` started.

        :param remove_tasks: whether to forget the tasks too.
        """
        for task in self._periodic_tasks:
            # From `_keep_task`.
            task.stop(remove_task=False)  # type: ignore[call-arg]
        if remove_tasks:
            self._periodic_tasks.clear()

    def __iter__(self) -> Iterator[Message]:
        """Every message that is received, without an end."""
        while True:
            msg = self.recv(timeout=1.0)
            if msg is not None:
                yield msg

    @property
    def filters(self) -> CanFilters | None:
        """Which messages are received, or `None` for all. See :meth:`set_filters`."""
        return self._filters

    @filters.setter
    def filters(self, filters: CanFilters | None) -> None:
        self.set_filters(filters)

    def set_filters(self, filters: CanFilters | None = None) -> None:
        """Only receives messages that one of these filters passes.

        :param filters: for example `[{"can_id": 0x100, "can_mask": 0x7F0, "extended":
            False}]`. All messages are received if there is none.
        """
        self._filters = filters or None
        self._apply_filters(self._filters)

    def _apply_filters(self, filters: CanFilters | None) -> None:
        """Gives the filters to the adapter or driver, if that has some."""

    def _matches_filters(self, msg: Message) -> bool:
        """Whether one of the filters passes a message."""
        if self._filters is None:
            return True
        return any(
            msg.is_extended_id == bool(f.get("extended", msg.is_extended_id))
            and (msg.arbitration_id ^ f["can_id"]) & f["can_mask"] == 0
            for f in self._filters
        )

    def flush_tx_buffer(self) -> None:
        """Discards messages that wait to be sent."""
        raise NotImplementedError

    def shutdown(self) -> None:
        """Closes the bus. Doing it again does nothing."""
        if self._is_shutdown:
            return
        self._is_shutdown = True
        self.stop_all_periodic_tasks()

    def __enter__(self) -> Self:
        return self

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc_value: BaseException | None,
        traceback: TracebackType | None,
    ) -> None:
        self.shutdown()

    def __del__(self) -> None:
        if not self._is_shutdown:
            _log.warning("%s was not closed: call shutdown()", type(self).__name__)
            # Python may be ending.
            with contextlib.suppress(Exception):
                self.shutdown()

    @property
    def state(self) -> BusState:
        """How the controller takes part in the bus."""
        return BusState.ACTIVE

    @state.setter
    def state(self, new_state: BusState) -> None:
        raise NotImplementedError("this bus can't change its state")

    @property
    def protocol(self) -> CanProtocol:
        """The newest protocol that the bus can carry."""
        return self._can_protocol

    @staticmethod
    def _detect_available_configs() -> Sequence[AutoDetectedConfig]:
        """What opens the channels that were found."""
        raise NotImplementedError

    def fileno(self) -> int:
        """Something to wait for with `select`."""
        raise NotImplementedError("this bus has no file descriptor")


class RustBus(NativeBus, BusABC):
    """A bus of rust-can. Each interface has a subclass in `rust_can.interfaces`."""

    _states = BusState
    _protocols = CanProtocol
    _python_can = False

    def _send_periodic_internal(
        self,
        msgs: Sequence[Message] | Message,
        period: float,
        duration: float | None = None,
        autostart: bool = True,
        modifier_callback: Callable[[Message], None] | None = None,
    ) -> CyclicSendTaskABC:
        task = PeriodicTask(self._bus, msgs, period, duration, modifier_callback)
        if autostart:
            task.start()
        return task
