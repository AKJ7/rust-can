"""Tasks that send messages periodically, with python-can's names."""

from __future__ import annotations

import abc
import copy
from collections.abc import Callable, Sequence
from typing import Any

from . import _native
from .message import Message


class CyclicTask(abc.ABC):
    """Something that goes on until it is stopped."""

    @abc.abstractmethod
    def stop(self) -> None:
        """Ends the task."""


class CyclicSendTaskABC(CyclicTask, abc.ABC):
    """Sends messages, one after the other, one in each period."""

    def __init__(self, messages: Sequence[Message] | Message, period: float) -> None:
        self.messages = _checked(messages)
        self.period = period


class LimitedDurationCyclicSendTaskABC(CyclicSendTaskABC, abc.ABC):
    """A task that ends by itself."""

    def __init__(
        self, messages: Sequence[Message] | Message, period: float, duration: float | None
    ) -> None:
        super().__init__(messages, period)
        self.duration = duration


class RestartableCyclicTaskABC(CyclicSendTaskABC, abc.ABC):
    """A task that can be started again."""

    @abc.abstractmethod
    def start(self) -> None:
        """Starts a task that was stopped."""


class ModifiableCyclicTaskABC(CyclicSendTaskABC, abc.ABC):
    """A task whose messages can change."""

    @abc.abstractmethod
    def modify_data(self, messages: Sequence[Message] | Message) -> None:
        """Goes on with other data. The identifiers have to stay the same."""


def _checked(messages: Any) -> tuple[Any, ...]:
    """The messages as a tuple, if they can be sent by one task."""
    result = tuple(messages) if isinstance(messages, Sequence) else (messages,)
    if not result:
        raise ValueError("there has to be at least one message")
    first = result[0]
    if any(msg.arbitration_id != first.arbitration_id for msg in result):
        raise ValueError("the messages of a task must have the same identifier")
    if any(msg.channel != first.channel for msg in result):
        raise ValueError("the messages of a task must have the same channel")
    return result


class NativeTask:
    """What the tasks of a native bus do, for `PeriodicTask` here and in the plugin.

    The adapter sends if it can, and otherwise a thread that doesn't need the GIL.
    """

    messages: tuple[Any, ...]
    period: float
    duration: float | None

    def _set_up(self, bus: _native.Bus, modifier: Callable[[Any], None] | None) -> None:
        self._bus = bus
        self._modifier = modifier
        self._task: _native.PeriodicTask | None = None

    def start(self) -> None:
        """Starts to send, if it doesn't already."""
        if self._task is None or not self._task.is_running():
            self._task = self._bus.send_periodic(
                list(self.messages), self.period, self.duration, self._modifier
            )

    def stop(self) -> None:
        """Stops to send. Once this returns, no message is sent any more."""
        if self._task is not None:
            self._task.stop()

    def modify_data(self, messages: Any) -> None:
        """Goes on with other data.

        :raises ValueError: if the number of messages or their identifiers are not the same.
        """
        new = _checked(messages)
        old = self.messages
        if len(new) != len(old):
            raise ValueError("a task can't change how many messages it has")
        if new[0].arbitration_id != old[0].arbitration_id:
            raise ValueError("a task can't change its identifier")
        if self._task is not None and self._task.is_running():
            self._task.update(list(new))
        self.messages = tuple(map(copy.copy, new))

    @property
    def is_running(self) -> bool:
        """Whether it still sends: it was not stopped, and its time is not over."""
        return self._task is not None and self._task.is_running()

    @property
    def stats(self) -> tuple[int, int, float] | None:
        """How many messages were sent, how many could not be, and how many seconds one was
        late at most. `None` if the adapter sends, or if it was stopped."""
        return None if self._task is None else self._task.stats()


class PeriodicTask(
    NativeTask,
    LimitedDurationCyclicSendTaskABC,
    ModifiableCyclicTaskABC,
    RestartableCyclicTaskABC,
):
    """What :meth:`rust_can.BusABC.send_periodic` returns for the interfaces here."""

    def __init__(
        self,
        bus: _native.Bus,
        messages: Sequence[Message] | Message,
        period: float,
        duration: float | None,
        modifier: Callable[[Message], None] | None,
    ) -> None:
        super().__init__(messages, period, duration)
        self._set_up(bus, modifier)
