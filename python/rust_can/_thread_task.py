"""`ThreadTask`: sends periodically on a bus that is written in Python."""

from __future__ import annotations

import copy
import logging
import threading
import time
from collections.abc import Callable, Sequence
from typing import TYPE_CHECKING

from .broadcastmanager import (
    LimitedDurationCyclicSendTaskABC,
    ModifiableCyclicTaskABC,
    RestartableCyclicTaskABC,
    _checked,
)
from .message import Message

if TYPE_CHECKING:
    from .bus import BusABC

_log = logging.getLogger(__name__)


class ThreadTask(
    LimitedDurationCyclicSendTaskABC, ModifiableCyclicTaskABC, RestartableCyclicTaskABC
):
    """Calls the bus's `send` from a thread of its own."""

    def __init__(
        self,
        bus: BusABC,
        lock: threading.Lock,
        messages: Sequence[Message] | Message,
        period: float,
        duration: float | None,
        autostart: bool,
        modifier: Callable[[Message], None] | None,
    ) -> None:
        super().__init__(messages, period, duration)
        if period <= 0:
            raise ValueError("the period has to be longer than 0")
        # The caller may change its own.
        self.messages = tuple(map(copy.copy, self.messages))
        self._bus = bus
        self._lock = lock
        self._modifier = modifier
        self._stopped = threading.Event()
        self._thread: threading.Thread | None = None
        if autostart:
            self.start()

    def start(self) -> None:
        """Starts to send, if it doesn't already."""
        if self._thread is not None and self._thread.is_alive():
            return
        self._stopped = threading.Event()
        self._thread = threading.Thread(
            target=self._run, args=(self._stopped,), name=f"periodic {self._bus}", daemon=True
        )
        self._thread.start()

    def stop(self) -> None:
        """Stops to send."""
        self._stopped.set()
        thread = self._thread
        # Not from the function that changes the messages.
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=5)

    def modify_data(self, messages: Sequence[Message] | Message) -> None:
        """Goes on with other data."""
        new = _checked(messages)
        if len(new) != len(self.messages):
            raise ValueError("a task can't change how many messages it has")
        if new[0].arbitration_id != self.messages[0].arbitration_id:
            raise ValueError("a task can't change its identifier")
        with self._lock:
            self.messages = tuple(map(copy.copy, new))

    def _run(self, stopped: threading.Event) -> None:
        start = due = time.perf_counter()
        count = 0
        while not stopped.is_set():
            if self.duration is not None and due - start >= self.duration:
                return
            try:
                with self._lock:
                    msg = self.messages[count % len(self.messages)]
                    if self._modifier is not None:
                        self._modifier(msg)
                    self._bus.send(msg)
            except Exception:
                _log.exception("a periodic message can't be sent, so its task ends")
                return
            count += 1
            # Without a burst to catch up.
            due = max(due + self.period, time.perf_counter() - self.period)
            stopped.wait(max(due - time.perf_counter(), 0))
