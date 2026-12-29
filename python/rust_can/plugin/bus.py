"""`RustBus`, which makes a backend of rust-can a bus of python-can."""

from __future__ import annotations

from collections.abc import Callable, Sequence

import can
from can.broadcastmanager import (
    CyclicSendTaskABC,
    LimitedDurationCyclicSendTaskABC,
    ModifiableCyclicTaskABC,
    RestartableCyclicTaskABC,
)

from .. import _native
from .._native_bus import NativeBus
from ..broadcastmanager import NativeTask


class PeriodicTask(
    NativeTask,
    LimitedDurationCyclicSendTaskABC,
    ModifiableCyclicTaskABC,
    RestartableCyclicTaskABC,
):
    """What `send_periodic` returns for the interfaces here."""

    def __init__(
        self,
        bus: _native.Bus,
        messages: Sequence[can.Message] | can.Message,
        period: float,
        duration: float | None,
        modifier: Callable[[can.Message], None] | None,
    ) -> None:
        super().__init__(messages, period, duration)
        self._set_up(bus, modifier)


class RustBus(NativeBus, can.BusABC):
    """A bus of rust-can. Each interface has a subclass in `rust_can.plugin.interfaces`."""

    _prefix = "rust_"
    _states = can.BusState
    _protocols = can.CanProtocol
    _python_can = True

    def _send_periodic_internal(
        self,
        msgs: Sequence[can.Message] | can.Message,
        period: float,
        duration: float | None = None,
        autostart: bool = True,
        modifier_callback: Callable[[can.Message], None] | None = None,
    ) -> CyclicSendTaskABC:
        task = PeriodicTask(self._bus, msgs, period, duration, modifier_callback)
        if autostart:
            task.start()
        return task
