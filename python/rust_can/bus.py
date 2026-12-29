"""`RustBus`, which makes a backend of rust-can a bus of python-can."""

from __future__ import annotations

import contextlib
from collections.abc import Iterable, Sequence
from typing import Any

import can
from can.typechecking import AutoDetectedConfig, CanFilters

from . import _native

# python-can gives all interfaces together 5 s, and ignores those that take longer.
_DETECT_TIMEOUT = 4.0


class RustBus(can.BusABC):
    """A bus of rust-can. Each interface has a subclass in `rust_can.interfaces`."""

    #: What rust-can calls the interface.
    _name: str

    def __init__(
        self,
        channel: Any = None,
        can_filters: CanFilters | None = None,
        *,
        bitrate: int | None = None,
        fd: bool = False,
        data_bitrate: int | None = None,
        timing: can.BitTiming | can.BitTimingFd | None = None,
        receive_own_messages: bool = False,
        state: can.BusState | str | None = None,
        **kwargs: Any,
    ) -> None:
        """
        :param channel: what the backend calls it. The backend's default if left out.
        :param can_filters: see :meth:`can.BusABC.set_filters`.
        :param bitrate: the nominal bitrate, in bit/s.
        :param fd: whether to open a CAN FD bus.
        :param data_bitrate: the bitrate of the data phase of CAN FD, in bit/s.
        :param timing: an exact bit timing, which wins over the bitrates.
        :param receive_own_messages: whether to receive what this bus sends.
        :param state: `can.BusState.PASSIVE` to only listen.
        :param kwargs: the backend's own options, as in rust-can's documentation. Those it
            doesn't know are logged as warnings and ignored.
        """
        extra = {key: value for key, value in kwargs.items() if value is not None}
        if state is not None:
            extra |= self._state_option(state)
        self._bus = _native.Bus(
            self._name,
            _channel_name(channel),
            channel_object=channel,
            bitrate=bitrate,
            fd=fd,
            data_bitrate=data_bitrate,
            timing=_timing_values(timing),
            receive_own_messages=receive_own_messages,
            extra=extra,
        )
        self._can_protocol = can.CanProtocol[self._bus.protocol]
        self.channel_info = f"rust_{self._name}: {_channel_name(channel)}"
        if self._bus.device:
            self.channel_info += f" ({self._bus.device})"
        try:
            super().__init__(channel, can_filters)
        except BaseException:
            self._bus.close()
            raise

    def _state_option(self, state: can.BusState | str) -> dict[str, Any]:
        """The option that opens the bus in this state."""
        if isinstance(state, str):
            state = can.BusState[state.upper()]
        if state is can.BusState.ERROR:
            raise ValueError("a bus can't be opened in the state ERROR")
        # Only the backends that can listen know the option.
        if self._name == "pcan":
            return {"state": state.name}
        return {"listen_only": True} if state is can.BusState.PASSIVE else {}

    def _recv_internal(self, timeout: float | None) -> tuple[can.Message | None, bool]:
        return self._bus.recv(timeout), True

    def send(self, msg: can.Message, timeout: float | None = None) -> None:
        """Sends a message.

        :param timeout: how many seconds to wait for room in the transmit queue. Without it,
            this waits as long as that takes.
        :raises ValueError: if the message is invalid, or the bus can't carry it.
        :raises can.CanTimeoutError: if there was no room in time.
        :raises can.CanOperationError: if the driver fails.
        """
        self._bus.send(msg, timeout)

    def _apply_filters(self, filters: CanFilters | None) -> None:
        self._bus.set_filters(
            [(f["can_id"], f["can_mask"], f.get("extended")) for f in filters or ()]
        )

    def flush_tx_buffer(self) -> None:
        """Discards messages that wait to be sent, if the backend can."""
        self._bus.flush_tx()

    @property
    def state(self) -> can.BusState:
        """`PASSIVE` if the bus only listens or is error passive, `ERROR` if it is off."""
        return can.BusState[self._bus.state()]

    @state.setter
    def state(self, new_state: can.BusState) -> None:
        if new_state is can.BusState.ERROR:
            raise ValueError("a bus can't be put in the state ERROR")
        self._bus.set_listen_only(new_state is can.BusState.PASSIVE)

    def shutdown(self) -> None:
        """Closes the bus."""
        # First, as it stops periodic messages.
        super().shutdown()
        # Not there if opening the bus failed.
        with contextlib.suppress(AttributeError):
            self._bus.close()

    @classmethod
    def _detect_available_configs(cls) -> Sequence[AutoDetectedConfig]:
        return [
            {"interface": f"rust_{cls._name}", **config}  # type: ignore[typeddict-item]
            for config in _native.detect(cls._name, _DETECT_TIMEOUT)
        ]


def _channel_name(channel: Any) -> str:
    if channel is None:
        return ""
    if isinstance(channel, Iterable) and not isinstance(channel, (str, bytes)):
        return ",".join(map(str, channel))
    return str(channel)


def _timing_values(timing: can.BitTiming | can.BitTimingFd | None) -> list[int] | None:
    if timing is None:
        return None
    if isinstance(timing, can.BitTimingFd):
        return [
            timing.f_clock,
            timing.nom_brp,
            timing.nom_tseg1,
            timing.nom_tseg2,
            timing.nom_sjw,
            timing.data_brp,
            timing.data_tseg1,
            timing.data_tseg2,
            timing.data_sjw,
        ]
    return [
        timing.f_clock,
        timing.brp,
        timing.tseg1,
        timing.tseg2,
        timing.sjw,
        timing.nof_samples,
    ]
