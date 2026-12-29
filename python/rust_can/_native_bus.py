"""`NativeBus`: what the buses of `rust_can` and those of its python-can plugin share.

The two differ in whose classes messages, states and exceptions have. So does nothing here.
"""

from __future__ import annotations

import contextlib
from collections.abc import Iterable
from typing import TYPE_CHECKING, Any, NamedTuple

from . import _native

if TYPE_CHECKING:
    from .frame_batch import FrameBatch


class BusStats(NamedTuple):
    """Received messages that got lost. `None` if the backend can't tell."""

    #: How many the operating system or rust-can dropped, as nobody took them in time.
    rx_dropped: int | None
    #: How often the adapter or its driver said that it lost some.
    rx_overruns: int | None


class NativeBus:
    """Comes before a `BusABC` among the base classes."""

    #: What rust-can calls the interface.
    _name: str
    #: What comes before that in the names of the plugin's interfaces.
    _prefix = ""
    #: `BusState` and `CanProtocol`, from one of the two packages.
    _states: Any
    _protocols: Any
    _python_can: bool

    channel_info: str

    def __init__(
        self,
        channel: Any = None,
        can_filters: Any = None,
        *,
        bitrate: int | None = None,
        fd: bool = False,
        data_bitrate: int | None = None,
        timing: Any = None,
        receive_own_messages: bool = False,
        state: Any = None,
        **kwargs: Any,
    ) -> None:
        """
        :param channel: what the backend calls it. The backend's default if left out.
        :param can_filters: which messages to receive; see `set_filters`.
        :param bitrate: the nominal bitrate, in bit/s.
        :param fd: whether to open a CAN FD bus.
        :param data_bitrate: the bitrate of the data phase of CAN FD, in bit/s.
        :param timing: an exact bit timing, which wins over the bitrates.
        :param receive_own_messages: whether to receive what this bus sends.
        :param state: `BusState.PASSIVE` to only listen.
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
            timing=None if timing is None else list(timing.values()),
            receive_own_messages=receive_own_messages,
            extra=extra,
            python_can=self._python_can,
        )
        self._can_protocol = self._protocols[self._bus.protocol]
        self.channel_info = f"{self._prefix}{self._name}: {_channel_name(channel)}"
        if self._bus.device:
            self.channel_info += f" ({self._bus.device})"
        try:
            super().__init__(channel, can_filters)  # type: ignore[call-arg]
        except BaseException:
            self._bus.close()
            raise

    def _state_option(self, state: Any) -> dict[str, Any]:
        """The option that opens the bus in this state."""
        if isinstance(state, str):
            state = self._states[state.upper()]
        if state is self._states.ERROR:
            raise ValueError("a bus can't be opened in the state ERROR")
        # Only the backends that can listen know the option.
        if self._name == "pcan":
            return {"state": state.name}
        return {"listen_only": True} if state is self._states.PASSIVE else {}

    def _recv_internal(self, timeout: float | None) -> tuple[Any, bool]:
        return self._bus.recv(timeout), True

    def recv_batch(self, timeout: float | None = None, max: int = 4096) -> FrameBatch | None:
        """Receives many messages at once, as numpy arrays. This needs numpy.

        It waits for the first message, then takes what is already there. Other threads can
        run meanwhile. Filters that the backend has count here too.

        :param timeout: how many seconds to wait. Without it, as long as that takes.
        :param max: how many messages to take at most.
        :return: `None` if there was no message in time.
        """
        from .frame_batch import FrameBatch

        columns = self._bus.recv_batch(timeout, max)
        return None if columns is None else FrameBatch(columns)

    def send(self, msg: Any, timeout: float | None = None) -> None:
        """Sends a message.

        :param timeout: how many seconds to wait for room in the transmit queue. Without it,
            this waits as long as that takes.
        :raises ValueError: if the message is invalid, or the bus can't carry it.
        :raises CanTimeoutError: if there was no room in time.
        :raises CanOperationError: if the driver fails.
        """
        self._bus.send(msg, timeout)

    def _apply_filters(self, filters: Any) -> None:
        self._bus.set_filters(
            [(f["can_id"], f["can_mask"], f.get("extended")) for f in filters or ()]
        )

    def flush_tx_buffer(self) -> None:
        """Discards messages that wait to be sent, if the backend can."""
        self._bus.flush_tx()

    def stats(self) -> BusStats:
        """How many received messages got lost, as far as the backend knows."""
        return BusStats(*self._bus.stats())

    @property
    def firmware(self) -> str | None:
        """The version of the adapter's firmware, if the driver tells."""
        return self._bus.firmware

    @property
    def driver(self) -> str | None:
        """The driver and its version, if it tells."""
        return self._bus.driver

    @property
    def state(self) -> Any:
        """`PASSIVE` if the bus only listens or is error passive, `ERROR` if it is off."""
        return self._states[self._bus.state()]

    @state.setter
    def state(self, new_state: Any) -> None:
        if new_state is self._states.ERROR:
            raise ValueError("a bus can't be put in the state ERROR")
        self._bus.set_listen_only(new_state is self._states.PASSIVE)

    @classmethod
    def _detect_available_configs(cls) -> list[Any]:
        # python-can gives all interfaces together 5 s, and ignores those that take longer.
        found = _native.detect([cls._name], 4.0)
        return [{**config, "interface": cls._prefix + cls._name} for config in found]

    def shutdown(self) -> None:
        """Closes the bus."""
        # First, as it stops periodic messages.
        super().shutdown()  # type: ignore[misc]
        # Not there if opening the bus failed.
        with contextlib.suppress(AttributeError):
            self._bus.close()


def _channel_name(channel: Any) -> str:
    if channel is None:
        return ""
    if isinstance(channel, Iterable) and not isinstance(channel, (str, bytes)):
        return ",".join(map(str, channel))
    return str(channel)
