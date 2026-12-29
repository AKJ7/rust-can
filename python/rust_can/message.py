"""`Message`: a CAN frame with a time and a channel."""

from __future__ import annotations

import copy
import math
from typing import TYPE_CHECKING, Any, NamedTuple

if TYPE_CHECKING:
    import can

    from .typechecking import CanData, Channel

_FD_LENGTHS = frozenset((*range(9), 12, 16, 20, 24, 32, 48, 64))


class XlFields(NamedTuple):
    """What a CAN XL frame has besides a priority and data."""

    #: The SDU type: what the data holds.
    sdt: int = 0
    #: The virtual CAN network.
    vcid: int = 0
    #: The acceptance field.
    af: int = 0
    #: Simple extended content.
    sec: bool = False
    #: Remote request substitution.
    rrs: bool = False


class Message:
    """A CAN frame with a time and a channel, like python-can's `can.Message`.

    Two messages are only equal if they are the same object; see :meth:`equals`.
    """

    __slots__ = (
        "__weakref__",
        "arbitration_id",
        "bitrate_switch",
        "channel",
        "data",
        "dlc",
        "error_state_indicator",
        "is_error_frame",
        "is_extended_id",
        "is_fd",
        "is_remote_frame",
        "is_rx",
        "timestamp",
        "xl",
    )

    def __init__(
        self,
        timestamp: float = 0.0,
        arbitration_id: int = 0,
        is_extended_id: bool = True,
        is_remote_frame: bool = False,
        is_error_frame: bool = False,
        channel: Channel | None = None,
        dlc: int | None = None,
        data: CanData | None = None,
        is_fd: bool = False,
        is_rx: bool = True,
        bitrate_switch: bool = False,
        error_state_indicator: bool = False,
        check: bool = False,
        xl: XlFields | tuple[int, int, int, bool, bool] | None = None,
    ) -> None:
        """
        :param timestamp: seconds since 1970.
        :param dlc: the number of bytes, which is that of `data` if left out. For a remote
            frame, how many it asks for.
        :param is_rx: whether it was received, and not sent.
        :param check: whether to raise `ValueError` for a frame that doesn't exist. Sending
            does that in any case.
        :param xl: makes this a CAN XL frame. `arbitration_id` is its priority, and
            `is_extended_id` is false.
        """
        self.timestamp = timestamp
        self.arbitration_id = arbitration_id
        self.is_extended_id = is_extended_id and xl is None
        self.is_remote_frame = is_remote_frame
        self.is_error_frame = is_error_frame
        self.channel = channel
        self.is_fd = is_fd
        self.is_rx = is_rx
        self.bitrate_switch = bitrate_switch
        self.error_state_indicator = error_state_indicator
        self.xl = None if xl is None else XlFields(*xl)
        self.data: bytearray
        if data is None or is_remote_frame:
            self.data = bytearray()
        elif isinstance(data, bytearray):
            # Not copied, as in python-can.
            self.data = data
        else:
            try:
                self.data = bytearray(data)  # type: ignore[arg-type]
            except TypeError:
                raise TypeError(f"{data!r} can't be the data of a message") from None
        self.dlc = len(self.data) if dlc is None else dlc
        if check:
            self._check()

    @property
    def is_xl(self) -> bool:
        """Whether it is a CAN XL frame."""
        return self.xl is not None

    def _check(self) -> None:
        """Raises `ValueError` if there is no such frame."""
        time = self.timestamp
        if time < 0 or math.isnan(time) or math.isinf(time):
            raise ValueError(f"the timestamp {time} is not possible")
        if self.is_remote_frame and self.is_error_frame:
            raise ValueError("a message can't be both a remote and an error frame")
        if self.is_remote_frame and (self.is_fd or self.is_xl):
            raise ValueError("only classic CAN has remote frames")
        largest = 0x1FFFFFFF if self.is_extended_id else 0x7FF
        if not 0 <= self.arbitration_id <= largest:
            raise ValueError(
                f"the identifier {self.arbitration_id:#x} is not from 0 to {largest:#x}"
            )
        if self.dlc < 0:
            raise ValueError("the DLC can't be negative")
        if self.is_xl:
            if not 1 <= self.dlc <= 2048:
                raise ValueError("CAN XL frames have 1 to 2048 bytes")
        elif self.is_fd:
            if self.dlc not in _FD_LENGTHS:
                raise ValueError(f"CAN FD frames can't have {self.dlc} bytes")
        elif self.dlc > 8:
            raise ValueError(f"the DLC is {self.dlc}, but classic CAN has at most 8 bytes")
        if self.is_remote_frame:
            if self.data:
                raise ValueError("remote frames have no data")
        elif self.dlc != len(self.data):
            raise ValueError(
                f"the DLC is {self.dlc}, but there are {len(self.data)} bytes of data"
            )
        if not self.is_fd and (self.bitrate_switch or self.error_state_indicator):
            raise ValueError("only CAN FD has a bitrate switch and an error state indicator")

    def equals(
        self,
        other: Message,
        timestamp_delta: float | None = 1.0e-6,
        check_channel: bool = True,
        check_direction: bool = True,
    ) -> bool:
        """Whether the contents are the same.

        :param timestamp_delta: how far the times may be apart, or `None` for any.
        """
        return self is other or (
            (
                timestamp_delta is None
                or abs(self.timestamp - other.timestamp) <= timestamp_delta
            )
            and (not check_direction or self.is_rx == other.is_rx)
            and (not check_channel or self.channel == other.channel)
            and self.arbitration_id == other.arbitration_id
            and self.is_extended_id == other.is_extended_id
            and self.dlc == other.dlc
            and self.data == other.data
            and self.is_remote_frame == other.is_remote_frame
            and self.is_error_frame == other.is_error_frame
            and self.is_fd == other.is_fd
            and self.bitrate_switch == other.bitrate_switch
            and self.error_state_indicator == other.error_state_indicator
            and self.xl == other.xl
        )

    def _values(self) -> tuple[Any, ...]:
        """The arguments that make the same message."""
        return (
            self.timestamp,
            self.arbitration_id,
            self.is_extended_id,
            self.is_remote_frame,
            self.is_error_frame,
            self.channel,
            self.dlc,
            bytearray(self.data),
            self.is_fd,
            self.is_rx,
            self.bitrate_switch,
            self.error_state_indicator,
        )

    @classmethod
    def from_can(cls, msg: can.Message) -> Message:
        """The same message as python-can's."""
        return cls(*Message._values(msg))  # type: ignore[arg-type]

    def to_can(self) -> can.Message:
        """The same message for python-can, which has to be installed.

        :raises ValueError: for a CAN XL frame, which python-can doesn't have.
        """
        import can

        if self.is_xl:
            raise ValueError("python-can has no CAN XL frames")
        return can.Message(*self._values())

    def __copy__(self) -> Message:
        make, values = self.__reduce__()
        return make(*values)  # type: ignore[no-any-return]

    def __deepcopy__(self, memo: dict[int, Any] | None) -> Message:
        new = self.__copy__()
        new.channel = copy.deepcopy(self.channel, memo)
        return new

    def __reduce__(self) -> tuple[Any, ...]:
        return type(self), (*self._values(), False, self.xl)

    def __len__(self) -> int:
        return self.dlc

    def __bool__(self) -> bool:
        return True

    def __bytes__(self) -> bytes:
        return bytes(self.data)

    def __format__(self, format_spec: str) -> str:
        if format_spec:
            raise ValueError("messages have no format of their own")
        return str(self)

    def __repr__(self) -> str:
        values = [
            f"timestamp={self.timestamp}",
            f"arbitration_id={self.arbitration_id:#x}",
            f"is_extended_id={self.is_extended_id}",
        ]
        if not self.is_rx:
            values.append("is_rx=False")
        values += [f"{n}=True" for n in ("is_remote_frame", "is_error_frame") if getattr(self, n)]
        if self.channel is not None:
            values.append(f"channel={self.channel!r}")
        values.append(f"dlc={self.dlc}")
        values.append(f"data=[{', '.join(map(hex, self.data))}]")
        flags = ("is_fd", "bitrate_switch", "error_state_indicator")
        values += [f"{name}=True" for name in flags if getattr(self, name)]
        if self.xl is not None:
            values.append(f"xl={self.xl!r}")
        return f"rust_can.Message({', '.join(values)})"

    def __str__(self) -> str:
        # In the columns of python-can.
        width = 8 if self.is_extended_id else 3
        flags = " ".join(
            (
                "X" if self.is_extended_id else "S",
                "Rx" if self.is_rx else "Tx",
                "E" if self.is_error_frame else " ",
                "R" if self.is_remote_frame else " ",
                "F" if self.is_fd else "L" if self.is_xl else " ",
                "BS" if self.bitrate_switch else "  ",
                "EI" if self.error_state_indicator else "  ",
            )
        )
        text = (
            f"Timestamp: {self.timestamp:>15.6f}    "
            f"ID: {f'{self.arbitration_id:0{width}x}':>8}    "
            f"{flags}    DL: {self.dlc:2d}    {self.data.hex(' '):<24}"
        )
        if self.data and self.data.isascii():
            shown = self.data.decode("ascii")
            if shown.isprintable():
                text += f"    {shown!r}"
        if self.xl is not None:
            text += f"    SDT: {self.xl.sdt:02x} VCID: {self.xl.vcid:02x} AF: {self.xl.af:08x}"
        if self.channel is not None:
            text += f"    Channel: {self.channel}"
        return text.rstrip()
