"""`FrameBatch`: many messages at once, as numpy arrays."""

from __future__ import annotations

from collections.abc import Iterator
from typing import TYPE_CHECKING, Any

from .message import Message, XlFields

if TYPE_CHECKING:
    import numpy as np

# The bits of the column `flags`
EXTENDED, RX, FD, BRS, ESI, REMOTE, ERROR, XL = (1 << bit for bit in range(8))

_XL_SEC, _XL_RRS = 0x01, 0x02
_XL_VCID_SHIFT = 11


class FrameBatch:
    """Messages as columns, a row for each. It needs numpy.

    The columns are read-only: copy one to change it.
    """

    __slots__ = ("channel", "channels", "data", "dlc", "flags", "id", "length", "timestamp", "xl")

    #: Seconds, as `float64`.
    timestamp: np.ndarray[Any, Any]
    #: Identifiers, as `uint32`. Those of CAN XL frames have bit 31 set, the VCID from bit 11
    #: on and then the priority. An error frame has its class, as in Linux.
    id: np.ndarray[Any, Any]
    #: `EXTENDED`, `RX` and so on, which are in this module, as `uint8`.
    flags: np.ndarray[Any, Any]
    #: The DLC as a number of bytes, as `uint8`. 0 for CAN XL.
    dlc: np.ndarray[Any, Any]
    #: How many bytes of data there are, as `uint8`, or `uint16` with CAN XL frames.
    length: np.ndarray[Any, Any]
    #: A row of 8, 64 or for CAN XL more bytes for each message, with zeros at the end.
    data: np.ndarray[Any, Any]
    #: `sdt`, `flags` (1 for SEC, 2 for RRS) and `af` of each message, or `None` if there is no
    #: CAN XL frame.
    xl: np.ndarray[Any, Any] | None
    #: The channel of all messages, if they have the same.
    channel: Any
    #: The channel of each message, if they are not all the same.
    channels: list[Any] | None

    def __init__(self, columns: dict[str, Any]) -> None:
        """Only for this package: takes what the native part returns."""
        import numpy as np

        self.timestamp = np.frombuffer(columns["timestamp"], np.float64)
        self.id = np.frombuffer(columns["id"], np.uint32)
        self.flags = np.frombuffer(columns["flags"], np.uint8)
        self.dlc = np.frombuffer(columns["dlc"], np.uint8)
        self.length = np.frombuffer(columns["length"], np.uint16)
        self.data = np.frombuffer(columns["data"], np.uint8).reshape(-1, columns["width"])
        xl = columns.get("xl")
        if xl is None:
            self.xl = None
            self.length = self.length.astype(np.uint8)
        else:
            fields = [("sdt", "u1"), ("flags", "u1"), ("af", "=u4")]
            self.xl = np.frombuffer(xl, np.dtype(fields))
        self.channel = columns.get("channel")
        self.channels = columns.get("channels")

    def __len__(self) -> int:
        return len(self.id)

    def message(self, row: int) -> Message:
        """One of the messages."""
        flags = int(self.flags[row])
        identifier = int(self.id[row])
        length = int(self.length[row])
        xl = None
        if flags & XL and self.xl is not None:
            sdt, xl_flags, af = self.xl[row].item()
            vcid = identifier >> _XL_VCID_SHIFT & 0xFF
            xl = XlFields(sdt, vcid, af, bool(xl_flags & _XL_SEC), bool(xl_flags & _XL_RRS))
            identifier &= 0x7FF
        return Message(
            timestamp=float(self.timestamp[row]),
            arbitration_id=identifier,
            is_extended_id=bool(flags & EXTENDED),
            is_remote_frame=bool(flags & REMOTE),
            is_error_frame=bool(flags & ERROR),
            channel=self.channel if self.channels is None else self.channels[row],
            dlc=length if xl is not None else int(self.dlc[row]),
            data=bytearray(self.data[row, :length].tobytes()),
            is_fd=bool(flags & FD),
            is_rx=bool(flags & RX),
            bitrate_switch=bool(flags & BRS),
            error_state_indicator=bool(flags & ESI),
            xl=xl,
        )

    def __iter__(self) -> Iterator[Message]:
        return map(self.message, range(len(self)))
