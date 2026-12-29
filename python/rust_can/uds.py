"""UDS (ISO 14229): asking control units, writing their memory, and simulating them.

    with rust_can.Bus(interface="socketcan", channel="can0") as bus:
        client = uds.Client(bus, uds.Address.normal(tx=0x7E0, rx=0x7E8))
        client.session(uds.Session.EXTENDED)
        client.keep_alive(2)
        print(client.read_data(0xF190))
        for fault in client.read_dtcs():
            print(fault)

A client takes the messages of its bus object. For several control units on one bus, there is
`Endpoint`. Each takes the options of `isotp.IsoTp`, such as `fd=True`.
"""

from __future__ import annotations

import dataclasses
import enum
from collections.abc import Callable, Iterable, Mapping
from typing import TYPE_CHECKING, Any

from . import _native
from ._native import Address
from .exceptions import CanOperationError

if TYPE_CHECKING:
    from .bus import BusABC

__all__ = [
    "Address",
    "Client",
    "Dtc",
    "Endpoint",
    "FUNCTIONAL",
    "Flash",
    "Image",
    "NegativeResponse",
    "Reset",
    "RoutineControl",
    "Server",
    "Session",
]

#: The identifier of requests to all control units.
FUNCTIONAL = 0x7DF

Key = Callable[[bytes], bytes]
Progress = Callable[[int], object]


class NegativeResponse(CanOperationError):
    """The control unit refused a request. A routine of a `Server` can raise it too.

    :ivar code: why, as in ISO 14229.
    :ivar service: the service that was asked for.
    """

    def __init__(self, message: str = "", code: int = 0x22, service: int = 0, _: int = 0) -> None:
        super().__init__(message or _native.uds_names(service, code)[1])
        self.code = code
        self.service = service


class Session(enum.IntEnum):
    """A diagnostic session. Others are allowed as numbers."""

    DEFAULT = 1
    PROGRAMMING = 2
    EXTENDED = 3
    SAFETY_SYSTEM = 4


class Reset(enum.IntEnum):
    """How to restart a control unit. Others are allowed as numbers."""

    HARD = 1
    KEY_OFF_ON = 2
    SOFT = 3


class RoutineControl(enum.IntEnum):
    """What to do with a routine."""

    START = 1
    STOP = 2
    RESULTS = 3


@dataclasses.dataclass(frozen=True)
class Dtc:
    """A fault code."""

    code: int
    #: The status bits, such as 0x08 for a confirmed fault.
    status: int | None
    #: As in SAE J2012, such as `P0123-45`.
    name: str

    def __str__(self) -> str:
        return self.name


@dataclasses.dataclass
class Image:
    """What goes into a control unit's memory: data by its addresses."""

    segments: list[tuple[int, bytes]]
    #: Where the program starts, if the file says so.
    start: int | None = None

    @classmethod
    def parse(cls, text: str, *, max_gap: int = 0, fill: int = 0xFF) -> Image:
        """Reads Intel HEX or S-records. Gaps of up to `max_gap` bytes are filled."""
        segments, start = _native.uds_image(text, max_gap, fill)
        return cls(segments, start)


@dataclasses.dataclass
class Flash:
    """How a control unit is programmed. What is `None` is left out."""

    session: int | None = Session.PROGRAMMING
    #: The level to unlock, and what makes its key of the seed.
    security: tuple[int, Key] | None = None
    #: The routine that erases an area.
    erase: int | None = 0xFF00
    #: The routine that checks everything at the end.
    check: int | None = None
    reset: int | None = Reset.HARD
    #: How the data is compressed and encrypted.
    format: int = 0
    #: How many bytes addresses and sizes have.
    lengths: tuple[int, int] = (4, 4)
    #: How often a block that had no answer is repeated.
    retries: int = 0


class Client:
    """Asks a control unit. Several threads can use it at once.

    :param timeout: how long to wait for an answer, 1 second by default.
    :param pending_timeout: how long to wait after the control unit said that it needs longer,
        5.5 seconds by default.
    :param options: those of `isotp.IsoTp`.
    """

    def __init__(
        self,
        bus: BusABC,
        address: Address,
        *,
        timeout: float | None = None,
        pending_timeout: float | None = None,
        **options: Any,
    ) -> None:
        self._native = _native.UdsClient(bus, address, timeout, pending_timeout, options)

    def request(self, data: bytes) -> bytes | None:
        """Sends any request, and returns the whole answer. `None` if the request asked for no
        positive one."""
        return self._native.request(data)

    def listen(self, timeout: float | None = None) -> bytes | None:
        """The next message that no request was about, such as periodic data or events."""
        return self._native.listen(timeout)

    def session(self, session: int) -> tuple[float, float] | None:
        """Changes the session. Returns the times that the control unit needs for answers."""
        return self._native.session(session)

    def reset(self, kind: int = Reset.HARD) -> None:
        """Restarts the control unit."""
        self._native.reset(kind)

    def tester_present(self) -> None:
        """Keeps the session once."""
        self._native.tester_present()

    def keep_alive(self, interval: float | None = 2.0) -> None:
        """Keeps the session from now on, if there was no request for `interval` seconds, or
        ends that with `None`."""
        self._native.keep_alive(interval)

    def read_data(self, id: int) -> bytes:
        """Reads the data of an identifier, such as 0xF190 for the vehicle's number."""
        return self._native.read_data(id)

    def write_data(self, id: int, data: bytes) -> None:
        """Writes the data of an identifier."""
        self._native.write_data(id, data)

    def read_dtcs(self, status: int = 0xFF) -> list[Dtc]:
        """The fault codes with any of these status bits."""
        return [Dtc(*dtc) for dtc in self._native.read_dtcs(status)]

    def clear_dtcs(self, group: int = 0xFFFFFF) -> None:
        """Clears the fault codes, or those of a group."""
        self._native.clear_dtcs(group)

    def control_dtc_setting(self, on: bool) -> None:
        """Whether the control unit notices faults."""
        self._native.control_dtc_setting(on)

    def security_access(self, level: int, key: Key) -> None:
        """Unlocks a level, which is odd. `key` makes the key of the seed."""
        self._native.security_access(level, key)

    def control_communication(self, control: int, kind: int = 1) -> None:
        """Which messages the control unit may receive and send: 0 is all, 3 is none."""
        self._native.control_communication(control, kind)

    def control_io(self, id: int, control: int, data: bytes = b"") -> bytes:
        """Controls an input or output, and returns its state. 0 gives it back to the control
        unit, 3 sets it."""
        return self._native.control_io(id, control, data)

    def control_routine(self, control: int, id: int, data: bytes = b"") -> bytes:
        """Starts a routine, stops it, or asks for its results."""
        return self._native.control_routine(control, id, data)

    def start_routine(self, id: int, data: bytes = b"") -> bytes:
        """Starts a routine, and returns what it says."""
        return self.control_routine(RoutineControl.START, id, data)

    def stop_routine(self, id: int, data: bytes = b"") -> bytes:
        """Stops a routine, and returns what it says."""
        return self.control_routine(RoutineControl.STOP, id, data)

    def routine_results(self, id: int, data: bytes = b"") -> bytes:
        """The results of a routine."""
        return self.control_routine(RoutineControl.RESULTS, id, data)

    def read_memory(
        self, address: int, size: int, *, lengths: tuple[int, int] = (4, 4)
    ) -> bytes:
        """Reads memory. `lengths` is how many bytes the address and the size have."""
        return self._native.read_memory((address, size, *lengths))

    def write_memory(
        self, address: int, data: bytes, *, lengths: tuple[int, int] = (4, 4)
    ) -> None:
        """Writes memory in one request."""
        self._native.write_memory((address, len(data), *lengths), data)

    def download(
        self,
        address: int,
        data: bytes,
        *,
        size: int | None = None,
        format: int = 0,
        lengths: tuple[int, int] = (4, 4),
        progress: Progress | None = None,
    ) -> None:
        """Writes memory in blocks. `progress` gets how many bytes were taken; if it raises
        something, the transfer ends. `size` is the one in the memory, if `format` says that
        the data is compressed."""
        area = (address, len(data) if size is None else size, *lengths)
        self._native.download(area, format, data, progress)

    def upload(
        self,
        address: int,
        size: int,
        *,
        format: int = 0,
        lengths: tuple[int, int] = (4, 4),
        progress: Progress | None = None,
    ) -> bytes:
        """Reads memory in blocks."""
        return self._native.upload((address, size, *lengths), format, progress)

    def write_file(
        self,
        path: str,
        data: bytes,
        *,
        replace: bool = False,
        progress: Progress | None = None,
    ) -> None:
        """Writes a file, or replaces it."""
        self._native.write_file(path, data, replace, progress)

    def read_file(self, path: str, *, progress: Progress | None = None) -> bytes:
        """Reads a file."""
        return self._native.read_file(path, progress)

    def read_directory(self, path: str) -> bytes:
        """Lists a directory. How the list looks, the manufacturer knows."""
        return self._native.read_directory(path)

    def delete_file(self, path: str) -> None:
        """Deletes a file."""
        self._native.delete_file(path)

    def flash(
        self,
        image: Image,
        settings: Flash | None = None,
        *,
        progress: Callable[[str, int, int], object] | None = None,
    ) -> bytes:
        """Programs the control unit: changes the session, unlocks, erases, writes, checks and
        restarts. Returns what the check said.

        `progress` gets what is being done, and how many of all bytes are written. If it raises
        something, this ends, and the control unit has no complete program."""
        how = settings or Flash()
        return self._native.flash(
            image.segments,
            how.session,
            how.security,
            how.erase,
            how.check,
            how.reset,
            how.format,
            how.lengths,
            how.retries,
            progress,
        )


class Endpoint:
    """Several control units on one bus."""

    def __init__(self, bus: BusABC) -> None:
        self._native = _native.UdsEndpoint(bus)

    def connect(
        self,
        address: Address,
        *,
        timeout: float | None = None,
        pending_timeout: float | None = None,
        **options: Any,
    ) -> Client:
        """A client for one of them, with the parameters of `Client`."""
        client = Client.__new__(Client)
        client._native = self._native.connect(address, timeout, pending_timeout, options)
        return client

    def request_all(
        self,
        request: bytes,
        *,
        id: int = FUNCTIONAL,
        is_extended_id: bool | None = None,
        timeout: float | None = None,
    ) -> dict[int, bytes]:
        """Sends a request to all control units at once. Returns the answers of those with a
        client here, by the identifier that they send with. Refusals start with 0x7F."""
        extended = id > 0x7FF if is_extended_id is None else is_extended_id
        return dict(self._native.request_all(id, extended, request, timeout))


class Server:
    """A simulated control unit. It answers without the GIL, except in the functions.

    :param data: the data by its identifiers.
    :param writable: the identifiers whose data can be written.
    :param dtcs: the status of each fault code.
    :param memory: the memory areas by their addresses.
    :param files: the files by their paths.
    :param routines: functions by their identifiers. Each gets a `RoutineControl` and data,
        returns data or nothing, and refuses by raising `NegativeResponse`.
    :param security: the seed, and a function that gets the level and the seed and returns the
        key.
    :param functional: the identifier of requests to all control units, such as `FUNCTIONAL`.
    :param options: those of `isotp.IsoTp`.
    """

    def __init__(
        self,
        bus: BusABC,
        address: Address,
        *,
        data: Mapping[int, bytes] | None = None,
        writable: Iterable[int] = (),
        dtcs: Mapping[int, int] | None = None,
        memory: Mapping[int, bytes] | None = None,
        files: Mapping[str, bytes] | None = None,
        routines: Mapping[int, Callable[[int, bytes], bytes | None]] | None = None,
        security: tuple[bytes, Callable[[int, bytes], bytes]] | None = None,
        functional: int | None = None,
        **options: Any,
    ) -> None:
        can_write = set(writable)
        self._native = _native.UdsServer(
            bus,
            address,
            None if functional is None else (functional, functional > 0x7FF),
            {id: (value, id in can_write) for id, value in (data or {}).items()},
            dict(dtcs or {}),
            dict(memory or {}),
            dict(files or {}),
            dict(routines or {}),
            security,
            options,
        )

    def __enter__(self) -> Server:
        return self

    def __exit__(self, *args: object) -> None:
        self.stop()

    @property
    def session(self) -> int:
        """The session that it is in."""
        return self._native.state()[0]

    @property
    def unlocked(self) -> int | None:
        """The level that is unlocked, if any."""
        return self._native.state()[1]

    def data(self, id: int) -> bytes | None:
        """The data of an identifier."""
        return self._native.data(id)

    def set_data(self, id: int, data: bytes) -> None:
        """Changes the data of an identifier."""
        self._native.set_data(id, data)

    def set_dtc(self, code: int, status: int) -> None:
        """Changes the status of a fault code, or adds it."""
        self._native.set_dtc(code, status)

    def memory(self, address: int) -> bytes | None:
        """The memory area that starts at an address."""
        return self._native.memory(address)

    def file(self, path: str) -> bytes | None:
        """The content of a file."""
        return self._native.file(path)

    def stop(self) -> None:
        """Ends the control unit. Doing it again does nothing."""
        self._native.stop()
