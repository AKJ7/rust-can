"""CANopen (CiA 301, 305 and 306): controlling a network, and simulating devices.

    with rust_can.Bus(interface="socketcan", channel="can0") as bus:
        network = canopen.Network(bus)
        node = network.node(5)
        print(node.read(0x1008, kind="str"))
        node.write(0x1017, 0, 500, kind="u16")
        node.command(canopen.NmtCommand.START)

The kinds of values are `bool`, `u8` to `u64`, `i8` to `i64`, `f32`, `f64`, `str`, and `bytes`
for everything else. A network takes the messages of its bus object, so open a second bus on
the same channel to receive others.
"""

from __future__ import annotations

import dataclasses
import enum
import os
import pathlib
import struct
from typing import TYPE_CHECKING, Any, Union

from . import _native
from ._native import CanOpenEvent
from .exceptions import CanOperationError

if TYPE_CHECKING:
    from .bus import BusABC

__all__ = [
    "CanOpenEvent",
    "Identity",
    "LocalNode",
    "Mapping",
    "Network",
    "NmtCommand",
    "NmtState",
    "ObjectEntry",
    "PdoConfig",
    "RemoteNode",
    "SdoAbort",
    "from_bytes",
    "objects",
    "to_bytes",
]

Value = Union[bool, int, float, str, bytes]
Eds = Union[str, "os.PathLike[str]", bytes]


class SdoAbort(CanOperationError):
    """The other node refused to transfer an object, or gave up."""

    def __init__(self, message: str, code: int, index: int, subindex: int) -> None:
        super().__init__(message)
        self.code = code
        self.index = index
        self.subindex = subindex


class NmtState(enum.IntEnum):
    """What a node is doing."""

    INITIALISING = 0
    STOPPED = 4
    OPERATIONAL = 5
    PRE_OPERATIONAL = 127


class NmtCommand(enum.IntEnum):
    """What a node is told to do."""

    START = 1
    STOP = 2
    ENTER_PRE_OPERATIONAL = 128
    RESET_NODE = 129
    RESET_COMMUNICATION = 130


@dataclasses.dataclass(frozen=True)
class Identity:
    """Which device it is (object 1018)."""

    vendor: int
    product: int
    revision: int
    serial: int


@dataclasses.dataclass(frozen=True)
class Mapping:
    """An object in a PDO, and its length."""

    index: int
    subindex: int
    bits: int


@dataclasses.dataclass
class PdoConfig:
    """What a PDO has in it, and when it is sent."""

    id: int
    mapping: list[Mapping]
    enabled: bool = True
    transmission_type: int = 254
    #: In steps of 100 µs.
    inhibit_time: int | None = None
    #: In milliseconds.
    event_timer: int | None = None
    sync_start: int | None = None
    is_extended_id: bool = False

    def unpack(self, data: bytes) -> list[int]:
        """The raw values in the data of a PDO, which `from_bytes` can turn into others."""
        if 8 * len(data) < sum(mapped.bits for mapped in self.mapping):
            raise ValueError("the PDO is shorter than its mapping")
        rest = int.from_bytes(data, "little")
        values = []
        for mapped in self.mapping:
            values.append(rest & ((1 << mapped.bits) - 1))
            rest >>= mapped.bits
        return values

    def pack(self, values: list[int]) -> bytes:
        """The data of a PDO with these raw values."""
        if len(values) != len(self.mapping):
            raise ValueError(f"the PDO has {len(self.mapping)} values, not {len(values)}")
        result = shift = 0
        for mapped, value in zip(self.mapping, values):
            if not -(1 << mapped.bits) < 2 * value < 2 << mapped.bits:
                raise ValueError(f"{value} doesn't fit into {mapped.bits} bits")
            result |= (value & ((1 << mapped.bits) - 1)) << shift
            shift += mapped.bits
        return result.to_bytes((shift + 7) // 8, "little")


@dataclasses.dataclass(frozen=True)
class ObjectEntry:
    """An object in an EDS or DCF. `kind` is the one to read and write it with."""

    index: int
    subindex: int
    name: str
    kind: str
    writable: bool
    value: Value


# The numbers of the data types in CiA 301.
_KINDS = {
    0x01: "bool",
    0x02: "i8",
    0x03: "i16",
    0x04: "i32",
    0x05: "u8",
    0x06: "u16",
    0x07: "u32",
    0x08: "f32",
    0x09: "str",
    0x10: "i24",
    0x11: "f64",
    0x12: "i40",
    0x13: "i48",
    0x14: "i56",
    0x15: "i64",
    0x16: "u24",
    0x18: "u40",
    0x19: "u48",
    0x1A: "u56",
    0x1B: "u64",
}
_FLOATS = {"f32": "<f", "f64": "<d"}
_INTEGERS = {kind for kind in _KINDS.values() if kind[1:].isdigit()} - set(_FLOATS)


def from_bytes(data: bytes, kind: str) -> Any:
    """The value of an object, which has as many bytes as its kind."""
    if kind == "bytes":
        return data
    if kind == "str":
        return data.split(b"\0")[0].decode("latin-1")
    if kind == "bool":
        length = 1
    elif kind in _FLOATS or kind in _INTEGERS:
        length = int(kind[1:]) // 8
    else:
        raise ValueError(f"there is no kind {kind!r}")
    if len(data) != length:
        raise ValueError(f"{len(data)} bytes are no {kind}")
    if kind == "bool":
        return data != b"\0"
    if kind in _FLOATS:
        return struct.unpack(_FLOATS[kind], data)[0]
    return int.from_bytes(data, "little", signed=kind[0] == "i")


def to_bytes(value: Value, kind: str) -> bytes:
    """The bytes of an object's value."""
    if kind == "bytes":
        if not isinstance(value, (bytes, bytearray, memoryview)):
            raise TypeError("a value that is not bytes needs its kind, such as 'u16'")
        return bytes(value)
    if kind == "str":
        return str(value).encode("latin-1")
    if kind == "bool":
        return bytes([bool(value)])
    if isinstance(value, (str, bytes)):
        raise TypeError(f"{value!r} is no {kind}")
    if kind in _FLOATS:
        return struct.pack(_FLOATS[kind], value)
    if kind not in _INTEGERS:
        raise ValueError(f"there is no kind {kind!r}")
    if value != int(value):
        raise ValueError(f"{value} is no {kind}")
    try:
        return int(value).to_bytes(int(kind[1:]) // 8, "little", signed=kind[0] == "i")
    except OverflowError:
        raise ValueError(f"{value} doesn't fit into {kind}") from None


def _content(eds: Eds) -> bytes:
    return eds if isinstance(eds, bytes) else pathlib.Path(eds).read_bytes()


def objects(eds: Eds) -> list[ObjectEntry]:
    """The objects in an EDS or DCF: the path of a file, or its content as bytes."""
    found = []
    for index, subindex, name, data_type, writable, data in _native.canopen_objects(
        _content(eds)
    ):
        kind = _KINDS.get(data_type, "bytes")
        value: Value = data
        try:
            value = from_bytes(data, kind)
        except ValueError:
            kind = "bytes"
        found.append(ObjectEntry(index, subindex, name, kind, writable, value))
    return found


class Network:
    """The controlling side of a network. It watches the nodes in a thread of its own.

    :param sdo_timeout: how long a node may take for each answer about an object, in seconds.
    """

    def __init__(self, bus: BusABC, *, sdo_timeout: float | None = None) -> None:
        self._native = _native.Network(bus, sdo_timeout)

    def node(self, node_id: int) -> RemoteNode:
        """A node, whether it is there or not."""
        return RemoteNode(self, self._native.node(node_id))

    def add_device(
        self, eds: Eds, node_id: int | None = None, *, start_operational: bool = False
    ) -> LocalNode:
        """Simulates a device with the objects of an EDS or DCF. Without a node-ID, it waits
        for one from an LSS master."""
        content = _content(eds)
        return LocalNode(self, self._native.add_device(content, node_id, start_operational))

    def scan(self) -> list[int]:
        """The node-IDs of all nodes that answer."""
        return list(self._native.scan())

    def command_all(self, command: NmtCommand) -> None:
        """Tells all nodes to do something."""
        self._native.command_all(command)

    def sync(self, period: float | None, overflow: int | None = None) -> None:
        """Sends SYNC every `period` seconds, or stops that with `None`. With `overflow`, it
        has a counter that starts over after that."""
        self._native.sync(period, overflow)

    def send_sync(self) -> None:
        """Sends SYNC once."""
        self._native.send_sync()

    def send_time(self) -> None:
        """Sends the time of this computer."""
        self._native.send_time()

    def send_pdo(self, id: int, data: bytes, *, is_extended_id: bool = False) -> None:
        """Sends a PDO. `PdoConfig.pack` makes the data."""
        self._native.send_pdo(id, is_extended_id, data)

    def request_pdo(self, id: int, length: int, *, is_extended_id: bool = False) -> None:
        """Asks for a PDO with a remote frame, which not every node answers."""
        self._native.request_pdo(id, is_extended_id, length)

    def recv_event(self, timeout: float | None = None) -> CanOpenEvent | None:
        """The next thing that happened, or `None` after `timeout` seconds.

        By its `kind`, its `value` is:

        - `boot_up`, `lost`: nothing
        - `state`: the `NmtState`
        - `emergency`: the error code, the error register, and the manufacturer's five bytes
        - `pdo`: the identifier and the data
        - `sync`: the counter, or `None`
        - `time`: seconds since 1970
        """
        return self._native.recv_event(timeout)

    # LSS

    def lss_switch_all(self, configure: bool) -> None:
        """Opens or closes the configuration of all LSS slaves. Opened, there may only be one
        for most of the other requests."""
        self._native.lss("switch_all", [int(configure)])

    def lss_switch(self, identity: Identity) -> bool:
        """Opens the configuration of one slave. Returns whether it is there."""
        return bool(self._native.lss("switch", list(dataclasses.astuple(identity))))

    def lss_fast_scan(self) -> Identity | None:
        """Finds a slave without a node-ID, and opens its configuration."""
        found = self._native.lss("fast_scan", [])
        return Identity(*found) if isinstance(found, tuple) else None

    def lss_identity(self) -> Identity | None:
        """The identity of the slave whose configuration is open."""
        found = self._native.lss("identity", [])
        return Identity(*found) if isinstance(found, tuple) else None

    def lss_node_id(self) -> int | None:
        """The node-ID of the slave whose configuration is open, if it has one."""
        found = self._native.lss("node_id", [])
        return found if type(found) is int else None

    def lss_set_node_id(self, node_id: int | None) -> None:
        """Gives the slave a node-ID, or takes it away."""
        self._native.lss("set_node_id", [] if node_id is None else [node_id])

    def lss_set_bitrate(self, bitrate: int) -> None:
        """Gives the slave a bitrate, for `lss_activate_bitrate`."""
        self._native.lss("set_bitrate", [bitrate])

    def lss_activate_bitrate(self, delay: float) -> None:
        """All slaves stop sending, change to the bitrate after `delay` seconds, and send again
        after the same time."""
        self._native.lss("activate_bitrate", [round(delay * 1000)])

    def lss_store(self) -> None:
        """The slave keeps its node-ID and bitrate."""
        self._native.lss("store", [])

    def lss_identify(
        self,
        vendor: int,
        product: int,
        revisions: tuple[int, int] = (0, 0xFFFF_FFFF),
        serials: tuple[int, int] = (0, 0xFFFF_FFFF),
    ) -> bool:
        """Whether there are slaves with a revision and serial number in these ranges."""
        return bool(self._native.lss("identify", [vendor, product, *revisions, *serials]))

    def lss_identify_unconfigured(self) -> bool:
        """Whether there are slaves without a node-ID."""
        return bool(self._native.lss("identify_unconfigured", []))


class RemoteNode:
    """Another node on the network."""

    def __init__(self, network: Network, native: _native.RemoteNode) -> None:
        # It ends with the last reference.
        self._network = network
        self._native = native

    def __repr__(self) -> str:
        return f"<RemoteNode {self.id}>"

    @property
    def id(self) -> int:
        """Its node-ID."""
        return self._native.id

    @property
    def state(self) -> NmtState | None:
        """What it is doing, or `None` if it wasn't heard yet or not anymore."""
        state = self._native.state()
        return None if state is None else NmtState(state)

    def read(
        self, index: int, subindex: int = 0, *, kind: str = "bytes", block: bool = False
    ) -> Any:
        """Reads an object. `block` is much faster for long ones, but not every node can."""
        return from_bytes(self._native.read(index, subindex, block), kind)

    def write(
        self,
        index: int,
        subindex: int,
        value: Value,
        *,
        kind: str = "bytes",
        block: bool = False,
    ) -> None:
        """Writes an object."""
        self._native.write(index, subindex, to_bytes(value, kind), block)

    def command(self, command: NmtCommand) -> None:
        """Tells the node to do something. It doesn't confirm that: see `wait_for`."""
        self._native.command(command)

    def wait_for(self, state: NmtState, timeout: float | None = None) -> bool:
        """Waits for a state, which needs heartbeats or guarding. Returns whether it came."""
        return self._native.wait_for(state, timeout)

    def watch(self, timeout: float | None) -> None:
        """Expects a heartbeat every `timeout` seconds, or not anymore with `None`. Without
        one, there is the event `lost`."""
        self._native.watch(timeout)

    def guard(self, period: float | None, factor: int = 3) -> None:
        """Asks for the state every `period` seconds, for nodes without heartbeats. After
        `factor` times without an answer, there is the event `lost`."""
        self._native.guard(period, factor)

    def receive_pdo(self, number: int) -> PdoConfig:
        """The settings of a PDO that the node receives, counted from 1."""
        return self._pdo(False, number)

    def transmit_pdo(self, number: int) -> PdoConfig:
        """The settings of a PDO that the node sends, counted from 1."""
        return self._pdo(True, number)

    def configure_receive_pdo(self, number: int, config: PdoConfig) -> None:
        """Changes a PDO that the node receives."""
        self._configure_pdo(False, number, config)

    def configure_transmit_pdo(self, number: int, config: PdoConfig) -> None:
        """Changes a PDO that the node sends."""
        self._configure_pdo(True, number, config)

    def configure(self, eds: Eds) -> None:
        """Writes all objects of an EDS or DCF that can be written."""
        self._native.configure(_content(eds))

    def store_parameters(self, group: int | None = None) -> None:
        """The node keeps its objects, or those of a group."""
        self._native.store_parameters(group)

    def restore_parameters(self, group: int | None = None) -> None:
        """The node goes back to its defaults with the next reset."""
        self._native.restore_parameters(group)

    def _pdo(self, transmit: bool, number: int) -> PdoConfig:
        id, extended, enabled, kind, inhibit, timer, start, mapping = self._native.pdo(
            transmit, number
        )
        objects = [Mapping(*mapped) for mapped in mapping]
        return PdoConfig(id, objects, enabled, kind, inhibit, timer, start, extended)

    def _configure_pdo(self, transmit: bool, number: int, config: PdoConfig) -> None:
        self._native.configure_pdo(
            transmit,
            number,
            (
                config.id,
                config.is_extended_id,
                config.enabled,
                config.transmission_type,
                config.inhibit_time,
                config.event_timer,
                config.sync_start,
                [(mapped.index, mapped.subindex, mapped.bits) for mapped in config.mapping],
            ),
        )


class LocalNode:
    """A simulated device. It is on the network as long as this object exists."""

    def __init__(self, network: Network, native: _native.LocalNode) -> None:
        # It ends with the last reference.
        self._network = network
        self._native = native

    def __repr__(self) -> str:
        return f"<LocalNode {self.id}>"

    @property
    def id(self) -> int | None:
        """Its node-ID, or `None` if it has none yet."""
        return self._native.id()

    @property
    def state(self) -> NmtState:
        """What it is doing."""
        return NmtState(self._native.state())

    def get(self, index: int, subindex: int = 0) -> Any:
        """The value of an object, of the type that the EDS says."""
        kind, data = self._object(index, subindex)
        return from_bytes(data, kind)

    def set(self, index: int, subindex: int, value: Value) -> None:
        """Changes an object, of the type that the EDS says. PDOs with it are sent, if their
        transmission type says so."""
        kind, _ = self._object(index, subindex)
        self._native.set(index, subindex, to_bytes(value, kind))

    def command(self, command: NmtCommand) -> None:
        """Does what a master could tell it to do."""
        self._native.command(command)

    def trigger_pdo(self, number: int) -> None:
        """Sends a PDO, counted from 1."""
        self._native.trigger_pdo(number)

    def raise_error(self, code: int, register: int = 1, data: bytes = bytes(5)) -> None:
        """Reports an error with an emergency message."""
        self._native.raise_error(code, register, data)

    def clear_error(self, code: int) -> None:
        """Reports that an error is gone."""
        self._native.clear_error(code)

    @property
    def errors(self) -> list[int]:
        """The codes of the errors that are there."""
        return self._native.errors()

    def recv_event(self, timeout: float | None = None) -> CanOpenEvent | None:
        """The next thing that happened, or `None` after `timeout` seconds.

        By its `kind`, its `value` is:

        - `state`: the `NmtState`
        - `reset`: whether that was the whole device, and not only its communication
        - `written`: the index and sub-index of an object that was written over the bus
        - `pdo`, `pdo_timeout`: the number of a PDO that was received, or wasn't in time
        - `sync`: the counter, or `None`
        - `time`: seconds since 1970
        - `heartbeat_lost`, `heartbeat_back`: nothing; `node` is whose
        - `guarding_lost`: nothing
        - `save`: nothing; objects should be kept
        - `lss_store`, `lss_bitrate`: the node-ID to keep, and the bitrate to change to
        """
        return self._native.recv_event(timeout)

    def _object(self, index: int, subindex: int) -> tuple[str, bytes]:
        found = self._native.get(index, subindex)
        if found is None:
            raise KeyError(f"the device has no object {index:04X}:{subindex:02X}")
        data_type, data = found
        return _KINDS.get(data_type, "bytes"), data
