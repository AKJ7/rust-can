"""CAN and LIN buses, log files and protocols, written in Rust.

The names are python-can's, so `import rust_can as can` is enough for many programs that use
that. python-can itself isn't needed. For it, there is a plugin; see `rust_can.plugin`.
"""

import logging
import os
import pathlib
from importlib.metadata import PackageNotFoundError
from importlib.metadata import version as _version
from typing import Any as _Any

# Windows wheels have the program that runs 32-bit J2534 and RP1210 drivers. It can't be
# found by itself, as the running program is Python.
_bridge = pathlib.Path(__file__).with_name("rust-can-bridge32.exe")
if os.name == "nt" and _bridge.exists():
    os.environ.setdefault("RUST_CAN_BRIDGE", str(_bridge))

from . import (  # noqa: E402
    bit_timing,
    broadcastmanager,
    bus,
    exceptions,
    interface,
    interfaces,
    io,
    listener,
    message,
    notifier,
    typechecking,
)
from .bit_timing import BitTiming, BitTimingFd  # noqa: E402
from .broadcastmanager import (  # noqa: E402
    CyclicSendTaskABC,
    LimitedDurationCyclicSendTaskABC,
    ModifiableCyclicTaskABC,
    RestartableCyclicTaskABC,
)
from .bus import BusABC, BusState, BusStats, CanProtocol, RustBus  # noqa: E402
from .exceptions import (  # noqa: E402
    CanError,
    CanInitializationError,
    CanInterfaceNotImplementedError,
    CanOperationError,
    CanTimeoutError,
)
from .frame_batch import FrameBatch  # noqa: E402
from .interface import Bus, detect_available_configs  # noqa: E402
from .interfaces import VALID_INTERFACES  # noqa: E402
from .io import (  # noqa: E402
    ASCReader,
    ASCWriter,
    BLFReader,
    BLFWriter,
    CanutilsLogReader,
    CanutilsLogWriter,
    CSVReader,
    CSVWriter,
    Logger,
    LogReader,
    MessageSync,
    MF4Reader,
    MF4Writer,
    Printer,
    SqliteReader,
    SqliteWriter,
    TRCReader,
    TRCWriter,
)
from .listener import (  # noqa: E402
    AsyncBufferedReader,
    BufferedReader,
    Listener,
    RedirectReader,
)
from .message import Message, XlFields  # noqa: E402
from .notifier import Notifier  # noqa: E402

#: Options that :func:`Bus` uses where it is given none.
rc: dict[str, _Any] = {}

#: Finds channels. The same as `detect_available_configs`, which is python-can's name.
detect = detect_available_configs

try:
    __version__ = _version("rust-can-python")
except PackageNotFoundError:
    # Not installed, but imported from its sources.
    __version__ = "0"

logging.getLogger(__name__).addHandler(logging.NullHandler())

__all__ = [
    "VALID_INTERFACES",
    "ASCReader",
    "ASCWriter",
    "AsyncBufferedReader",
    "BLFReader",
    "BLFWriter",
    "BitTiming",
    "BitTimingFd",
    "BufferedReader",
    "Bus",
    "BusABC",
    "BusState",
    "BusStats",
    "CSVReader",
    "CSVWriter",
    "CanError",
    "CanInitializationError",
    "CanInterfaceNotImplementedError",
    "CanOperationError",
    "CanProtocol",
    "CanTimeoutError",
    "CanutilsLogReader",
    "CanutilsLogWriter",
    "CyclicSendTaskABC",
    "FrameBatch",
    "LimitedDurationCyclicSendTaskABC",
    "Listener",
    "LogReader",
    "Logger",
    "MF4Reader",
    "MF4Writer",
    "Message",
    "MessageSync",
    "ModifiableCyclicTaskABC",
    "Notifier",
    "Printer",
    "RedirectReader",
    "RestartableCyclicTaskABC",
    "RustBus",
    "SqliteReader",
    "SqliteWriter",
    "TRCReader",
    "TRCWriter",
    "XlFields",
    "bit_timing",
    "broadcastmanager",
    "bus",
    "detect",
    "detect_available_configs",
    "exceptions",
    "interface",
    "interfaces",
    "io",
    "listener",
    "message",
    "notifier",
    "rc",
    "typechecking",
]
