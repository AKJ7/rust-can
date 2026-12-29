"""The backends and log files of rust-can for python-can.

After installing this, python-can knows the interfaces: `can.Bus("can0",
interface="rust_socketcan")`. The classes for log files are here, with python-can's names.
"""

import os
import pathlib

from .bus import RustBus
from .io import (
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
    MF4Reader,
    MF4Writer,
    TRCReader,
    TRCWriter,
)

__all__ = [
    "ASCReader",
    "ASCWriter",
    "BLFReader",
    "BLFWriter",
    "CSVReader",
    "CSVWriter",
    "CanutilsLogReader",
    "CanutilsLogWriter",
    "LogReader",
    "Logger",
    "RustBus",
    "MF4Reader",
    "MF4Writer",
    "TRCReader",
    "TRCWriter",
]

# Windows wheels have the program that runs 32-bit J2534 and RP1210 drivers. It can't be
# found by itself, as the running program is Python.
_bridge = pathlib.Path(__file__).with_name("rust-can-bridge32.exe")
if os.name == "nt" and _bridge.exists():
    os.environ.setdefault("RUST_CAN_BRIDGE", str(_bridge))
