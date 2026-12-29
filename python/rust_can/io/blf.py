"""Where python-can has the classes for BLF files, and the layout of their header."""

from __future__ import annotations

import datetime
import struct
from collections.abc import Sequence

from ._formats import BLFReader, BLFWriter

__all__ = ["FILE_HEADER_STRUCT", "BLFReader", "BLFWriter", "systemtime_to_timestamp"]

#: The signature `LOGG`, the header's size, the number and version of the program and of the
#: format, the sizes of the file with and without compression, the number of objects and one
#: that isn't used, and then the start and the end, each as a Windows `SYSTEMTIME`.
FILE_HEADER_STRUCT = struct.Struct("<4sL8B2Q2L8H8H")


def systemtime_to_timestamp(systemtime: Sequence[int]) -> float:
    """A `SYSTEMTIME` in UTC as seconds since 1970, or 0 if it is no time."""
    year, month, _, day, hour, minute, second, millis = systemtime
    try:
        time = datetime.datetime(
            year, month, day, hour, minute, second, millis * 1000, datetime.timezone.utc
        )
    except ValueError:
        return 0.0
    return time.timestamp()
