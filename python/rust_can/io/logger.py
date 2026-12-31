"""`Logger`, which chooses a writer by the extension."""

from __future__ import annotations

import gzip
from typing import Any

from ..typechecking import StringPathLike
from ._formats import (
    ASCWriter,
    BLFWriter,
    CanutilsLogWriter,
    CSVWriter,
    MF4Writer,
    PcapNgWriter,
    PcapWriter,
    TRCWriter,
)
from .generic import BinaryIOMessageWriter, MessageWriter
from .player import find, suffixes
from .printer import Printer
from .sqlite import SqliteWriter

#: The writer of each extension. Others can be added, also as an entry point in the group
#: `can.io.message_writer`.
MESSAGE_WRITERS: dict[str, type[MessageWriter]] = {
    ".asc": ASCWriter,
    ".blf": BLFWriter,
    ".csv": CSVWriter,
    ".db": SqliteWriter,
    ".log": CanutilsLogWriter,
    ".mf4": MF4Writer,
    ".pcap": PcapWriter,
    ".pcapng": PcapNgWriter,
    ".trc": TRCWriter,
    ".txt": Printer,
}


def Logger(filename: StringPathLike | None, **kwargs: Any) -> MessageWriter:  # noqa: N802
    """Creates a log file, or with `append=True` goes on with one. The extension says the
    format, and can be followed by `.gz`. Without a name, messages are printed.

    :raises ValueError: if there is no writer for the extension.
    """
    if filename is None:
        return Printer(**kwargs)
    suffix, compressed = suffixes(filename)
    writer = find("writer", "can.io.message_writer", MESSAGE_WRITERS, suffix)
    file: Any = filename
    # Printer is not native.
    if compressed and (writer is Printer or not writer.__module__.startswith("rust_can.")):
        kind = "b" if issubclass(writer, BinaryIOMessageWriter) else "t"
        file = gzip.open(filename, ("a" if kwargs.get("append") else "w") + kind)
    opened: MessageWriter = writer(file, **kwargs)
    return opened
