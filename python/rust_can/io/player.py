"""`LogReader`, which chooses a reader by the extension, and `MessageSync`."""

from __future__ import annotations

import gzip
import pathlib
import time
from collections.abc import Iterable, Iterator
from importlib.metadata import entry_points
from typing import Any

from ..message import Message
from ..typechecking import StringPathLike
from ._formats import (
    ASCReader,
    BLFReader,
    CanutilsLogReader,
    CSVReader,
    MF4Reader,
    PcapNgReader,
    PcapReader,
    TRCReader,
)
from .generic import BinaryIOMessageReader, MessageReader
from .sqlite import SqliteReader

#: The reader of each extension. Others can be added, also as an entry point in the group
#: `can.io.message_reader`.
MESSAGE_READERS: dict[str, type[MessageReader]] = {
    ".asc": ASCReader,
    ".blf": BLFReader,
    ".csv": CSVReader,
    ".db": SqliteReader,
    ".log": CanutilsLogReader,
    ".mf4": MF4Reader,
    ".pcap": PcapReader,
    ".pcapng": PcapNgReader,
    ".trc": TRCReader,
}


def suffixes(filename: StringPathLike) -> tuple[str, bool]:
    """The extension that says the format, and whether `.gz` follows it."""
    path = pathlib.PurePath(filename)
    compressed = path.suffix.lower() == ".gz"
    if compressed:
        path = path.with_suffix("")
    return path.suffix.lower(), compressed


def find(kind: str, group: str, known: dict[str, Any], suffix: str) -> Any:
    """What reads or writes files with this extension.

    :raises ValueError: if nothing does.
    """
    if suffix not in known:
        for point in entry_points(group=group):
            known.setdefault(point.name, point.load())
    if suffix not in known:
        raise ValueError(f"no {kind} for files that end in `{suffix}`")
    return known[suffix]


def LogReader(filename: StringPathLike, **kwargs: Any) -> MessageReader:  # noqa: N802
    """Opens a log file. The extension says the format, and can be followed by `.gz`.

    :raises ValueError: if there is no reader for the extension.
    """
    suffix, compressed = suffixes(filename)
    reader = find("reader", "can.io.message_reader", MESSAGE_READERS, suffix)
    file: Any = filename
    if compressed and not reader.__module__.startswith("rust_can."):
        file = gzip.open(filename, "rb" if issubclass(reader, BinaryIOMessageReader) else "rt")
    opened: MessageReader = reader(file, **kwargs)
    return opened


class MessageSync:
    """Yields messages at the pace at which they were recorded."""

    def __init__(
        self,
        messages: Iterable[Message],
        timestamps: bool = True,
        gap: float = 0.0001,
        skip: float = 60.0,
    ) -> None:
        """
        :param timestamps: whether to go by the messages' times, instead of only by `gap`.
        :param gap: the least number of seconds between two messages.
        :param skip: a pause that is longer than so many seconds is cut to that. 0 for never.
        """
        self.raw_messages = messages
        self.timestamps = timestamps
        self.gap = gap
        self.skip = skip

    def __iter__(self) -> Iterator[Message]:
        # What the clock shows when a message with the time 0 is due.
        zero: float | None = None
        for msg in self.raw_messages:
            wait = self.gap
            if self.timestamps:
                now = time.perf_counter()
                if zero is None:
                    zero = now - msg.timestamp
                left = zero + msg.timestamp - now
                if self.skip and left > self.skip:
                    zero -= left - self.skip
                    left = self.skip
                wait = max(wait, left)
            if wait > 0:
                time.sleep(wait)
            yield msg
