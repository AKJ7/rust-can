"""Readers and writers of log files, to use instead of those in `can.io`."""

from __future__ import annotations

import gzip
import io
import os
import pathlib
from collections.abc import Iterator
from typing import IO, Any

import can
from can.io.generic import (
    BinaryIOMessageReader,
    BinaryIOMessageWriter,
    MessageReader,
    MessageWriter,
)

from . import _native

_File = str | os.PathLike[str] | IO[Any]


def _path(file: _File) -> pathlib.Path | None:
    """Its path, for the native part to open by itself, which is faster."""
    return pathlib.Path(file) if isinstance(file, (str, os.PathLike)) else None


class _Reader(BinaryIOMessageReader):
    """Reads messages from a file.

    Lines and objects that are malformed are skipped, and logged as warnings.
    """

    _format: str

    def __init__(self, file: _File, **kwargs: Any) -> None:
        """
        :param file: a path, or a file that is open for reading, in binary or text mode.
        """
        self._open(file, relative=False)

    def _open(self, file: _File, relative: bool) -> None:
        super().__init__(file, mode="rb")
        try:
            self._reader = _native.Reader(_path(file), self.file, self._format, relative)
        except BaseException:
            super().stop()
            raise

    def __iter__(self) -> Iterator[can.Message]:
        while messages := self._reader.read():
            yield from messages
        self.stop()

    @property
    def skipped(self) -> int:
        """How many lines or objects were skipped so far. 0 once the file is closed."""
        return self._reader.skipped()

    def stop(self) -> None:
        """Closes the file."""
        self._reader.close()
        super().stop()


class ASCReader(_Reader):
    """Reads Vector's ASC files."""

    _format = "asc"

    def __init__(
        self, file: _File, relative_timestamp: bool = True, **kwargs: Any
    ) -> None:
        """
        :param file: a path, or a file that is open for reading, in binary or text mode.
        :param relative_timestamp: whether times are since the start of the measurement, as
            in python-can, instead of since 1970.
        """
        self._open(file, relative=relative_timestamp)


class BLFReader(_Reader):
    """Reads Vector's BLF files."""

    _format = "blf"


class CanutilsLogReader(_Reader):
    """Reads what `candump -l` writes."""

    _format = "log"


class CSVReader(_Reader):
    """Reads python-can's CSV files."""

    _format = "csv"


class MF4Reader(_Reader):
    """Reads the CAN frames in ASAM MDF 4 files, without asammdf.

    A Python file instead of a path is read into memory.
    """

    _format = "mf4"


class TRCReader(_Reader):
    """Reads PEAK's trace files."""

    _format = "trc"


class _Writer(BinaryIOMessageWriter):
    """Writes messages to a file, which is complete after :meth:`stop`."""

    _format: str
    _default_channel: int | str | None = None

    def __init__(
        self,
        file: _File,
        channel: int | str | None = None,
        append: bool = False,
        compression_level: int = -1,
        **kwargs: Any,
    ) -> None:
        """
        :param file: a path, or a file that is open for writing, in binary or text mode.
        :param channel: the channel of messages that have none. Its number in the file for
            the formats that have those, which count from 1.
        :param append: whether to add to a file. Only for candump's format.
        :param compression_level: how much to compress BLF and MF4 files, from 0 to 9, or -1 for the
            default.
        """
        if append and self._format != "log":
            raise ValueError(f"{type(self).__name__} can't append to a file")
        # python-can's numbers count from 0, and those in files from 1.
        if isinstance(channel, int):
            channel = max(channel - 1, 0)
        path = _path(file)
        if path is not None and append:
            # The native part would replace the file, so it only gets the open one.
            file = gzip.open(path, "ab") if path.suffix.lower() == ".gz" else path
            path = None
        super().__init__(file, mode="ab" if append else "wb")
        try:
            self._writer = _native.Writer(
                path,
                self.file,
                isinstance(self.file, io.TextIOBase),
                self._format,
                self._default_channel if channel is None else channel,
                compression_level if compression_level >= 0 else None,
            )
        except BaseException:
            super().stop()
            raise
        self._size = 0

    def on_message_received(self, msg: can.Message) -> None:
        """Writes a message.

        :raises NotImplementedError: if the format can't hold it. Others can be written after
            that.
        :raises ValueError: if the message is invalid.
        """
        self._writer.write(msg)

    def file_size(self) -> int:
        """About how large the file is, in bytes, counting what is not written yet."""
        size = self._writer.size()
        if size is not None:
            self._size = size
        return self._size

    def stop(self) -> None:
        """Completes and closes the file."""
        try:
            self.file_size()
            self._writer.finish()
        finally:
            super().stop()


class ASCWriter(_Writer):
    """Writes Vector's ASC files."""

    _format = "asc"


class BLFWriter(_Writer):
    """Writes Vector's BLF files.

    A Python file instead of a path gets no end time and number of messages in its header.
    """

    _format = "blf"


class CanutilsLogWriter(_Writer):
    """Writes what `candump -l` does."""

    _format = "log"
    _default_channel = "vcan0"


class CSVWriter(_Writer):
    """Writes python-can's CSV files."""

    _format = "csv"


class MF4Writer(_Writer):
    """Writes ASAM MDF 4 files, without asammdf.

    A Python file instead of a path stays marked as unfinished, which readers understand.
    """

    _format = "mf4"

    def __init__(
        self,
        file: _File,
        database: str | os.PathLike[str] | None = None,
        compression_level: int = -1,
        **kwargs: Any,
    ) -> None:
        """
        :param file: a path, or a file that is open for writing in binary mode.
        :param database: must be `None`, as databases can't be attached here.
        :param compression_level: how much to compress, from 0 to 9, or -1 for the default.
            python-can has only the levels 0 to 2.
        """
        if database is not None:
            raise NotImplementedError("MF4 files can't have a database attached here")
        super().__init__(file, compression_level=compression_level, **kwargs)


class TRCWriter(_Writer):
    """Writes PEAK's trace files."""

    _format = "trc"


_READERS: dict[str, type[_Reader]] = {
    ".asc": ASCReader,
    ".blf": BLFReader,
    ".csv": CSVReader,
    ".log": CanutilsLogReader,
    ".mf4": MF4Reader,
    ".trc": TRCReader,
}
_WRITERS: dict[str, type[_Writer]] = {
    ".asc": ASCWriter,
    ".blf": BLFWriter,
    ".csv": CSVWriter,
    ".log": CanutilsLogWriter,
    ".mf4": MF4Writer,
    ".trc": TRCWriter,
}


def _suffix(filename: str | os.PathLike[str]) -> str:
    path = pathlib.PurePath(filename)
    if path.suffix.lower() == ".gz":
        path = path.with_suffix("")
    return path.suffix.lower()


def LogReader(  # noqa: N802
    filename: str | os.PathLike[str], **kwargs: Any
) -> MessageReader:
    """Like :func:`can.LogReader`, with the readers here where there is one.

    Files ending in `.gz` are decompressed.
    """
    reader = _READERS.get(_suffix(filename))
    if reader is None:
        return can.LogReader(filename, **kwargs)
    return reader(filename, **kwargs)


def Logger(  # noqa: N802
    filename: str | os.PathLike[str] | None, **kwargs: Any
) -> MessageWriter:
    """Like :func:`can.Logger`, with the writers here where there is one.

    Files ending in `.gz` are compressed.
    """
    writer = None if filename is None else _WRITERS.get(_suffix(filename))
    if writer is None:
        return can.Logger(filename, **kwargs)
    return writer(filename, **kwargs)
