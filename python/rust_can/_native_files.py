"""`NativeReader` and `NativeWriter`: what the log files of `rust_can` and those of its
python-can plugin share. The two differ in whose messages they have."""

from __future__ import annotations

import io
import os
import pathlib
import time
from collections.abc import Iterator
from typing import IO, TYPE_CHECKING, Any

from . import _native

if TYPE_CHECKING:
    from .frame_batch import FrameBatch

File = str | os.PathLike[str] | IO[Any]


def _path(file: File) -> pathlib.Path | None:
    """Its path, for the native part to open by itself, which is faster."""
    return pathlib.Path(file) if isinstance(file, (str, os.PathLike)) else None


class NativeReader:
    """Reads messages from a file. Comes before a reader of binary files among the bases.

    Lines and objects that are malformed are skipped, and logged as warnings.
    """

    _format: str
    _python_can: bool
    #: Whether times are since the start of the recording.
    _relative = False

    def __init__(self, file: File, **kwargs: Any) -> None:
        """
        :param file: a path, or a file that is open for reading, in binary or text mode.
        """
        super().__init__(file, mode="rb")  # type: ignore[call-arg]
        try:
            self._reader = _native.Reader(
                _path(file),
                self.file,  # type: ignore[attr-defined]
                self._format,
                self._relative,
                self._python_can,
            )
        except BaseException:
            super().stop()  # type: ignore[misc]
            raise

    def __iter__(self) -> Iterator[Any]:
        while messages := self._reader.read():
            yield from messages
        self.stop()

    def recv_batch(self, timeout: float | None = None, max: int = 65536) -> FrameBatch | None:
        """Reads many messages at once, as numpy arrays. This needs numpy.

        Other threads can run meanwhile.

        :param timeout: means nothing here. Buses have it.
        :param max: how many messages to read at most.
        :return: `None` at the end of the file.
        """
        from .frame_batch import FrameBatch

        columns = self._reader.read_batch(max)
        return None if columns is None else FrameBatch(columns)

    @property
    def skipped(self) -> int:
        """How many lines or objects were skipped so far. 0 once the file is closed."""
        return self._reader.skipped()

    def stop(self) -> None:
        """Closes the file."""
        self._reader.close()
        super().stop()  # type: ignore[misc]


class NativeWriter:
    """Writes messages to a file, which is complete after :meth:`stop`. Comes before a writer
    of binary files among the bases."""

    _format: str
    _default_channel: int | str | None = None
    #: Whether files of the format can be continued.
    _appends = False

    def __init__(
        self,
        file: File,
        channel: int | str | None = None,
        append: bool = False,
        compression_level: int = -1,
        **kwargs: Any,
    ) -> None:
        """
        :param file: a path, or a file that is open for writing, in binary or text mode.
        :param channel: the channel of messages that have none. Its number in the file for
            the formats that have those, which count from 1.
        :param append: whether to go on with a file that exists. For candump's format, CSV and
            BLF. The latter two need a path.
        :param compression_level: how much to compress BLF and MF4 files, from 0 to 9, or -1
            for the default.
        """
        path = _path(file)
        if append and not self._appends:
            raise ValueError(f"{type(self).__name__} can't append to a file")
        if append and path is None and self._format != "log":
            raise ValueError(f"{type(self).__name__} can only append to a file by its path")
        # python-can's numbers count from 0, and those in files from 1.
        if isinstance(channel, int):
            channel = max(channel - 1, 0)
        super().__init__(file, mode="ab" if append else "wb")  # type: ignore[call-arg]
        opened: IO[Any] = self.file  # type: ignore[attr-defined]
        self._last_time: float | None = None
        self._size = 0
        try:
            self._writer = _native.Writer(
                path,
                opened,
                isinstance(opened, io.TextIOBase),
                self._format,
                self._default_channel if channel is None else channel,
                compression_level if compression_level >= 0 else None,
                append,
            )
        except BaseException:
            super().stop()  # type: ignore[misc]
            raise

    def on_message_received(self, msg: Any) -> None:
        """Writes a message.

        :raises NotImplementedError: if the format can't hold it. Others can be written after
            that.
        :raises ValueError: if the message is invalid.
        """
        self._writer.write(msg)
        self._last_time = msg.timestamp

    def _flush_events(self) -> None:
        """Writes what waits for the end of the file. See `Events`."""

    def file_size(self) -> int:
        """About how large the file is, in bytes, counting what is not written yet."""
        size = self._writer.size()
        if size is not None:
            self._size = size
        return self._size

    def stop(self) -> None:
        """Completes and closes the file."""
        try:
            self._flush_events()
            self.file_size()
            self._writer.finish()
        finally:
            super().stop()  # type: ignore[misc]


class Events:
    """For writers of formats that can hold text between the messages."""

    _writer: _native.Writer
    _last_time: float | None

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        # Those that came before the first message, which says what time it is.
        self._events: list[str] = []
        super().__init__(*args, **kwargs)

    def on_message_received(self, msg: Any) -> None:
        """Writes a message."""
        if self._events:
            self._last_time = msg.timestamp
            self._flush_events()
        super().on_message_received(msg)  # type: ignore[misc]

    def _flush_events(self) -> None:
        events, self._events = self._events, []
        for event in events:
            self._writer.write_event(event, self._last_time or time.time())

    def log_event(self, message: str, timestamp: float | None = None) -> None:
        """Writes text that is no message, such as what the user did.

        :param timestamp: when that was. Along with the last message if left out, or the
            first one if there was none yet.
        """
        if not message:
            return
        if timestamp is None:
            timestamp = self._last_time
        if timestamp is None:
            self._events.append(message)
        else:
            self._writer.write_event(message, timestamp)


def refuse_database(database: object) -> None:
    """For MF4 files, to which python-can can attach a database."""
    if database is not None:
        raise NotImplementedError("MF4 files can't have a database attached here")
