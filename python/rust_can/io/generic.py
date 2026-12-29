"""The bases of readers and writers of log files, with python-can's names."""

from __future__ import annotations

import abc
import os
from collections.abc import Iterator
from types import TracebackType
from typing import IO, TYPE_CHECKING, Any

from ..listener import Listener
from ..message import Message
from ..typechecking import StringPathLike

if TYPE_CHECKING:
    from typing_extensions import Self


class _Closing:
    """Calls `stop` at the end of a `with` block."""

    def stop(self) -> None:
        """Closes the file."""

    def __enter__(self) -> Self:
        return self

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc_value: BaseException | None,
        traceback: TracebackType | None,
    ) -> None:
        self.stop()


class MessageReader(_Closing, abc.ABC):
    """Reads messages from a file: iterate over it."""

    @abc.abstractmethod
    def __init__(self, file: StringPathLike | IO[Any], **kwargs: Any) -> None:
        super().__init__()

    @abc.abstractmethod
    def __iter__(self) -> Iterator[Message]: ...


class MessageWriter(_Closing, Listener, abc.ABC):
    """Writes messages to a file, which is complete after `stop`."""

    @abc.abstractmethod
    def __init__(self, file: StringPathLike | IO[Any], **kwargs: Any) -> None:
        super().__init__()


class _OpenFile:
    """Has the file `file`, which it closes in any case, as python-can does."""

    file: IO[Any]

    def _open(self, file: StringPathLike | IO[Any], mode: str) -> None:
        if isinstance(file, (str, os.PathLike)):
            text = {} if "b" in mode else {"encoding": "utf-8", "newline": ""}
            self.file = open(file, mode, **text)  # type: ignore[call-overload]  # noqa: SIM115
        else:
            self.file = file

    def _close(self) -> None:
        self.file.close()


class FileIOMessageReader(_OpenFile, MessageReader, abc.ABC):
    """A reader of one file."""

    _mode = "rb"

    def __init__(self, file: StringPathLike | IO[Any], mode: str = "", **kwargs: Any) -> None:
        super().__init__(file, **kwargs)
        self._open(file, mode or self._mode)

    def stop(self) -> None:
        """Closes the file."""
        self._close()


class FileIOMessageWriter(_OpenFile, MessageWriter, abc.ABC):
    """A writer of one file."""

    _mode = "wb"

    def __init__(self, file: StringPathLike | IO[Any], mode: str = "", **kwargs: Any) -> None:
        super().__init__(file, **kwargs)
        self._open(file, mode or self._mode)

    def file_size(self) -> int:
        """How large the file is so far, in bytes."""
        return self.file.tell()

    def stop(self) -> None:
        """Completes and closes the file."""
        self._close()


class TextIOMessageReader(FileIOMessageReader, abc.ABC):
    """A reader of a text file."""

    _mode = "r"


class TextIOMessageWriter(FileIOMessageWriter, abc.ABC):
    """A writer of a text file."""

    _mode = "w"


class BinaryIOMessageReader(FileIOMessageReader, abc.ABC):
    """A reader of a binary file."""


class BinaryIOMessageWriter(FileIOMessageWriter, abc.ABC):
    """A writer of a binary file."""
