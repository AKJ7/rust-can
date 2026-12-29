"""SQLite databases of messages, as python-can writes them."""

from __future__ import annotations

import os
import pathlib
from collections.abc import Iterator
from typing import Any

from .. import _native
from ..message import Message
from .generic import MessageReader, MessageWriter


def _check(file: Any, table_name: str) -> pathlib.Path:
    if not isinstance(file, (str, os.PathLike)):
        raise TypeError("an SQLite database needs a path")
    if table_name != "messages":
        raise NotImplementedError("the table is always called `messages` here")
    return pathlib.Path(file)


class SqliteReader(MessageReader):
    """Reads an SQLite database."""

    def __init__(
        self, file: str | os.PathLike[str], table_name: str = "messages", **kwargs: Any
    ) -> None:
        super().__init__(file)
        path = _check(file, table_name)
        self._reader = _native.Reader(path, None, "sqlite", False, False)

    def __iter__(self) -> Iterator[Message]:
        while messages := self._reader.read():
            yield from messages

    def stop(self) -> None:
        """Closes the database."""
        self._reader.close()


class SqliteWriter(MessageWriter):
    """Writes an SQLite database. Messages are added to those of one that exists."""

    def __init__(
        self, file: str | os.PathLike[str], table_name: str = "messages", **kwargs: Any
    ) -> None:
        super().__init__(file)
        path = _check(file, table_name)
        self._writer = _native.Writer(path, None, False, "sqlite", None, None, True)

    def on_message_received(self, msg: Message) -> None:
        """Writes a message."""
        self._writer.write(msg)

    def stop(self) -> None:
        """Writes what is left and closes the database."""
        self._writer.finish()
