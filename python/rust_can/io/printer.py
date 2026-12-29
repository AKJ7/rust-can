"""`Printer`, which shows messages as text."""

from __future__ import annotations

import sys
from typing import IO, Any

from ..message import Message
from ..typechecking import StringPathLike
from .generic import TextIOMessageWriter


class Printer(TextIOMessageWriter):
    """Prints messages, to a file or to where `print` does."""

    def __init__(
        self,
        file: StringPathLike | IO[Any] | None = None,
        append: bool = False,
        **kwargs: Any,
    ) -> None:
        self._is_stdout = file is None or file is sys.stdout
        super().__init__(sys.stdout if file is None else file, mode="a" if append else "w")

    def on_message_received(self, msg: Message) -> None:
        """Prints a message."""
        self.file.write(f"{msg}\n")

    def stop(self) -> None:
        """Closes the file, unless it is standard output."""
        if self._is_stdout:
            self.file.flush()
        else:
            super().stop()
