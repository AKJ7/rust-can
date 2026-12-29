"""The exceptions of buses, with python-can's names."""

from __future__ import annotations

import contextlib
from collections.abc import Iterator


class CanError(Exception):
    """Something went wrong with a bus.

    :ivar error_code: the number that the driver or the operating system gave, if any.
    """

    def __init__(self, message: str = "", error_code: int | None = None) -> None:
        self.error_code = error_code
        if error_code is not None:
            message = f"{message} [Error Code {error_code}]"
        super().__init__(message)


class CanInterfaceNotImplementedError(CanError, NotImplementedError):
    """The interface doesn't exist, doesn't work on this system, or its driver is missing."""


class CanInitializationError(CanError):
    """A bus could not be opened."""


class CanOperationError(CanError):
    """Something failed on an open bus."""


class CanTimeoutError(CanError, TimeoutError):
    """Something took too long."""


@contextlib.contextmanager
def error_check(
    error_message: str | None = None,
    exception_type: type[CanError] = CanOperationError,
) -> Iterator[None]:
    """Turns any exception in a `with` block into one of these."""
    try:
        yield
    except CanError:
        raise
    except Exception as error:
        raise exception_type(error_message or str(error)) from error
