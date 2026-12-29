"""Types for annotations, with python-can's names."""

from __future__ import annotations

import os
from collections.abc import Iterable, Sequence
from typing import IO, Any, TypeAlias, TypedDict


class _CanFilterBase(TypedDict):
    can_id: int
    can_mask: int


class CanFilter(_CanFilterBase, total=False):
    """Passes messages whose identifier is that of the filter in all bits of the mask."""

    #: Only for extended identifiers, or only for standard ones. Both if left out.
    extended: bool


CanFilters: TypeAlias = Sequence[CanFilter]
CanData: TypeAlias = bytes | bytearray | int | Iterable[int]
Channel: TypeAlias = int | str | Sequence[int]
FileLike: TypeAlias = IO[Any]
StringPathLike: TypeAlias = str | os.PathLike[str]


class AutoDetectedConfig(TypedDict):
    """What opens a bus that was found. There can be more options."""

    interface: str
    channel: Channel
