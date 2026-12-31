"""The readers and writers of the formats that the native part knows."""

from __future__ import annotations

import os
from typing import Any

from .._native_files import Events, File, NativeReader, NativeWriter, refuse_database
from .generic import BinaryIOMessageReader, BinaryIOMessageWriter


class _Reader(NativeReader, BinaryIOMessageReader):
    _python_can = False


class ASCReader(_Reader):
    """Reads Vector's ASC files."""

    _format = "asc"

    def __init__(self, file: File, relative_timestamp: bool = True, **kwargs: Any) -> None:
        """
        :param file: a path, or a file that is open for reading, in binary or text mode.
        :param relative_timestamp: whether times are since the start of the measurement, as
            in python-can, instead of since 1970.
        """
        self._relative = relative_timestamp
        super().__init__(file, **kwargs)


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


class PcapReader(_Reader):
    """Reads the CAN frames in pcap files, as of Wireshark and tcpdump. Not in python-can."""

    _format = "pcap"


class PcapNgReader(_Reader):
    """Reads the CAN frames in pcapng files, as of Wireshark. Not in python-can."""

    _format = "pcapng"


class TRCReader(_Reader):
    """Reads PEAK's trace files."""

    _format = "trc"


class _Writer(NativeWriter, BinaryIOMessageWriter):
    pass


class ASCWriter(Events, _Writer):
    """Writes Vector's ASC files."""

    _format = "asc"


class BLFWriter(Events, _Writer):
    """Writes Vector's BLF files.

    A Python file instead of a path gets no end time and number of messages in its header.
    """

    _format = "blf"
    _appends = True


class CanutilsLogWriter(_Writer):
    """Writes what `candump -l` does."""

    _format = "log"
    _appends = True
    _default_channel = "vcan0"


class CSVWriter(_Writer):
    """Writes python-can's CSV files."""

    _format = "csv"
    _appends = True


class MF4Writer(_Writer):
    """Writes ASAM MDF 4 files, without asammdf.

    A Python file instead of a path stays marked as unfinished, which readers understand.
    """

    _format = "mf4"

    def __init__(
        self,
        file: File,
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
        refuse_database(database)
        super().__init__(file, compression_level=compression_level, **kwargs)


class PcapWriter(_Writer):
    """Writes pcap files, for Wireshark and tcpdump. They have no channels. Not in python-can."""

    _format = "pcap"


class PcapNgWriter(_Writer):
    """Writes pcapng files, for Wireshark. Not in python-can."""

    _format = "pcapng"


class TRCWriter(_Writer):
    """Writes PEAK's trace files."""

    _format = "trc"
