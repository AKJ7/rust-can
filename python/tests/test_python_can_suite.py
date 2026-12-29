"""Runs python-can's own tests with the classes and interfaces of this package.

They are not in python-can's wheel. PYTHON_CAN_SOURCE names a checkout of the version that is
installed; without it, this is skipped.
"""

import contextlib
import os
import sys
import unittest
from unittest import mock

import can
import can.io.logger
import can.io.player
import pytest

import rust_can

SOURCE = os.environ.get("PYTHON_CAN_SOURCE")
if not SOURCE:
    pytest.skip("PYTHON_CAN_SOURCE is not set", allow_module_level=True)

# Those that are `None` below test what is different here on purpose.
sys.path.insert(0, SOURCE)
# Python has a package of this name too.
sys.modules.pop("test", None)

from test import back2back_test, logformats_test  # noqa: E402

FORMATS = ["ASC", "BLF", "CanutilsLog", "CSV", "MF4", "TRC"]
READERS = {f"{name}Reader": getattr(rust_can, f"{name}Reader") for name in FORMATS}
WRITERS = {f"{name}Writer": getattr(rust_can, f"{name}Writer") for name in FORMATS}


BASE = logformats_test.TestAscFileFormat.__base__
set_up = BASE._setup_instance_helper


def set_up_for_ours(self, writer, reader, **kwargs):
    # There is no `log_event`, and only candump's logs can be appended to.
    kwargs["check_comments"] = False
    kwargs["test_append"] = writer is rust_can.CanutilsLogWriter
    # Without details, they are read as Linux gives them, as python-can does with such files.
    kwargs["check_error_frames"] = (
        kwargs.get("check_error_frames", True) and writer is not rust_can.CanutilsLogWriter
    )
    set_up(self, writer, reader, **kwargs)


@contextlib.contextmanager
def swapped():
    """python-can with the classes of this package."""
    with (
        mock.patch.multiple(can, **READERS, **WRITERS),
        mock.patch.object(BASE, "_setup_instance_helper", set_up_for_ours),
        mock.patch.dict(can.io.player.MESSAGE_READERS, rust_can.io._READERS),
        mock.patch.dict(can.io.logger.MESSAGE_WRITERS, rust_can.io._WRITERS),
    ):
        yield


class Swapped:
    def __init__(self, *args, **kwargs):
        with swapped():
            super().__init__(*args, **kwargs)

    def run(self, result=None):
        with swapped():
            return super().run(result)


class TestAsc(Swapped, logformats_test.TestAscFileFormat):
    # CAN FD has no remote frames.
    test_read_can_fd_remote_message = None
    # Nor error frames of its own.
    test_read_can_and_canfd_error_frames = None
    # A classic frame with 64 bytes.
    test_write = None
    # Times are not cut off to milliseconds.
    test_write_millisecond_handling = None


class TestBlf(Swapped, logformats_test.TestBlfFileFormat):
    # Their identifiers and lengths are not possible, so these messages are skipped.
    test_can_message = None
    test_can_message_2 = None
    test_can_fd_message = None
    test_can_fd_message_64 = None
    # The same, but in an error frame. They are left out.
    test_can_error_frame_ext = None


class TestCanutils(Swapped, logformats_test.TestCanutilsFileFormat):
    pass


class TestCsv(Swapped, logformats_test.TestCsvFileFormat):
    pass


class TestTrcGenerated(Swapped, logformats_test.TestTrcFileFormatGen):
    # Only version 2.1 is written.
    test_not_supported_version = None


class TestExtensions(Swapped, logformats_test.ReaderWriterExtensionTest):
    pass


class TestVirtual(back2back_test.Back2BackTestCase):
    INTERFACE_1 = INTERFACE_2 = "rust_virtual"


@unittest.skipUnless(os.environ.get("CANBUS_TEST_VCAN"), "needs vcan interfaces")
class TestSocketcan(back2back_test.Back2BackTestCase):
    INTERFACE_1 = INTERFACE_2 = "rust_socketcan"
    CHANNEL_1 = CHANNEL_2 = "vcan0"


class TestUdpMulticast(back2back_test.Back2BackTestCase):
    INTERFACE_1 = INTERFACE_2 = "rust_udp_multicast"
    CHANNEL_1 = CHANNEL_2 = "239.74.163.2"


class TestAgainstPythonsUdpMulticast(back2back_test.Back2BackTestCase):
    INTERFACE_1 = "rust_udp_multicast"
    INTERFACE_2 = "udp_multicast"
    CHANNEL_1 = CHANNEL_2 = "239.74.163.3"
    # python-can can't receive its own messages here.
    test_unique_message_instances = None
