"""Runs python-can's own tests with this package in its place.

As in `test_python_can_suite`, PYTHON_CAN_SOURCE names a checkout of python-can.
"""

import os
import pathlib
import subprocess
import sys

import pytest

SOURCE = os.environ.get("PYTHON_CAN_SOURCE")
if not SOURCE:
    pytest.skip("PYTHON_CAN_SOURCE is not set", allow_module_level=True)

# What is left out of each file, and why it can't work or is different on purpose.
FILES = {
    "contextmanager_test": [],
    "listener_test": [
        "testPlayerTypeResolution",  # an empty file is no database
        "test_deprecated_loop_arg",
    ],
    "logformats_test": [
        # As in the other suite: frames that don't exist, and times of milliseconds
        "TestAscFileFormat and test_read_can_and_canfd_error_frames",
        "TestAscFileFormat and test_read_can_fd_remote_message",
        "TestAscFileFormat and test_write",
        "TestBlfFileFormat and test_can_error_frame_ext",
        "TestBlfFileFormat and test_can_fd_message",
        "TestBlfFileFormat and test_can_message",
        "test_timestamp_to_systemtime",  # a private function
        # candump's error frames are read as Linux has them
        "TestCanutilsFileFormat and test_append_mode",
        "TestCanutilsFileFormat and test_file_like",
        "TestCanutilsFileFormat and test_path_like",
        "test_read_all",  # only python-can's database has this
        # TRC files are only written in version 2.1, so there is no `TRCFileVersion`
        "TestTrcFileFormatV1_0 and _like",
        "test_not_supported_version",
    ],
    "network_test": [],
    "notifier_test": [],
    "test_bit_timing": ["test_repr"],  # it has the package's name
    "test_bus": ["test_bus_ignore_config"],  # `can.util` is not here
    "test_interface": [],
    "test_message_class": [],
    "test_message_filtering": [],
    "test_message_sync": [],
    "zero_dlc_test": [],
}


@pytest.mark.parametrize("name", FILES)
def test_file(name):
    here = pathlib.Path(__file__).parent
    command = [sys.executable, "-m", "pytest", "-q", "-p", "as_can", "-p", "no:cacheprovider"]
    command += ["-o", "addopts=", f"test/{name}.py"]
    if left_out := FILES[name]:
        command += ["-k", " and ".join(f"not ({test})" for test in left_out)]
    path = os.pathsep.join(filter(None, [str(here), os.environ.get("PYTHONPATH")]))
    done = subprocess.run(
        command,
        cwd=SOURCE,
        env={**os.environ, "PYTHONPATH": path},
        capture_output=True,
        text=True,
        timeout=300,
    )
    assert done.returncode == 0, done.stdout[-8000:] + done.stderr[-2000:]
    assert " passed" in done.stdout
