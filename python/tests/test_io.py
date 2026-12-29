import gzip
import io
import os
import sys
import threading

import can
import pytest

import rust_can

START = 1_700_000_000.125
FORMATS = ["asc", "blf", "csv", "log", "trc"]


def messages(count=3):
    return [
        can.Message(
            timestamp=START + i / 1000,
            arbitration_id=i % 0x800,
            is_extended_id=False,
            channel=1,
            data=[i % 256, 2],
        )
        for i in range(count)
    ]


def same(got, wanted, **kwargs):
    __tracebackhide__ = True
    assert len(got) == len(wanted)
    for g, w in zip(got, wanted):
        assert g.equals(w, timestamp_delta=2e-6, **kwargs), f"{g!r} != {w!r}"


def options(name):
    return {"relative_timestamp": False} if ".asc" in name else {}


@pytest.mark.parametrize("extension", [*FORMATS, "mf4", "asc.gz", "log.gz"])
def test_both_ways_with_python_can(tmp_path, extension):
    if extension == "mf4":
        pytest.importorskip("asammdf")
    path = tmp_path / f"log.{extension}"
    # CSV has no channels, and the names in candump's logs are text.
    compared = {"check_channel": extension[:3] not in ("csv", "log")}
    more = messages(2000)
    for write, read in [
        (rust_can.Logger, rust_can.LogReader),
        (rust_can.Logger, can.LogReader),
        (can.Logger, rust_can.LogReader),
    ]:
        with write(path) as writer:
            for msg in more:
                writer(msg)
        with read(path, **options(path.name)) as reader:
            got = list(reader)
        if read is can.LogReader:
            # Before 4.7, python-can ignores options for compressed files, and has the
            # numbers of TRC files, which count from 1.
            start = START if got[0].timestamp < START - 1 else 0
            first = 1 if extension == "trc" and got[0].channel == 2 else 0
            for msg in got:
                msg.timestamp += start
                if first:
                    msg.channel -= first
        same(got, more, **compared)


def test_what_there_is_no_class_for(tmp_path):
    path = tmp_path / "log.db"
    with rust_can.Logger(path) as writer:
        assert isinstance(writer, can.SqliteWriter)
        writer(messages(1)[0])
    with rust_can.LogReader(path) as reader:
        assert isinstance(reader, can.SqliteReader)
    assert isinstance(rust_can.Logger(None), can.Printer)
    with pytest.raises(ValueError):
        rust_can.LogReader("x.unknown")


def test_files_in_memory():
    for name in [*FORMATS, "mf4"]:
        reader = rust_can.io._READERS[f".{name}"]
        writer = rust_can.io._WRITERS[f".{name}"]
        for kind in [io.BytesIO] if name in ("blf", "mf4") else [io.BytesIO, io.StringIO]:
            file = kind()
            file.close, close = lambda: None, file.close
            with writer(file) as log:
                for msg in messages():
                    log(msg)
            file.seek(0)
            with reader(file, **options(f".{name}")) as log:
                same(list(log), messages(), check_channel=False)
            close()


def test_mf4_without_a_database(tmp_path):
    with pytest.raises(NotImplementedError, match="database"):
        rust_can.MF4Writer(tmp_path / "x.mf4", database="x.dbc")
    assert not (tmp_path / "x.mf4").exists()


def test_appending(tmp_path):
    for name in ["x.log", "x.log.gz"]:
        path = tmp_path / name
        for part in (messages()[:2], messages()[2:]):
            with rust_can.Logger(path, append=True) as writer:
                for msg in part:
                    writer(msg)
        same(list(rust_can.LogReader(path)), messages(), check_channel=False)
    assert gzip.open(path).read().count(b"\n") == 3

    path = tmp_path / "x.blf"
    path.write_bytes(b"something")
    with pytest.raises(ValueError, match="append"):
        rust_can.BLFWriter(path, append=True)
    assert path.read_bytes() == b"something"


def test_channels_of_messages_without(tmp_path):
    msg = can.Message(timestamp=START)
    for name, option, channel in [
        ("a.asc", {}, 0),
        ("b.blf", {"channel": 1}, 0),
        ("c.blf", {"channel": 3}, 2),
        ("d.mf4", {}, 0),
        ("d.log", {}, "vcan0"),
        ("e.log", {"channel": "can5"}, "can5"),
    ]:
        with rust_can.Logger(tmp_path / name, **option) as writer:
            writer(msg)
        (got,) = rust_can.LogReader(tmp_path / name)
        assert got.channel == channel, name


def test_times_since_the_start(tmp_path):
    path = tmp_path / "x.asc"
    with rust_can.Logger(path) as writer:
        for msg in messages():
            writer(msg)
    assert [m.timestamp for m in rust_can.ASCReader(path)] == [0.0, 0.001, 0.002]


def test_sizes(tmp_path):
    path = tmp_path / "x.csv"
    writer = rust_can.CSVWriter(path)
    for msg in messages():
        writer(msg)
    size = writer.file_size()
    writer.stop()
    writer.stop()
    assert size == writer.file_size() == path.stat().st_size
    with pytest.raises(ValueError, match="closed"):
        writer(msg)


def test_rotating_logger_of_python_can(tmp_path, monkeypatch):
    monkeypatch.setitem(can.io.logger.MESSAGE_WRITERS, ".log", rust_can.CanutilsLogWriter)
    with can.SizedRotatingLogger(tmp_path / "x.log", max_bytes=200) as logger:
        for msg in messages(20):
            logger(msg)
    files = sorted(tmp_path.iterdir())
    assert len(files) > 2
    assert sum(len(list(can.LogReader(file))) for file in files) == 20


def test_malformed_lines(tmp_path, caplog):
    path = tmp_path / "x.log"
    path.write_text("(1.0) can0 1#zz\n(2.0) can0 123#01\n")
    reader = rust_can.LogReader(path)
    assert [m.arbitration_id for m in iter(reader._reader.read()[0:1])] == [0x123]
    assert reader.skipped == 1
    reader.stop()
    assert "line 1" in caplog.text


def test_errors(tmp_path):
    with pytest.raises(FileNotFoundError):
        rust_can.BLFReader(tmp_path / "missing.blf")
    (tmp_path / "x.blf").write_bytes(b"no BLF file" * 100)
    with pytest.raises(ValueError):
        rust_can.BLFReader(tmp_path / "x.blf")

    class Broken(io.RawIOBase):
        def read(self, size):
            raise RuntimeError("broken")

    with pytest.raises(RuntimeError, match="broken"):
        list(rust_can.CSVReader(Broken()))

    with rust_can.TRCWriter(tmp_path / "x.trc") as writer:
        with pytest.raises(NotImplementedError):
            writer(can.Message(is_error_frame=True))
        writer(messages(1)[0])
    assert len(list(rust_can.LogReader(tmp_path / "x.trc"))) == 1


@pytest.mark.skipif(sys.platform == "win32", reason="there are no such pipes")
def test_messages_from_a_pipe_come_at_once():
    read, write = os.pipe()
    with rust_can.CanutilsLogReader(os.fdopen(read, "rb", buffering=0)) as reader:
        for i in range(3):
            os.write(write, b"(%d.0) can0 123#01\n" % i)
            timer = threading.Timer(5, os.close, [write])
            timer.start()
            assert next(iter(reader)).timestamp == i
            timer.cancel()
        os.close(write)


def test_a_reader_that_was_not_closed(tmp_path):
    path = tmp_path / "x.blf"
    with rust_can.Logger(path) as writer:
        for msg in messages(20_000):
            writer(msg)
    for file in (path, open(path, "rb")):
        reader = rust_can.BLFReader(file)
        next(iter(reader))
        del reader
