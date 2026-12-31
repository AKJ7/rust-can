"""The package without python-can."""

import copy
import itertools
import pickle
import subprocess
import sys
import threading
import time

import pytest

import rust_can
from rust_can import Message, XlFields

channels = itertools.count()


@pytest.fixture
def channel():
    return f"standalone-{next(channels)}"


def open_bus(channel, **kwargs):
    return rust_can.Bus(channel, interface="virtual", **kwargs)


@pytest.fixture
def pair(channel):
    with open_bus(channel, fd=True) as a, open_bus(channel, fd=True) as b:
        yield a, b


def test_python_can_is_not_needed(tmp_path):
    code = """if True:
        import sys
        sys.modules["can"] = None  # importing it fails
        import rust_can
        from rust_can import canopen, isotp, j1939, uds
        with rust_can.Bus("x", interface="virtual", receive_own_messages=True) as bus:
            bus.send(rust_can.Message(arbitration_id=1, data=b"x"))
            assert bus.recv(1).data == b"x"
            with rust_can.Logger("x.blf") as log:
                log(rust_can.Message(arbitration_id=2))
            assert [m.arbitration_id for m in rust_can.LogReader("x.blf")] == [2]
        print("done")
    """
    done = subprocess.run(
        [sys.executable, "-c", code], capture_output=True, text=True, cwd=tmp_path, timeout=30
    )
    assert (done.stdout, done.stderr) == ("done\n", "")


def test_a_bus_carries_all_kinds_of_frames(pair):
    a, b = pair
    sent = [
        Message(arbitration_id=0x123, is_extended_id=False, data=b"\1\2"),
        Message(arbitration_id=0x1ABCDEF0),
        Message(arbitration_id=5, is_remote_frame=True, dlc=3),
        Message(arbitration_id=6, is_fd=True, bitrate_switch=True, data=bytes(12)),
    ]
    for msg in sent:
        a.send(msg)
    for msg in sent:
        got = b.recv(1)
        assert type(got) is Message
        assert got.equals(msg, timestamp_delta=None, check_channel=False)
        assert abs(got.timestamp - time.time()) < 1
    assert b.recv(0) is None


def test_exceptions_are_those_of_this_package(channel):
    bus = open_bus(channel)
    with pytest.raises(ValueError):
        bus.send(Message(arbitration_id=0x800, is_extended_id=False))
    bus.shutdown()
    with pytest.raises(rust_can.CanOperationError, match="closed"):
        bus.recv(0)
    with pytest.raises(rust_can.CanInterfaceNotImplementedError):
        rust_can.Bus("x", interface="no-such-interface")


def test_xl_messages_keep_their_fields():
    xl = XlFields(sdt=3, vcid=7, af=0x1234_5678, sec=True, rrs=False)
    msg = Message(arbitration_id=0x55, is_extended_id=False, data=bytes(1500), xl=xl)
    assert msg.is_xl
    for same in (copy.copy(msg), copy.deepcopy(msg), pickle.loads(pickle.dumps(msg))):
        assert same.xl == xl
        assert same.equals(msg)
    assert not msg.equals(Message(arbitration_id=0x55, is_extended_id=False, data=bytes(1500)))


def test_xl_messages_go_over_a_bus(channel):
    with open_bus(channel, protocol="xl") as a, open_bus(channel, protocol="xl") as b:
        xl = XlFields(sdt=3, vcid=7, af=0x1234_5678, sec=True, rrs=False)
        msg = Message(arbitration_id=0x55, is_extended_id=False, data=bytes(1500), xl=xl)
        a.send(msg)
        assert b.recv(1).equals(msg, timestamp_delta=None, check_channel=False)


def test_batches_have_the_same_messages(pair):
    pytest.importorskip("numpy")
    a, b = pair
    assert b.recv_batch(0) is None
    sent = [
        Message(arbitration_id=i, data=bytes(i % 65 if i < 9 else 8), is_extended_id=i % 2 == 0)
        for i in range(500)
    ]
    for msg in sent:
        a.send(msg)
    got = []
    while len(got) < len(sent):
        batch = b.recv_batch(1, max=200)
        assert 0 < len(batch) <= 200
        got += batch
    for one, other in zip(got, sent):
        assert one.equals(other, timestamp_delta=None, check_channel=False)


def test_periodic_messages_can_be_changed(pair):
    a, b = pair
    task = a.send_periodic(Message(arbitration_id=1, data=b"a"), 0.005)
    assert b.recv(1).data == b"a"
    task.modify_data(Message(arbitration_id=1, data=b"b"))
    end = time.monotonic() + 2
    while b.recv(1).data != b"b":
        assert time.monotonic() < end
    task.stop()
    while b.recv(0.05):
        pass
    task.start()
    assert b.recv(1).data == b"b"
    a.stop_all_periodic_tasks()
    while b.recv(0.05):
        pass


def test_a_function_can_change_each_periodic_message(pair):
    a, b = pair

    def count(msg):
        msg.data[0] += 1

    task = a.send_periodic(
        Message(arbitration_id=1, data=b"\0"), 0.005, modifier_callback=count
    )
    got = [b.recv(1).data[0] for _ in range(5)]
    task.stop()
    assert got == list(range(got[0], got[0] + 5))


def test_filters_apply_in_the_bus(channel):
    filters = [{"can_id": 0x100, "can_mask": 0x7F0, "extended": False}]
    with open_bus(channel, can_filters=filters) as a, open_bus(channel) as b:
        for arbitration_id in (0x101, 0x111):
            b.send(Message(arbitration_id=arbitration_id, is_extended_id=False))
        assert a.recv(1).arbitration_id == 0x101
        assert a.recv(0.05) is None


def test_a_notifier_passes_messages_on(pair):
    a, b = pair
    got = []
    done = threading.Event()

    def listener(msg):
        got.append(msg.arbitration_id)
        if len(got) == 3:
            done.set()

    with rust_can.Notifier(b, [listener], timeout=0.05):
        for number in range(3):
            a.send(Message(arbitration_id=number))
        assert done.wait(2)
    assert got == [0, 1, 2]


START = 1_700_000_000.125
FILES = ["x.asc", "x.asc.gz", "x.blf", "x.csv", "x.db", "x.log", "x.log.gz", "x.mf4", "x.trc", "x.pcap", "x.pcapng"]


def messages(count=3):
    return [
        Message(START + i / 1000, i, is_extended_id=False, channel=1, data=[i % 256])
        for i in range(count)
    ]


def same(got, wanted):
    got = list(got)
    assert len(got) == len(wanted)
    for one, other in zip(got, wanted):
        assert type(one) is Message
        assert one.equals(other, timestamp_delta=2e-6, check_channel=False)


def options(name):
    return {"relative_timestamp": False} if ".asc" in name else {}


@pytest.mark.parametrize("name", FILES)
def test_every_format_reads_what_it_wrote(tmp_path, name):
    with rust_can.Logger(tmp_path / name) as writer:
        for msg in messages(1000):
            writer(msg)
    with rust_can.LogReader(tmp_path / name, **options(name)) as reader:
        same(reader, messages(1000))


@pytest.mark.parametrize("name", ["x.blf", "x.csv", "x.db", "x.log", "x.log.gz"])
def test_appending_keeps_what_is_there(tmp_path, name):
    for part in (messages()[:2], messages()[2:]):
        with rust_can.Logger(tmp_path / name, append=True) as writer:
            for msg in part:
                writer(msg)
    with rust_can.LogReader(tmp_path / name) as reader:
        same(reader, messages())


def test_log_files_come_in_batches(tmp_path):
    pytest.importorskip("numpy")
    with rust_can.Logger(tmp_path / "x.blf") as writer:
        for msg in messages(1000):
            writer(msg)
    with rust_can.LogReader(tmp_path / "x.blf") as reader:
        batches = list(iter(lambda: reader.recv_batch(max=300), None))
    assert sum(map(len, batches)) == 1000
    same(itertools.chain(*batches), messages(1000))


def test_unknown_options_and_files_are_refused(tmp_path, channel):
    with pytest.raises(FileNotFoundError):
        rust_can.LogReader(tmp_path / "missing.blf")
    with pytest.raises(ValueError):
        rust_can.LogReader(tmp_path / "x.unknown")
    with pytest.raises(TypeError):
        open_bus(channel, thing=[1])


def test_detection_finds_open_channels(channel):
    with open_bus(channel):
        found = rust_can.detect("virtual")
        assert {"interface": "virtual", "channel": channel} in found


def test_messages_become_those_of_python_can():
    can = pytest.importorskip("can")
    msg = messages()[1]
    assert msg.to_can().equals(can.Message(START + 0.001, 1, False, channel=1, data=[1]))
    assert Message.from_can(msg.to_can()).equals(msg)
