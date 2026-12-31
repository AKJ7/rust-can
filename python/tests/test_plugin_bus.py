import signal
import subprocess
import sys
import threading
import time
from importlib.metadata import entry_points

import can
import pytest

from rust_can import _native
from rust_can.plugin import interfaces


def open_pair(channel, **kwargs):
    return [can.Bus(channel, interface="rust_virtual", **kwargs) for _ in range(2)]


def test_every_interface_is_registered():
    names = {
        point.name: point.load()
        for point in entry_points(group="can.interface")
        if point.module == interfaces.__name__
    }
    assert {f"rust_{name}" for name in _native.interfaces()} <= names.keys()
    for name, bus in names.items():
        assert name == f"rust_{bus._name}"


def test_messages_field_for_field():
    sent = [
        can.Message(
            arbitration_id=0x123, is_extended_id=False, data=b"\x01\x02", check=True
        ),
        can.Message(arbitration_id=0x1ABCDEF0, data=b"", check=True),
        can.Message(arbitration_id=5, is_remote_frame=True, dlc=3, check=True),
        can.Message(
            arbitration_id=6,
            is_fd=True,
            bitrate_switch=True,
            error_state_indicator=True,
            data=bytes(range(12)),
            check=True,
        ),
    ]
    a, b = open_pair("fields", fd=True, receive_own_messages=True)
    with a, b:
        for msg in sent:
            a.send(msg)
            for bus, is_rx in [(a, False), (b, True)]:
                got = bus.recv(1)
                assert abs(got.timestamp - time.time()) < 1
                assert got.channel == "fields"
                assert got.is_rx is is_rx
                assert isinstance(got.data, bytearray)
                msg.is_rx = is_rx
                assert got.equals(msg, timestamp_delta=None, check_channel=False)


def test_a_buses_channel_stays_what_it_was():
    a, b = open_pair(7)
    with a, b:
        a.send(can.Message())
        assert b.recv(1).channel == 7


def test_filters():
    filters = [
        {"can_id": 0x100, "can_mask": 0x7F0, "extended": False},
        {"can_id": 0x200, "can_mask": 0x1FFFFFFF},
    ]
    a, b = open_pair("filters", can_filters=filters)
    with a, b:

        def received():
            for arbitration_id in (0x101, 0x111, 0x200):
                for extended in (False, True):
                    a.send(
                        can.Message(
                            arbitration_id=arbitration_id, is_extended_id=extended
                        )
                    )
            messages = iter(lambda: b.recv(0.05), None)
            return [(m.arbitration_id, m.is_extended_id) for m in messages]

        some = [(0x101, False), (0x200, False), (0x200, True)]
        assert received() == some
        b.set_filters(None)
        assert len(received()) == 6


def test_errors():
    a, b = open_pair("errors")
    with a, b:
        for wrong in [
            can.Message(arbitration_id=0x800, is_extended_id=False),
            can.Message(arbitration_id=0x20000000),
            can.Message(data=b"abc", dlc=2),
            can.Message(data=bytes(9)),
            can.Message(is_fd=True),
            can.Message(is_error_frame=True),
        ]:
            with pytest.raises(ValueError):
                a.send(wrong)
        with pytest.raises(NotImplementedError):
            a.fileno()
    a.shutdown()
    with pytest.raises(can.CanOperationError, match="closed"):
        a.send(can.Message())
    with pytest.raises(can.CanOperationError, match="closed"):
        a.recv(0)

    with pytest.raises(TypeError, match="`thing`"):
        can.Bus("x", interface="rust_virtual", thing=[1])
    with pytest.raises(can.CanInterfaceNotImplementedError):
        # Its library is not there, or this isn't Windows.
        can.Bus(0, interface="rust_vector", app_name=None)
    with pytest.raises(can.CanInitializationError):
        can.Bus("/dev/no-such-port", interface="rust_slcan", bitrate=500_000)


@pytest.mark.skipif(sys.platform != "linux", reason="only Linux has SocketCAN")
def test_error_codes():
    with pytest.raises(can.CanInitializationError) as error:
        can.Bus("no-such-bus", interface="rust_socketcan")
    assert error.value.error_code == 19  # ENODEV


def test_protocol_state_and_name():
    fd = can.BitTimingFd.from_sample_point(
        f_clock=80_000_000,
        nom_bitrate=500_000,
        nom_sample_point=80,
        data_bitrate=2_000_000,
        data_sample_point=80,
    )
    classic = can.BitTiming.from_sample_point(8_000_000, 500_000, 80)
    for options, protocol in [
        ({}, can.CanProtocol.CAN_20),
        ({"data_bitrate": 2_000_000, "fd": False}, can.CanProtocol.CAN_20),
        ({"timing": classic}, can.CanProtocol.CAN_20),
        ({"fd": True}, can.CanProtocol.CAN_FD),
        ({"timing": fd}, can.CanProtocol.CAN_FD),
    ]:
        with can.Bus("name", interface="rust_virtual", **options) as bus:
            assert bus.protocol is protocol
            assert bus.state is can.BusState.ACTIVE
            assert str(bus).startswith("rust_virtual: name")
            bus.state = can.BusState.PASSIVE
            assert bus.state is can.BusState.PASSIVE
            with pytest.raises(ValueError):
                bus.state = can.BusState.ERROR
            bus.flush_tx_buffer()


def test_detection():
    with can.Bus("detected", interface="rust_virtual"):
        found = can.detect_available_configs("rust_virtual")
        assert {"interface": "rust_virtual", "channel": "detected"} in found
        for config in found:
            with can.Bus(**config, ignore_config=True):
                pass


def test_closing_ends_receiving():
    bus = can.Bus("closing", interface="rust_virtual")
    result = []

    def receive():
        try:
            bus.recv()
        except can.CanOperationError as error:
            result.append(error)

    thread = threading.Thread(target=receive)
    thread.start()
    time.sleep(0.05)
    bus.shutdown()
    thread.join(5)
    assert len(result) == 1


def test_other_threads_run_while_receiving():
    with can.Bus("waiting", interface="rust_virtual") as bus:
        thread = threading.Thread(target=bus.recv, args=(1,))
        thread.start()
        time.sleep(0.05)
        start = time.monotonic()
        sum(range(10_000))
        assert time.monotonic() - start < 0.5
        assert thread.is_alive()
        thread.join()


@pytest.mark.skipif(sys.platform == "win32", reason="signals work differently")
def test_ctrl_c_ends_receiving(tmp_path):
    code = """if True:
        import can
        with can.Bus("ctrl-c", interface="rust_virtual") as bus:
            try:
                print("ready", flush=True)
                bus.recv()
            except KeyboardInterrupt:
                print("interrupted")
    """
    process = subprocess.Popen(
        [sys.executable, "-c", code], stdout=subprocess.PIPE, text=True, cwd=tmp_path
    )
    assert process.stdout.readline() == "ready\n"
    time.sleep(0.2)  # until it waits in `recv`
    process.send_signal(signal.SIGINT)
    assert process.communicate(timeout=10)[0] == "interrupted\n"


def test_notifier_and_periodic_messages():
    a, b = open_pair("notifier")
    reader = can.BufferedReader()
    with a, b, can.Notifier(b, [reader], timeout=0.05):
        task = a.send_periodic(can.Message(arbitration_id=1), 0.01)
        assert reader.get_message(1).arbitration_id == 1
        task.stop()


def test_warnings_are_logged(caplog):
    with can.Bus("x", interface="rust_virtual", nonsense=1):
        pass
    assert "nonsense" in caplog.text


def test_a_bus_that_was_not_closed(tmp_path):
    # Elsewhere, so that Python doesn't find the source here instead of the package.
    code = "import can; can.Bus('x', interface='rust_virtual')"
    process = subprocess.run([sys.executable, "-c", code], timeout=30, cwd=tmp_path)
    assert process.returncode == 0
