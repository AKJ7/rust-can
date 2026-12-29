"""The protocols over virtual buses."""

import gc
import itertools
import threading
import time

import pytest

import rust_can
from rust_can import canopen, isotp, j1939, uds

channels = itertools.count()


@pytest.fixture
def open_bus():
    """Opens buses on the same channel."""
    channel = f"protocols-{next(channels)}"
    buses = []

    def open_bus(**kwargs):
        bus = rust_can.Bus(interface="virtual", channel=channel, **kwargs)
        buses.append(bus)
        return bus

    yield open_bus
    for bus in buses:
        bus.shutdown()


@pytest.fixture
def two_buses(open_bus):
    return open_bus(), open_bus()


REQUEST = isotp.Address.normal(tx=0x7E0, rx=0x7E8)
RESPONSE = isotp.Address.normal(tx=0x7E8, rx=0x7E0)


# ISO-TP


@pytest.mark.parametrize("options", [{}, {"padding": None}, {"fd": True, "frame_length": 32}])
def test_isotp_carries_long_messages(open_bus, options):
    fd = options.get("fd", False)
    first = isotp.IsoTp(open_bus(fd=fd), REQUEST, **options)
    second = isotp.IsoTp(open_bus(fd=fd), RESPONSE, block_size=4, **options)
    data = bytes(range(256)) * 8
    received = []
    thread = threading.Thread(target=lambda: received.append(second.recv(5)))
    thread.start()
    first.send(data)
    thread.join()
    assert received == [data]
    assert second.recv(0) is None


def test_isotp_without_an_answer_times_out(two_buses):
    link = isotp.IsoTp(two_buses[0], REQUEST)
    with pytest.raises(rust_can.CanTimeoutError):
        link.send(bytes(100))


def test_isotp_refuses_what_makes_no_sense(two_buses):
    bus = two_buses[0]
    with pytest.raises(TypeError, match="no option `speed`"):
        isotp.IsoTp(bus, REQUEST, speed=3)
    with pytest.raises(ValueError, match="CAN FD"):
        isotp.IsoTp(bus, REQUEST, fd=True)
    with pytest.raises(TypeError, match="buses of rust_can"):
        isotp.IsoTp(object(), REQUEST)
    with pytest.raises(ValueError):
        isotp.Address.normal(tx=0x800, rx=1, extended_id=False)


def test_addresses_have_the_identifiers_of_the_standard():
    address = isotp.Address.normal_fixed(source=0xF1, target=0x10)
    assert (address.tx, address.rx) == (0x18DA10F1, 0x18DAF110)


# J1939


def test_j1939_sends_long_messages(two_buses):
    names = [j1939.name(identity_number=number, manufacturer_code=5) for number in (1, 2)]
    assert j1939.name_fields(names[1])["identity_number"] == 2
    first = j1939.J1939(two_buses[0], names[0], address=0x80)
    second = j1939.J1939(two_buses[1], names[1], address=0x81)
    assert (first.address, second.address) == (0x80, 0x81)
    first.send(0xEF00, bytes(range(200)), destination=0x81)
    message = second.recv(2)
    assert (message.pgn, message.source, message.destination) == (0xEF00, 0x80, 0x81)
    assert message.data == bytes(range(200))
    second.send(0xFEEC, b"to everyone", priority=3)
    message = first.recv(2)
    assert (message.pgn, message.destination, message.data) == (0xFEEC, None, b"to everyone")
    assert (0x80, names[0]) in second.others()
    assert first.recv(0) is None


def test_j1939_gives_the_address_to_the_smaller_name(two_buses):
    second = j1939.J1939(two_buses[1], j1939.name(identity_number=2), address=0x80)
    first = j1939.J1939(two_buses[0], j1939.name(identity_number=1), address=0x80)
    assert first.address == 0x80
    end = time.monotonic() + 2
    while second.address is not None and time.monotonic() < end:
        time.sleep(0.01)
    assert second.address is None
    with pytest.raises(rust_can.CanOperationError):
        second.send(0xFEEC, b"")


# CANopen

EDS = b"""
[DeviceInfo]
VendorName=Example
[MandatoryObjects]
SupportedObjects=3
1=0x1000
2=0x1001
3=0x1018
[1000]
ParameterName=Device type
DataType=0x0007
AccessType=ro
DefaultValue=0x191
[1001]
ParameterName=Error register
DataType=0x0005
AccessType=ro
DefaultValue=0
[1018]
ParameterName=Identity
ObjectType=0x9
SubNumber=5
[1018sub0]
ParameterName=Count
DataType=0x0005
AccessType=ro
DefaultValue=4
[1018sub1]
ParameterName=Vendor
DataType=0x0007
AccessType=ro
DefaultValue=1
[1018sub2]
ParameterName=Product
DataType=0x0007
AccessType=ro
DefaultValue=2
[1018sub3]
ParameterName=Revision
DataType=0x0007
AccessType=ro
DefaultValue=3
[1018sub4]
ParameterName=Serial
DataType=0x0007
AccessType=ro
DefaultValue=4
[OptionalObjects]
SupportedObjects=2
1=0x1008
2=0x1017
[1008]
ParameterName=Name
DataType=0x0009
AccessType=const
DefaultValue=Example device
[1017]
ParameterName=Heartbeat time
DataType=0x0006
AccessType=rw
DefaultValue=0
[ManufacturerObjects]
SupportedObjects=2
1=0x2000
2=0x2001
[2000]
ParameterName=Temperature
DataType=0x0003
AccessType=rw
DefaultValue=-5
[2001]
ParameterName=Factor
DataType=0x0008
AccessType=rw
"""


def test_canopen_reads_and_writes_objects(two_buses, tmp_path):
    devices = canopen.Network(two_buses[0])
    path = tmp_path / "device.eds"
    path.write_bytes(EDS)
    device = devices.add_device(path, 5)
    network = canopen.Network(two_buses[1])
    assert network.scan() == [5]
    node = network.node(5)
    assert node.read(0x1008, kind="str") == "Example device"
    assert node.read(0x2000, kind="i16") == device.get(0x2000) == -5
    node.write(0x2000, 0, -300, kind="i16")
    assert device.get(0x2000) == -300
    device.set(0x2001, 0, 0.5)
    assert node.read(0x2001, kind="f32") == 0.5
    with pytest.raises(canopen.SdoAbort) as error:
        node.read(0x3000)
    assert (error.value.code, error.value.index) == (0x0602_0000, 0x3000)
    with pytest.raises(ValueError):
        node.write(0x2000, 0, 40000, kind="i16")
    with pytest.raises(KeyError):
        device.get(0x3000)


def test_canopen_controls_nodes(two_buses):
    network = canopen.Network(two_buses[1])
    owner = canopen.Network(two_buses[0])
    device = owner.add_device(EDS, 7)
    event = network.recv_event(2)
    assert (event.kind, event.node) == ("boot_up", 7)
    node = network.node(7)
    node.write(0x1017, 0, 20, kind="u16")
    node.command(canopen.NmtCommand.START)
    assert node.wait_for(canopen.NmtState.OPERATIONAL, 2)
    assert device.state == node.state == canopen.NmtState.OPERATIONAL
    device.raise_error(0x4200)
    events = iter(lambda: network.recv_event(2), None)
    event = next(event for event in events if event.kind == "emergency")
    assert (event.node, event.value) == (7, (0x4200, 1, bytes(5)))
    assert not node.wait_for(canopen.NmtState.STOPPED, 0.05)


def test_canopen_gives_a_node_id_with_lss(two_buses):
    owner = canopen.Network(two_buses[0])
    device = owner.add_device(EDS)
    network = canopen.Network(two_buses[1])
    assert device.id is None
    assert network.lss_fast_scan() == canopen.Identity(1, 2, 3, 4)
    assert network.lss_node_id() is None
    network.lss_set_node_id(9)
    network.lss_switch_all(False)
    end = time.monotonic() + 2
    while device.id is None and time.monotonic() < end:
        time.sleep(0.01)
    assert device.id == 9


def test_canopen_packs_pdos():
    mapping = [canopen.Mapping(0x2000, 0, 16), canopen.Mapping(0x2002, 0, 1)]
    config = canopen.PdoConfig(0x181, mapping)
    data = config.pack([0xFFFB, 1])
    assert data == b"\xfb\xff\x01"
    assert config.pack([-5, 1]) == data
    assert config.unpack(data) == [0xFFFB, 1]
    for values in ([0x10000, 0], [-0x8001, 0], [1]):
        with pytest.raises(ValueError):
            config.pack(values)
    with pytest.raises(ValueError):
        config.unpack(b"\0")


def test_canopen_lists_the_objects_of_a_file():
    found = {(entry.index, entry.subindex): entry for entry in canopen.objects(EDS)}
    assert found[0x2000, 0] == canopen.ObjectEntry(0x2000, 0, "Temperature", "i16", True, -5)
    assert not found[0x1008, 0].writable
    with pytest.raises(ValueError):
        canopen.objects(b"nothing")


# UDS


def test_uds_asks_a_control_unit(two_buses):
    def routine(control, data):
        if data == b"no":
            raise uds.NegativeResponse(code=0x31)
        return bytes([control]) + data[::-1]

    server = uds.Server(
        two_buses[0],
        RESPONSE,
        data={0xF190: b"WVWZZZ1JZXW000001", 0x100: b"\0\0"},
        writable=[0x100],
        dtcs={0x012345: 0x08},
        routines={0x203: routine},
        security=(b"\x01\x02", lambda level, seed: bytes(byte ^ level for byte in seed)),
    )
    client = uds.Client(two_buses[1], REQUEST)
    assert client.session(uds.Session.EXTENDED) == (0.05, 5.0)
    assert server.session == uds.Session.EXTENDED
    client.keep_alive(1)
    assert client.read_data(0xF190) == b"WVWZZZ1JZXW000001"
    client.write_data(0x100, b"\x01\x02")
    assert server.data(0x100) == b"\x01\x02"
    assert client.read_dtcs() == [uds.Dtc(0x012345, 0x08, "P0123-45")]
    client.clear_dtcs()
    assert client.read_dtcs() == []
    assert client.start_routine(0x203, b"abc") == b"\x01cba"
    with pytest.raises(uds.NegativeResponse) as error:
        client.start_routine(0x203, b"no")
    assert (error.value.code, error.value.service) == (0x31, 0x31)
    client.security_access(1, lambda seed: bytes(byte ^ 1 for byte in seed))
    assert server.unlocked == 1
    assert client.request(b"\x3e\x00") == b"\x7e\x00"
    assert client.request(b"\x3e\x80") is None
    assert client.listen(0) is None
    client.keep_alive(None)
    server.stop()
    with pytest.raises(rust_can.CanOperationError):
        server.data(0x100)


def test_uds_passes_exceptions_on(two_buses):
    server = uds.Server(
        two_buses[0], RESPONSE, memory={0x1000: bytes(5000)}, security=(b"1", lambda *_: b"2")
    )
    client = uds.Client(two_buses[1], REQUEST, timeout=0.2)

    def fail(*_):
        raise KeyError("mine")

    client.session(uds.Session.EXTENDED)
    with pytest.raises(KeyError, match="mine"):
        client.security_access(1, fail)
    with pytest.raises(uds.NegativeResponse) as error:
        client.security_access(1, lambda _: b"3")
    assert error.value.code == 0x35
    client.session(uds.Session.PROGRAMMING)
    client.security_access(1, lambda _: b"2")
    with pytest.raises(KeyError, match="mine"):
        client.download(0x1000, bytes(5000), progress=fail)
    server.stop()
    with pytest.raises(rust_can.CanTimeoutError):
        client.read_data(1)


def test_uds_programs_a_control_unit(two_buses):
    erased = []

    def erase(control, data):
        erased.append((control, len(data)))

    server = uds.Server(
        two_buses[0],
        RESPONSE,
        memory={0x1000: bytes(3000)},
        routines={0xFF00: erase, 0xFF01: lambda control, data: b"ok"},
        security=(b"seed", lambda level, seed: seed[::-1]),
    )
    client = uds.Client(two_buses[1], REQUEST)
    data = bytes(range(250)) * 12
    steps = []
    settings = uds.Flash(security=(1, lambda seed: seed[::-1]), check=0xFF01)
    answer = client.flash(
        uds.Image([(0x1000, data)]), settings, progress=lambda *step: steps.append(step)
    )
    assert answer == b"ok"
    assert erased == [(1, 9)]
    assert server.memory(0x1000) == data
    assert steps[-1][0] == "restarting"
    assert max(done for _, done, _ in steps) == 3000


def test_uds_asks_all_control_units(open_bus):
    servers = [
        uds.Server(
            open_bus(),
            uds.Address.normal(tx=0x7E8 + number, rx=0x7E0 + number),
            data={0xF190: bytes([number])} if number else {},
            functional=uds.FUNCTIONAL,
        )
        for number in range(3)
    ]
    endpoint = uds.Endpoint(open_bus())
    clients = [
        endpoint.connect(uds.Address.normal(tx=0x7E0 + number, rx=0x7E8 + number))
        for number in range(3)
    ]
    assert clients[2].read_data(0xF190) == b"\x02"
    # The first one doesn't have it, and keeps silent.
    answers = endpoint.request_all(b"\x22\xf1\x90", timeout=0.3)
    assert answers == {0x7E9: b"\x62\xf1\x90\x01", 0x7EA: b"\x62\xf1\x90\x02"}
    for server in servers:
        server.stop()


def test_uds_reads_images():
    image = uds.Image.parse(":0400000001020304F2\n:0400080005060708DA\n:00000001FF\n", max_gap=4)
    assert image.segments == [(0, b"\1\2\3\4\xff\xff\xff\xff\5\6\7\x08")]
    with pytest.raises(rust_can.CanOperationError):
        uds.Image.parse("nothing")


def test_protocols_keep_their_bus_open():
    channel = f"protocols-{next(channels)}"

    def bus():
        return rust_can.Bus(channel, interface="virtual")

    device = canopen.Network(bus()).add_device(EDS, 5)
    server = uds.Server(bus(), RESPONSE, data={1: b"x"})
    client = uds.Endpoint(bus()).connect(REQUEST)
    node = canopen.Network(bus()).node(5)
    gc.collect()
    assert client.read_data(1) == b"x"
    assert uds.Client(bus(), REQUEST).read_data(1) == b"x"
    assert node.read(0x1000, kind="u32") == device.get(0x1000)
    with pytest.raises(rust_can.CanTimeoutError):
        isotp.IsoTp(bus(), isotp.Address.normal(tx=1, rx=2)).send(bytes(20))
    assert j1939.J1939(bus(), j1939.name(), address=1).recv(0.01) is None
    server.stop()


def test_protocols_notice_that_the_bus_was_closed(two_buses):
    link = isotp.IsoTp(two_buses[0], REQUEST)
    two_buses[0].shutdown()
    with pytest.raises(rust_can.CanOperationError):
        link.recv(1)
