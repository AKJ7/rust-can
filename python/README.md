# rust-can-python

CAN and LIN buses, log files, ISO-TP, J1939, CANopen and UDS for Python, written in Rust. It is
[rust-can](https://github.com/AKJ7/rust-can) with the names of
[python-can](https://python-can.readthedocs.io), which it doesn't need: many programs only have
to change `import can` to `import rust_can as can`.

It isn't on PyPI yet. To build it, install Rust and run `pip install ./python` in a checkout. It
needs Python 3.10. `pip install './python[numpy]'` adds what batches need, and `[python-can]`
what the plugin does.

## Buses

```python
import rust_can

with rust_can.Bus("can0", interface="socketcan") as bus:
    bus.send(rust_can.Message(arbitration_id=0x123, data=[1, 2, 3], is_extended_id=False))
    print(bus.recv(timeout=1.0))
```

- **The interfaces** are listed in
  [rust-can's README](https://github.com/AKJ7/rust-can#backends), with the status of each. Most
  were only tested against simulated adapters. `rust_can.detect()` finds their channels.
- **Options** are python-can's: `bitrate`, `fd`, `data_bitrate`, `timing`, `can_filters`,
  `receive_own_messages` and `state`. The backend's own can be given too. Those it doesn't know
  are ignored, with a warning in the log.
- **Periodic messages** are sent by the adapter or by a thread that doesn't need the GIL, so
  their times don't depend on what Python is doing.
- **`Notifier`, `BufferedReader`, `AsyncBufferedReader`, `BitTiming`** and the exceptions are
  those of python-can.
- **CAN XL:** messages have the field `xl`, for example `Message(arbitration_id=5,
  is_extended_id=False, data=…, xl=rust_can.XlFields(sdt=1, vcid=0, af=0))`.
- **LIN** (`plin`, `kvaser_lin`, `vector_lin`, `tosun_lin`) is shown as CAN frames, as Linux's
  `sllin` driver does.
- **Sending without a timeout** waits until there is room in the transmit queue. Ctrl+C can't end
  that, so give a timeout if nothing may be listening on the bus.

For many messages, `recv_batch` returns them as numpy columns, with the GIL released. Log files
have it too:

```python
batch = bus.recv_batch(timeout=1.0)  # None if there was no message
if batch is not None:
    print(batch.timestamp, batch.id, batch.data[:, 0])
```

What is different from python-can:

- **Wrong messages are refused.** A CAN FD message can't be sent on a bus that wasn't opened with
  `fd=True`, not even on a virtual one.
- **Interfaces of other packages** are found, but have to use `rust_can.BusABC`.
- **There are no** command-line programs in Python: `rust-can-cli` has them. Nor is there
  `can.util`, or anything else that python-can doesn't document.

`tools/check_python_api.py PATH` in the repository lists what a program uses of python-can that
isn't here.

## Log files

`LogReader` and `Logger` choose by the extension: `.asc`, `.blf`, `.csv`, `.db` (SQLite), `.log`
(candump), `.mf4` (without `asammdf`), `.pcap`, `.pcapng` and `.trc`. Text files can also end in `.gz`.

```python
import rust_can

for msg in rust_can.LogReader("drive.blf"):
    print(msg)
```

- **Malformed messages** are skipped, with a warning in the log, also when python-can would return
  them, such as a standard identifier above 0x7FF.
- **Appending** with `append=True` works for BLF, candump, CSV and SQLite.
- **`log_event`** writes comments into ASC and BLF files.
- **CAN XL frames** can be in candump's logs, BLF, pcap and pcapng.
- **TRC files** are written in version 2.1, and their channels count from 0 when read.

## Protocols

Each works on a bus of this package, and takes all messages of its bus object. So give each a bus
of its own, which can be on the same channel. They answer in time without the GIL.

```python
from rust_can import canopen, isotp, j1939, uds


def open_bus():
    return rust_can.Bus("can0", interface="socketcan")


# ISO-TP
link = isotp.IsoTp(open_bus(), isotp.Address.normal(tx=0x7E0, rx=0x7E8))
link.send(b"\x22\xf1\x90")
print(link.recv(timeout=1))

# UDS
client = uds.Client(open_bus(), uds.Address.normal(tx=0x7E0, rx=0x7E8))
client.session(uds.Session.EXTENDED)
print(client.read_data(0xF190), client.read_dtcs())

# J1939
node = j1939.J1939(open_bus(), j1939.name(identity_number=1), address=0x80)
node.send(0xFEEC, b"to every node")

# CANopen
network = canopen.Network(open_bus())
print(network.scan(), network.node(5).read(0x1008, kind="str"))
```

`uds.Server` and `canopen.Network.add_device` simulate a control unit and a device.
`uds.Client.flash` programs a control unit. **If that is interrupted, it has no complete
program.**

## As a plugin for python-can

Programs that stay with python-can can use the backends too. Each has `rust_` in front of its
name, and python-can finds them by itself:

```python
import can

with can.Bus("can0", interface="rust_socketcan") as bus:
    print(bus.recv(1.0))
```

`rust_can.plugin` has the classes for log files with python-can's messages. To use them in
`can.LogReader` and `can.Logger`:

```python
from rust_can import plugin

can.io.player.MESSAGE_READERS[".blf"] = plugin.BLFReader
can.io.logger.MESSAGE_WRITERS[".blf"] = plugin.BLFWriter
```

Reading a BLF file with a million messages takes 0.3 s this way, a third of the time that
python-can 4.7.0 needs. Most of that is making python-can's messages. CAN XL frames are passed
over, as python-can has no messages for them.

`Message.to_can()` and `Message.from_can()` convert single messages.

## Testing

```sh
pip install maturin
maturin develop
pip install pytest parameterized msgpack asammdf mypy numpy 'python-can>=4.6,<5'
pytest
python -m mypy.stubtest rust_can._native --allowlist tests/stubtest.txt
```

`PYTHON_CAN_SOURCE` names a checkout of python-can, of the version that is installed, to run its
own tests too: with its messages and our backends, and with this package in its place.
`CANBUS_TEST_VCAN=1` includes those for SocketCAN, which need an interface `vcan0`.
