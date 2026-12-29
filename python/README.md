# rust-can-python

The CAN and LIN backends and the log files of [rust-can](https://github.com/AKJ7/rust-can),
as a plugin for [python-can](https://python-can.readthedocs.io). It needs Python 3.10 and
python-can 4.6 or newer.

It isn't on PyPI yet. To build it, install Rust and run `pip install ./python` in a checkout.

## Buses

Every backend has its name in rust-can with `rust_` in front, so nothing changes for
programs that use python-can's own:

```python
import can

with can.Bus("can0", interface="rust_socketcan") as bus:
    bus.send(can.Message(arbitration_id=0x123, data=[1, 2, 3], is_extended_id=False))
    print(bus.recv(1.0))
```

- **The interfaces** are listed in
  [rust-can's README](https://github.com/AKJ7/rust-can#backends), with what each was tested
  against. Most were only tested against simulated adapters.
- **Options** are python-can's: `bitrate`, `fd`, `data_bitrate`, `timing`, `can_filters`,
  `receive_own_messages` and `state`. The backend's own can be given too. Those it doesn't
  know are ignored, with a warning in the log.
- **LIN** (`rust_plin`, `rust_kvaser_lin`, `rust_vector_lin`, `rust_tosun_lin`) is shown as
  CAN frames, as Linux's `sllin` driver does.
- **`can.detect_available_configs()`** finds the channels of these interfaces too.
- **Sending without a timeout** waits until there is room in the transmit queue. Ctrl+C
  can't end that, so give a timeout if nothing may be listening on the bus.
- **CAN XL frames** are passed over, as python-can has no messages for them.

## Log files

The classes have python-can's names: `BLFReader`, `BLFWriter`, and the same for `ASC`,
`CanutilsLog` (candump), `CSV`, `MF4` (which needs no `asammdf`) and `TRC`. `LogReader` and
`Logger` choose by the extension, and leave other formats to python-can.

```python
import rust_can

for msg in rust_can.LogReader("drive.blf"):
    print(msg)
```

Reading a BLF file with a million messages takes 0.3 s, a third of the time that python-can
4.7.0 needs. Most of that is making python-can's messages. Other threads can run while the
file itself is read.

What is different from python-can:

- **Malformed messages** are skipped, with a warning in the log, also when python-can would
  return them, such as a standard identifier above 0x7FF.
- **Appending** only works for candump's format. There is no `log_event`.
- **TRC files** are written in version 2.1, and their channels count from 0 when read, as in
  the other formats and python-can 4.7.

`can.LogReader` and programs like `can_player` keep using python-can's classes. To change
that in your program:

```python
can.io.player.MESSAGE_READERS[".blf"] = rust_can.BLFReader
can.io.logger.MESSAGE_WRITERS[".blf"] = rust_can.BLFWriter
```

## Testing

```sh
pip install maturin pytest parameterized msgpack asammdf
maturin develop
pytest
```

`PYTHON_CAN_SOURCE` names a checkout of python-can, of the version that is installed, to run
its own tests with this package too. `CANBUS_TEST_VCAN=1` includes those for SocketCAN, which
need an interface `vcan0`.
