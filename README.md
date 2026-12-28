# rust-can

Controller Area Network for Rust: one API over every CAN adapter, in the spirit of
[python-can](https://python-can.readthedocs.io). The project is at an early stage: see the
[changelog](CHANGELOG.md) for what it has.

```toml
[dependencies]
rust-can = { git = "https://github.com/AKJ7/rust-can", tag = "v0.3.0" }
```

```rust
use canbus::{DataFrame, id};

let bus = canbus::open("socketcan:can0".parse()?)?;
bus.send(&DataFrame::new(id::standard(0x123)?, &[1, 2, 3])?.into(), None)?;
while let Some(msg) = bus.recv(None)? {
    println!("{:?}", msg.frame);
}
```

In code, the crate is called `canbus`.

- **`rust-can`** opens buses by name, from code, a string, or python-can's configuration
  files. With the `tokio` feature, every bus is also async.
- **`rust-can-io`** reads and writes log files: BLF, MF4, ASC, candump, TRC, CSV and
  python-can's SQLite databases.
- **`rust-can-cli`** has the program `can`: python-can's command-line tools, without Python.
- **`rust-can-bridge32`** runs 32-bit J2534 and RP1210 drivers for 64-bit programs.
- **`rust-can-core`** has the frame types, bit timing and the `Bus` trait. It is `no_std`.

## Recording and sending

A `Notifier` passes what it receives to any number of listeners, and `Periodic` sends at a
fixed period:

```rust
let bus: Arc<dyn Bus> = canbus::open("socketcan:can0".parse()?)?.into();

let notifier = Notifier::new([bus.clone()])
    .with(canbus_io::create("drive.asc")?)
    .with(|msg: &Message| println!("{}", canbus_io::display(msg)))
    .start()?;
let heartbeat = Periodic::start(&bus, &[frame], Duration::from_millis(100)).spawn()?;
// …
heartbeat.stop()?;
notifier.stop()?;
```

## Command line

```sh
cargo install --git https://github.com/AKJ7/rust-can rust-can-cli

can detect                                         # which channels are there?
can logger -i socketcan -c can0 -f drive.blf       # record until Ctrl+C
can player -i socketcan -c can0 drive.blf          # replay with the recorded times
can viewer -i slcan -c /dev/ttyACM0 -b 500k        # a live table
can logconvert drive.blf drive.asc
```

[Its README](crates/canbus-cli/README.md) has the rest.

## Finding adapters

```rust
use canbus::detect::{DetectOptions, detect};

for channel in detect(&DetectOptions::default()).channels() {
    println!("{} {}: {}", channel.config.interface, channel.config.channel, channel.description);
}
```

The report also says why a backend found nothing, such as a missing driver.

## LIN

Many adapters have LIN channels. `canbus::lin` has them as they are: headers, responses,
checksums and schedules.

```rust
let bus: Arc<dyn LinBus> = lin::open(&BusConfig::new("plin", "1@master"))?.into();
let slot = Duration::from_millis(20);
let schedule = Schedule::new()
    .publish(LinFrame::new(LinId::new(0x10)?, &[1, 2])?, slot)
    .header(LinId::new(0x11)?, None, slot);
let task = schedule.run(&bus)?;
while let Some(msg) = bus.recv(None)? {
    println!("{:?}", msg.frame);
}
```

`canbus::open` opens the same channels as a CAN bus, with LIN shown as CAN frames as Linux's
`sllin` driver does. BLF files can hold LIN messages too.

## Python

[python/](python) is a plugin for python-can: its programs can then use the backends here,
such as `interface="rust_pcan"`, and read and write log files faster.

## Speed

Reading a BLF file of 1000 MB with 88 million messages takes 4.2 s, which is 21 million
messages per second. python-can 4.6.1 reads about 1 million per second,
measured on the first 2 million of them.
Measured by `tools/bench_blf.py` on a computer with 8 threads, of which python-can uses one
and `rust-can-io` two.

## Backends

Each is a cargo feature of `rust-can` with the interface's name. `virtual` and `socketcan`
are on by default.

<!-- backend status: start -->
| Interface | Works on | Status | Tested against |
| --- | --- | --- | --- |
| `virtual` | Every system | stable | itself |
| `socketcan` | Linux | simulated | the kernel's `vcan` interfaces |
| `socketcand` | Every system | simulated | socketcand 0.6.1 on `vcan` |
| `pcan` | Windows, Linux, macOS | simulated | a simulated PCAN-Basic |
| `kvaser` | Windows, Linux | simulated | a simulated CANlib |
| `vector` | Windows | simulated | a simulated XL Driver Library |
| `tosun` | Windows, Linux | simulated | a simulated libTSCAN |
| `zlg` | Windows | simulated | a simulated zlgcan |
| `toomoss` | Windows, Linux, macOS | simulated | a simulated USB2XXX library |
| `ixxat` | Windows | simulated | a simulated VCI |
| `etas` | Windows | simulated | a simulated BOA |
| `nixnet` | Windows, Linux | simulated | a simulated NI-XNET |
| `nican` | Windows, 32-bit | simulated | a simulated NI-CAN |
| `neovi` | Windows, Linux, macOS | simulated | a simulated icsneo40 |
| `systec` | Windows | simulated | a simulated USB-CAN library |
| `iscan` | Windows | simulated | a simulated isCAN library |
| `neousys` | Windows, Linux | simulated | a simulated WDT_DIO |
| `usb2can` | Windows, 32-bit | simulated | a simulated CANAL library |
| `j2534` | Windows | simulated | a simulated J2534 driver |
| `rp1210` | Windows | simulated | a simulated RP1210 driver |
| `plin` | Windows | simulated | a simulated PLIN-API |
| `kvaser_lin` | Windows, Linux | simulated | a simulated LINlib |
| `vector_lin` | Windows | simulated | a simulated XL Driver Library |
| `tosun_lin` | Windows, Linux | simulated | a simulated libTSCAN |
| `slcan` | Every system | simulated | a simulated adapter |
| `serial` | Every system | simulated | a simulated adapter |
| `robotell` | Every system | simulated | a simulated adapter |
| `seeedstudio` | Every system | simulated | a simulated adapter |
| `usbcan_analyzer` | Every system | simulated | a simulated adapter |
| `gvret` | Every system | simulated | a simulated adapter |
| `gs_usb` | Windows, Linux, macOS | simulated | a simulated adapter |
| `cantact` | Windows, Linux, macOS | simulated | a simulated adapter |
| `canalystii` | Windows, Linux, macOS | simulated | a simulated adapter |
| `panda` | Windows, Linux, macOS | simulated | a simulated panda |
| `udp_multicast` | Every system | stable | itself, but not on macOS |
| `canexplorer_remote` | Every system | simulated | a simulated server |
| `panda_udp` | Every system | simulated | a simulated panda, receiving only |
<!-- backend status: end -->

- **stable:** passes the conformance suite on the real thing.
- **simulated:** passes it against a stand-in, but has not been tried on hardware here.
- **experimental:** neither.

Another crate can add a backend with `canbus::register`. The `ffi` feature helps with
those that need a vendor's library, as `pcan`, `kvaser`, `ixxat` and many others do: it
is loaded when a bus opens, so nothing has to be installed to build. To use one of those,
install the vendor's driver. Most J2534 and RP1210 drivers are 32-bit, and run in
[rust-can-bridge32](crates/canbus-bridge) for 64-bit programs. [tests/sim-demo](tests/sim-demo) is a complete example of a backend,
with a simulated library to test against.

## Testing

```sh
cargo test --workspace --all-features
tools/test-vcan.sh        # SocketCAN and socketcand; Linux with the vcan module
tools/check-features.sh   # every feature builds alone
tools/check_logs.py check # log files, against python-can (pip install python-can asammdf)
cd python && maturin develop && pytest    # the Python package; see its README
```

Some tests need another program, and are skipped without it. `CANBUS_TEST_PYTHON` names a
Python with python-can and msgpack, for `udp_multicast`. `CANBUS_TEST_CAN_SERVER` names one
that can import CANExplorer's `can_server`, for `canexplorer_remote`.

With two or more adapters on one cable, `CANBUS_TEST_RIG` checks that each hears the
others:

```sh
CANBUS_TEST_RIG="socketcan:can0@500k socketcan:can1@500k" cargo test --test rig
```

CI generates the table above from its results. To update it, put the logs of the `test`
and `vcan` jobs in a directory and run `tools/backend_status.py DIRECTORY --write README.md`.

## License

MIT
