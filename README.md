# rust-can

Controller Area Network for Rust: one API over every CAN adapter, in the spirit of
[python-can](https://python-can.readthedocs.io). The project is at an early stage: see the
[changelog](CHANGELOG.md) for what it has.

```toml
[dependencies]
rust-can = { git = "https://github.com/AKJ7/rust-can", tag = "v0.2.0" }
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
- **`rust-can-io`** reads and writes log files: BLF, ASC, candump, TRC and CSV.
- **`rust-can-cli`** has the program `can`: python-can's command-line tools, without Python.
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

can logger -i socketcan -c can0 -f drive.blf       # record until Ctrl+C
can player -i socketcan -c can0 drive.blf          # replay with the recorded times
can viewer -i slcan -c /dev/ttyACM0 -b 500k        # a live table
can logconvert drive.blf drive.asc
```

[Its README](crates/canbus-cli/README.md) has the rest.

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
| `pcan` | Windows, Linux, macOS | experimental | – |
| `kvaser` | Windows, Linux | experimental | – |
| `vector` | Windows | experimental | – |
| `slcan` | Every system | simulated | a simulated adapter |
| `serial` | Every system | simulated | a simulated adapter |
| `robotell` | Every system | simulated | a simulated adapter |
| `seeedstudio` | Every system | simulated | a simulated adapter |
| `usbcan_analyzer` | Every system | simulated | a simulated adapter |
| `gvret` | Every system | simulated | a simulated adapter |
<!-- backend status: end -->

- **stable:** passes the conformance suite on the real thing.
- **simulated:** passes it against a stand-in, but has not been tried on hardware here.
- **experimental:** neither.

Another crate can add a backend with `canbus::register`. The `ffi` feature helps with
those that need a vendor's library, as `pcan`, `kvaser` and `vector` do: it is loaded when
a bus opens, so nothing has to be installed to build. To use one of those three, install
the vendor's driver. [tests/sim-demo](tests/sim-demo) is a complete example of a backend,
with a simulated library to test against.

## Testing

```sh
cargo test --workspace --all-features
tools/test-vcan.sh        # SocketCAN and socketcand; Linux with the vcan module
tools/check-features.sh   # every feature builds alone
tools/check_logs.py check # log files, against python-can (pip install python-can)
```

With two or more adapters on one cable, `CANBUS_TEST_RIG` checks that each hears the
others:

```sh
CANBUS_TEST_RIG="socketcan:can0@500k socketcan:can1@500k" cargo test --test rig
```

CI generates the table above from its results. To update it, put the logs of the `test`
and `vcan` jobs in a directory and run `tools/backend_status.py DIRECTORY --write README.md`.

## License

MIT
