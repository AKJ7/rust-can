![rust-can: one API over every CAN adapter](assets/banner.svg)

Controller Area Network for Rust: one API over every CAN adapter, in the spirit of
[python-can](https://python-can.readthedocs.io). Most backends have only been tested against
simulated adapters so far: see [their status](#backends). Before 1.0, a new minor version may
break existing code; the [changelog](CHANGELOG.md) says what changed.

```toml
[dependencies]
rust-can = "0.6"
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
- **`rust-can-io`** reads and writes log files: BLF, MF4, ASC, candump, TRC, CSV, pcap, pcapng
  and python-can's SQLite databases.
- **`rust-can-isotp`** has ISO-TP, for messages longer than a frame, as in UDS and OBD-II.
- **`rust-can-j1939`** has SAE J1939, the protocol of trucks, buses and farm machines, also on
  CAN FD, with fault codes, ISOBUS, and the names of NMEA 2000 and RV-C.
- **`rust-can-canopen`** has CANopen, the protocol of machines and drives, for devices and
  masters.
- **`rust-can-uds`** has UDS, to diagnose and flash control units, OBD-II, and the diagnostics
  before UDS: KWP2000, KW1281 and GMLAN. It also configures and diagnoses LIN nodes.
- **`rust-can-doip`** has DoIP, which carries UDS over Ethernet.
- **`rust-can-xcp`** has XCP and CCP, to measure and tune the variables of a running control unit.
- **`rust-can-a2l`** reads A2L files, which say where those variables are.
- **`rust-can-db`** has signal databases: what the bits of each message mean, from DBC, ARXML,
  KCD, SYM and DBF files, and LDF files for LIN.
- **`rust-can-cli`** has the program `can`: python-can's command-line tools, without Python.
- **`rust-can-bridge32`** runs 32-bit J2534 and RP1210 drivers for 64-bit programs.
- **`rust-can-core`** has the frame types, bit timing and the `Bus` trait. It is `no_std`.

## Recording and sending

`recv_batch` takes many messages at once, for programs that show or record everything, and
`stats` says how many were lost because the program was too slow. `FrameBatch` has messages as
columns, as numpy and CANExplorer do:

```rust
let bus = BusConfig::new("socketcan", "can0").with_extra("receive_buffer", 4_000_000).open()?;
let (mut messages, mut columns) = (Vec::new(), FrameBatch::new());
bus.recv_batch(&mut messages, 4096, None)?; // waits only for the first
columns.extend(messages.drain(..));
if let Some(lost @ 1..) = bus.stats()?.rx_dropped {
    eprintln!("{lost} messages were lost");
}
```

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
cargo install rust-can-cli

can detect                                         # which channels are there?
can logger -i socketcan -c can0 -f drive.blf       # record until Ctrl+C
can player -i socketcan -c can0 drive.blf          # replay with the recorded times
can viewer -i slcan -c /dev/ttyACM0 -b 500k        # a live table
can logconvert drive.blf drive.asc
can decode car.dbc drive.blf                       # what the messages mean
can obd -i elm327 -c /dev/ttyUSB0                  # a car's fault codes and values
can viewer -i pcan -c PCAN_USBBUS1 --decode uds    # what others say in a protocol
can hwtest pcan:PCAN_USBBUS1@500k socketcan:can0@500k   # do these two adapters work?
```

[Its README](crates/canbus-cli/README.md) has the rest.

## Signals

`rust-can-db` reads the files that say what is in each message, and turns frames into values
and back:

```rust
use canbus_db::Database;

let db = Database::open("powertrain.dbc")?;
println!("{}", db.decode(&frame)?); // EngineData: EngineSpeed=1500 rpm, Gear=First
let frame = db.encode("EngineData", &[("EngineSpeed", 1500.0)])?;
let column = db.signal("EngineData.EngineSpeed")?.decode_batch(&batch); // of a FrameBatch
```

`Restbus` sends the messages of nodes that aren't there. [Its README](crates/canbus-db/README.md)
has the rest.

## ISO-TP

`rust-can-isotp` sends and receives messages longer than a CAN frame (ISO 15765-2), on
classic CAN and CAN FD:

```rust
use canbus_isotp::{Address, Config, IsoTp};

let address = Address::normal(id::standard(0x7E0)?, id::standard(0x7E8)?);
let mut ecu = IsoTp::new(bus, address, Config::default())?;
ecu.send(&[0x22, 0xF1, 0x90])?;
let answer = ecu.recv(Some(Duration::from_secs(1)))?;
```

## UDS

`rust-can-uds` has a method for each service of UDS (ISO 14229). It waits when a control unit
needs longer, and keeps the session alive in the background:

```rust
use canbus_uds::{Client, Flash, Image, Session, StatusMask};

let ecu = Client::new(IsoTp::new(bus, address, Config::default())?);
ecu.session(Session::EXTENDED)?;
ecu.keep_alive(Duration::from_secs(2))?;
let vin = ecu.read_data(0xF190)?;
for dtc in ecu.read_dtcs(StatusMask::CONFIRMED)? {
    println!("{dtc}");
}
let image = Image::parse(&std::fs::read_to_string("firmware.hex")?)?;
Flash::new().with_security(0x11, key).run(&ecu, &image, |progress| println!("{progress}"))?;
```

It also asks several control units at once, and has a simulated one for tests.

## DoIP

`rust-can-doip` finds vehicles on the network and carries UDS over Ethernet (ISO 13400-2). The
`Client` above works unchanged:

```rust
use canbus_doip::{Config, Connection, discover};

for vehicle in discover()? {
    println!("{} at {}", vehicle.announcement.vin(), vehicle.host);
}
let connection = Connection::open("169.254.10.20:13400", Config::default())?;
let engine = Client::new(connection.target(0x1001)?);
```

## Measuring and calibrating

`rust-can-xcp` reads and writes the memory of a running control unit, and measures at its pace.
`rust-can-a2l` finds the variables by name, and gives their values in their units:

```rust
use canbus_a2l::{A2l, Values};
use canbus_xcp::{Can, DaqConfig, Xcp};

let a2l = A2l::open("engine.a2l")?;
let mut ecu = Xcp::connect(Can::new(bus, a2l.xcp_on_can()?)?)?;
a2l.write_to(&mut ecu, "IdleTarget", &Values::new([850.0]))?;
let mut daq = ecu.measure(&a2l.signals(&["EngineSpeed"], 1)?, &DaqConfig::default())?;
let speeds = a2l.column(&daq.record(Duration::from_secs(10))?, "EngineSpeed", false)?;
```

## OBD-II, and diagnostics before UDS

With the feature `obd`, `rust-can-uds` asks any car for what the law requires, on CAN and through
ELM327 adapters also on the buses before it:

```rust
use canbus_uds::obd::{DtcKind, Obd};

let mut car = Obd::connect(canbus::open("elm327:/dev/ttyUSB0".parse()?)?)?;
println!("{:?}", car.vin()?);
for reading in car.current_all()? {
    for value in reading.values() {
        println!("{}: {value}", reading.unit); // values with units
    }
}
let codes = car.dtcs(DtcKind::Stored)?;
```

The features `kwp`, `tp20`, `kw1281` and `gmlan` have the protocols of older control units.
[Its README](crates/canbus-uds/README.md) says which is for what.

## Decoding what others say

With the feature `decode`, the protocol crates also read conversations that they don't take part
in, on a bus or from a log file:

```rust
use canbus::{Decoder, Decoders};

let mut decoders = Decoders::new()
    .with(IsoTpDecoder::new().carrying(UdsDecoder))
    .with(J1939Decoder::new());
for msg in canbus_io::read("drive.blf")? {
    if let Some(info) = decoders.feed(&msg?) {
        println!("{info}"); // ISO-TP SF (3 B): 22 F1 90 | UDS …
    }
}
```

## J1939

`rust-can-j1939` claims an address, and sends and receives messages of up to 1785 bytes, or
117 MB with the extended transport protocol. A thread answers the other nodes:

```rust
use canbus_j1939::{Config, J1939, J1939Message, Name, Pgn};

let config = Config::default().with_address(0x80);
let node = J1939::open(bus, Name::from_raw(0x8000_0000_0000_1234), config)?;
node.send(&J1939Message::new(Pgn::new(0xEF00)?, [7; 100]).with_destination(0x90))?;
let msg = node.recv(Some(Duration::from_secs(1)))?;
```

## CANopen

`rust-can-canopen` reads and writes the objects of other nodes, sets up and receives their
PDOs, watches their states, and gives them node-IDs. It can also be a device itself, with
objects from an EDS file:

```rust
use canbus_canopen::{Network, NmtCommand, NodeId};

let network = Network::open(bus)?;
let drive = network.node(NodeId::new(5)?);
let device_type: u32 = drive.read(0x1000, 0)?;
drive.write(0x1017, 0, &500_u16)?; // a heartbeat every 500 ms
drive.command(NmtCommand::Start);
let event = network.recv_event(Some(Duration::from_secs(1)))?;
```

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
`sllin` driver does. BLF, ASC, MF4 and pcap files can hold LIN messages too.

`Ldf` of `rust-can-db` reads a network's description, with its signals and schedules. The feature
`lin` of `rust-can-uds` has LIN's transport protocol, for UDS on LIN nodes, and assigns their
addresses and identifiers.

## ELM327, K-Line, J1850 and J1708

`canbus::legacy` has CAN through ELM327 and OBDLink adapters, and vehicle buses from before
CAN. Each of those has a trait with messages as they are:

```rust
let config = RawKLineConfig::new("/dev/ttyUSB0"); // a plain cable
let link = config.open()?;
let request = KLineFrame::physical(0x10, 0xF1, &[0x1A, 0x90])?;
if let Some(answer) = link.request(&request, Duration::from_secs(1))? {
    println!("{:02X?}", answer.data());
}
```

`canbus::open` presents them as a CAN bus, with the header as the identifier, as CANExplorer
does.

With the feature `ble`, ELM327 adapters are also reached by Bluetooth Low Energy, by their name or
address: `elm327:ble://OBDLink CX@500k`. On Linux, building that needs the development files of
libdbus, or a C compiler with `ble_vendored`.

## CAN XL

SocketCAN sends and receives CAN XL frames on interfaces that have it, with Linux 6.2 or
newer. The virtual bus has them too, and the log formats candump, BLF, TRC 3.0, pcap and pcapng.

## Python

[python/](python) has the buses, log files and protocols for Python, with python-can's names, so
that `import rust_can as can` is enough for many programs. It is also a plugin for python-can,
whose programs can then use the backends here, such as `interface="rust_pcan"`.

## Speed

Reading a BLF file of 1000 MB with 88 million messages takes 4.2 s, which is 21 million
messages per second. python-can 4.6.1 reads about 1 million per second,
measured on the first 2 million of them.
Measured by `tools/bench_blf.py` on a computer with 8 threads, of which python-can uses one
and `rust-can-io` two.

`tools/bench.py` compares more with python-can: classic frames with eight bytes, on buses and
in log files of 100,200 messages. These are medians with python-can 4.7.0 and Python 3.13 on
an Intel Core Ultra 5 226V. SocketCAN was measured on a `vcan` interface, so without an
adapter or the time that frames take on a real bus.

| Time per frame | rust-can | python-can | |
| --- | --- | --- | --- |
| Build a frame | 7.8 ns | 367 ns | 47× |
| `virtual`: send | 210 ns | 2.6 µs | 12× |
| `virtual`: receive | 95 ns | 570 ns | 6.0× |
| `socketcan`: send | 624 ns | 2.5 µs | 4.1× |
| `socketcan`: receive | 456 ns | 2.1 µs | 4.7× |
| `socketcan`: to another process and back | 6.3 µs | 14.6 µs | 2.3× |

| Read, per message | rust-can | python-can | |
| --- | --- | --- | --- |
| BLF | 55 ns | 1.0 µs | 19× |
| MF4 | 290 ns | 10.5 µs | 36× |
| ASC | 314 ns | 2.3 µs | 7.4× |
| candump | 276 ns | 1.6 µs | 5.7× |
| TRC | 440 ns | 1.1 µs | 2.4× |
| CSV | 200 ns | 789 ns | 3.9× |
| SQLite | 438 ns | 1.2 µs | 2.7× |

| Write, per message | rust-can | python-can | |
| --- | --- | --- | --- |
| BLF | 721 ns | 1.4 µs | 1.9× |
| MF4 | 368 ns | 37.7 µs | 102× |
| ASC | 488 ns | 1.6 µs | 3.3× |
| candump | 405 ns | 621 ns | 1.5× |
| TRC | 552 ns | 2.8 µs | 5.0× |
| CSV | 213 ns | 532 ns | 2.5× |
| SQLite | 478 ns | 1.2 µs | 2.4× |

Log files are read into the columns of a `FrameBatch` at 2 to 15 million messages per second.
`tools/bench_db.py` compares signal databases with cantools 45, on the same computer with
Python 3.12:

| | rust-can | cantools | |
| --- | --- | --- | --- |
| Open a file | 118 µs | 6.6 ms | 56× |
| Decode a frame with 5 signals | 148 ns | 2.0 µs | 14× |
| Encode it | 532 ns | 5.7 µs | 11× |
| One signal of many frames, per frame | 6.3 ns | 1.9 µs | 307× |

On eight `vcan` interfaces at once, 200,000 frames per second are received without a loss
(`tools/bench-load.sh`).

rust-can's MF4 file was a quarter larger than python-can's; the others were about the same size.

## Backends

Each is a cargo feature of `rust-can` with the interface's name. `virtual` and `socketcan`
are on by default.

<!-- backend status: start -->
| Interface | Works on | Status |
| --- | --- | --- |
| `virtual` | Every system | stable |
| `socketcan` | Linux | simulated |
| `socketcand` | Every system | simulated |
| `pcan` | Windows, Linux, macOS | simulated |
| `kvaser` | Windows, Linux | simulated |
| `kvaser_mac` | macOS | simulated |
| `vector` | Windows | simulated |
| `tosun` | Windows, Linux | simulated |
| `zlg` | Windows | simulated |
| `toomoss` | Windows, Linux, macOS | simulated |
| `ixxat` | Windows | simulated |
| `etas` | Windows | simulated |
| `nixnet` | Windows, Linux | simulated |
| `nican` | Windows, 32-bit | simulated |
| `neovi` | Windows, Linux, macOS | simulated |
| `systec` | Windows | simulated |
| `iscan` | Windows | simulated |
| `neousys` | Windows, Linux | simulated |
| `usb2can` | Windows, 32-bit | simulated |
| `j2534` | Windows | simulated |
| `rp1210` | Windows | simulated |
| `plin` | Windows | simulated |
| `kvaser_lin` | Windows, Linux | simulated |
| `vector_lin` | Windows | simulated |
| `tosun_lin` | Windows, Linux | simulated |
| `slcan` | Every system | simulated |
| `serial` | Every system | simulated |
| `robotell` | Every system | simulated |
| `seeedstudio` | Every system | simulated |
| `usbcan_analyzer` | Every system | simulated |
| `gvret` | Every system | simulated |
| `gs_usb` | Windows, Linux, macOS | simulated |
| `cantact` | Windows, Linux, macOS | simulated |
| `canalystii` | Windows, Linux, macOS | simulated |
| `panda` | Windows, Linux, macOS | simulated |
| `udp_multicast` | Every system | stable |
| `canexplorer_remote` | Every system | simulated |
| `panda_udp` | Every system | simulated |
| `elm327` | Every system | simulated |
| `elm327_vpw` | Every system | simulated |
| `elm327_kline` | Every system | simulated |
| `kline_raw` | Windows, Linux, macOS | simulated |
| `j1708` | Every system | simulated |
<!-- backend status: end -->

- **stable:** passes the conformance suite on the real thing.
- **tested on …:** passed `can hwtest` on these adapters. The reports are in
  [docs/hardware-reports](docs/hardware-reports), and new ones are welcome.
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
tools/test-vcan.sh        # SocketCAN, socketcand and ISO-TP; Linux with the vcan module
tools/check-features.sh   # every feature builds alone
tools/check_logs.py check # log files, against python-can (pip install python-can asammdf scapy)
cd python && maturin develop && pytest    # the Python package; see its README
```

Some tests need another program, and are skipped without it. `CANBUS_TEST_PYTHON` names a
Python with python-can and msgpack, for `udp_multicast`, and with dbus-fast, for `ble://`.
`CANBUS_TEST_CAN_SERVER` names one that can import CANExplorer's `can_server`, for
`canexplorer_remote`. `CANEXPLORER_SOURCE` is the directory of CANExplorer, with its Python in
`.venv`, to compare diagnostics and decoders. With `CANBUS_TEST_PYTHON`, the protocols, databases
and A2L files are also compared with other packages: `ci.yml` lists them.

With two or more adapters on one cable, `CANBUS_TEST_RIG` checks that each hears the
others:

```sh
CANBUS_TEST_RIG="socketcan:can0@500k socketcan:can1@500k" cargo test --test rig
```

The workflow `rig.yml` does that every night on a computer with adapters, once there is one.
With PEAK adapters, [tests/trace-pcan](tests/trace-pcan/src/lib.rs) records what their library
says, to find out where the simulated one behaves differently.

CI generates the table above from its results. To update it, put the logs of the `test`
and `vcan` jobs in a directory and run `tools/backend_status.py DIRECTORY --write README.md`.

## License

MIT
