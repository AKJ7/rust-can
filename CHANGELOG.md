# Changelog

This project follows [Semantic Versioning](https://semver.org). Before 1.0, a new minor
version may break existing code. All crates share their version.

## Unreleased

DoIP, XCP, CCP and A2L, the rest of the J1939 family, LIN descriptions and diagnostics, and what the
log formats lacked. None of it has been tried on a real vehicle, control unit or tractor, or with
files from CANoe or data loggers. Where a standard isn't free, the layouts are those of open
implementations, which the documentation names.

- **DoIP:** the new crate `rust-can-doip` finds vehicles and carries UDS over Ethernet, over TCP or,
  with the feature `tls`, TLS. `Gateway` is the other end, with simulated control units or in front of
  a CAN bus. Tested against `doipclient` and CANExplorer.
- **XCP and CCP:** the new crate `rust-can-xcp` reads and writes memory, measures, stimulates and
  programs, over CAN, CAN FD, UDP and TCP. It has a simulated slave. Tested against pyXCP and
  CANExplorer.
- **A2L:** the new crate `rust-can-a2l` reads A2L files and converts values, curves and maps, also
  directly in a control unit with the feature `xcp`. It reads CDFX files and changes the values in
  them. Tested against pya2l and CANExplorer.
- **J1939:** messages of up to 117 MB with the extended transport protocol, and J1939-22 on CAN FD.
  New features are `diagnostics` (DM1 and DM2), `isobus` (a client for the virtual terminal and the
  task controller), `nmea2000`, `rvc` and `j1587`.
- **LIN descriptions:** `rust-can-db` reads and writes LDF files, and with the feature `lin` makes a
  `Schedule` of theirs. Schedules can have sporadic frames, and slots for diagnostics in between. Tested against `ldfparser`.
- **LIN diagnostics:** the feature `lin` of `rust-can-uds` has LIN's transport protocol as a
  `Transport`, so UDS works on LIN nodes, and it assigns addresses and identifiers.
- **Log files:**
  - pcap and pcapng, for Wireshark and tcpdump, with CAN, CAN FD, CAN XL and LIN. Also in Python.
  - LIN in ASC and MF4, and CAN XL in BLF and TRC. `LogReader::next_entry` and
    `LogWriter::write_entry` have CAN and LIN messages in one order, and `convert` keeps both.
  - TRC files of all versions from 1.0 to 3.0 are read, and `WriteOptions::trc_version` chooses the
    one to write.
  - `LogReader::seek` goes on at a time, in most formats without reading the file up to there.
  - `TriggeredWriter` keeps the last seconds in memory, and writes them when something happens.
  - **Fixed:** the frame types `FE` and `BI` in TRC files were swapped, as they are in python-can.
    By PEAK's description, `FE` has only the error state indicator, and `BI` also the faster bit
    rate. Files with such frames that were written by earlier versions are now read differently.
- **Command line:** `can logger --trigger` records around a message or an error frame, `--trc-version`
  chooses the version of TRC files, and `can player --from` starts later.

## 0.6.0 (2026-12-30)

UDS, OBD-II and the diagnostics before them, signal databases, decoding of recorded traffic,
messages in batches, and a Python package that doesn't need python-can. 0.3.0 to 0.5.0 were never
published, so for users of crates.io this release also has all that is listed under them. As
before, nothing has been tested on a real adapter or with a vendor's driver.

- **Receiving in batches:** `Bus::recv_batch` takes many messages at once, natively in SocketCAN
  (`recvmmsg`), in the backends of vendors' libraries and in the serial, USB and network ones.
  `FrameBatch` has messages as columns, in the layout of CANExplorer, and
  `LogReader::read_batch` reads files into them. Async buses have the same.
- **Lost frames:** `Bus::stats` says how many frames were dropped, and how often the adapter
  reported an overrun, where that is known. `Notifier` tells its listeners about them with
  `on_error_from`. SocketCAN has the option `receive_buffer`.
- **`can hwtest`** tests two adapters on one cable and writes a report. `BusInfo` has the versions
  of the firmware and driver, for some adapters. For `j2534` and `gvret`, they are no longer part
  of `device`.
- **UDS:** the new crate `rust-can-uds` has all services of ISO 14229, a client that keeps a
  session alive, requests to several control units at once, flashing with Intel HEX and S-record
  files, and a simulated control unit. The messages and `Exchange`, the protocol alone, also work
  for `no_std`. Tested against `udsoncan` and the simulated control unit of CANExplorer.
- **Signal databases:** the new crate `rust-can-db` decodes and encodes messages by DBC, ARXML
  (AUTOSAR 3 and 4), KCD, SYM and DBF files, and writes DBC files. It has multiplexing on several
  levels, container frames, J1939 parameter groups, and a lenient mode for files with mistakes.
  `SignalRef::decode_batch` takes a signal out of a whole `FrameBatch`, and `Restbus` sends the
  messages of nodes that aren't there. Tested against `cantools`.
- **`can decode`** shows the values in a log file or on a bus. `can viewer --database` shows them
  live, and `can logconvert --database` writes them to a CSV file.
- **Older diagnostics:** `rust-can-uds` has KWP2000, over K-Line, ISO-TP and the VW group's TP 2.0,
  and KW1281 and GMLAN, each behind a feature of its own. Tested against the simulated modules of
  CANExplorer.
- **OBD-II:** the feature `obd` of `rust-can-uds` finds out how a car wants to be asked, on CAN and
  older buses, and reads values with units, fault codes with descriptions, test results and the VIN.
  **`can obd`** prints all of it.
- **Decoding traffic of others:** the trait `Decoder` says what frames mean and puts long messages
  together, within limits on memory. ISO-TP, J1939, CANopen, UDS and the older diagnostics have
  decoders behind the feature `decode`. `can viewer`, `can logger` and `can logconvert` show what
  they say with `--decode`.
- **Bluetooth Low Energy:** the feature `ble` opens ELM327 adapters as `ble://OBDLink CX` or by their
  address, and detection finds them. It isn't on by default, also not in the program `can`, as
  building it on Linux needs libdbus, or a C compiler with `ble_vendored`. Without it, such a
  channel is now an error of the kind `Unavailable`.
- `kvaser_mac`: Kvaser adapters on macOS, through MacCAN's driver.
- **Python without python-can:** `rust_can` now has its own `Message`, `Bus`, `Notifier`,
  `BitTiming`, readers, writers and exceptions, with python-can's names, and python-can is
  optional. New are `recv_batch` with numpy columns, periodic messages that don't need the GIL,
  CAN XL messages, and ISO-TP, J1939, CANopen and UDS. Most of python-can's own tests for these
  classes pass with `rust_can` in its place; the few that don't are listed with their reasons.
  - **Breaking:** the classes for log files with python-can's messages have moved, from
    `rust_can` to `rust_can.plugin`. The names of the interfaces in python-can stay the same.
  - **Breaking:** to use the plugin, install `rust-can-python[python-can]`.
- **Log files:** `LogWriter::append` goes on with a BLF, candump, CSV, text or SQLite file, and
  `write_event` puts comments into ASC and BLF files.
- **Publishing:** a tag now publishes the crates and the Python package, once all tests have
  passed. `docs/releasing.md` says how.
- `zlg` gives classic and CAN FD frames in the order in which they arrived.

Requires Rust 1.85, and a C compiler for the `tls` and `sqlite` features and `rust-can-cli`.
The Python package needs Python 3.10.

## 0.5.0 (2026-12-29, not published)

ISO-TP, J1939 and CANopen, and settings that can grow without breaking code. As before,
nothing has been tested on a real adapter or with a vendor's driver.

- **Breaking:** `BusConfig`, `FdConfig` and `Message` are now `#[non_exhaustive]`, so that they can
  get new fields. Other crates can't build them with `BusConfig { … }` any more. Use
  `BusConfig::new` or `Message::new` and the `with_` methods, of which `BusConfig` has
  new ones, and `FdConfig::new`. Fields can still be read and assigned:

  ```rust
  // before
  BusConfig { bitrate: Some(500_000), ..BusConfig::new("pcan", "PCAN_USBBUS1") }
  // now
  BusConfig::new("pcan", "PCAN_USBBUS1").with_bitrate(500_000)
  ```
- **ISO-TP:** the new crate `rust-can-isotp` has ISO 15765-2, on classic CAN and CAN FD, with
  normal, extended and mixed addressing. `IsoTp` sends and receives on a bus, blocking, and
  `Link` is the protocol alone, also for `no_std`. Tested against Linux's own.
- **J1939:** the new crate `rust-can-j1939` has address claiming and the transport protocol, for
  messages of up to 1785 bytes. `J1939` is a node on a bus, with a thread that answers the
  others, and `Node` is the protocol alone, also for `no_std`. Tested against Linux's own.
- **CANopen:** the new crate `rust-can-canopen` has devices and masters as in CiA 301, LSS
  (CiA 305), and EDS and DCF files (CiA 306). `Network` runs them on a bus, with a thread, and
  `Node` and `Master` are the protocol alone, also for `no_std`. Tested against the Python
  package `canopen`, and block transfer and LSS also against CANopenNode.
- **UDP on Windows:** `udp_multicast` and `panda_udp` no longer read with a timeout there, which
  could lose a message that arrived just as it ran out.
- `tools/bench.py` compares the speed with python-can's; the README has the results.

Requires Rust 1.85, and a C compiler for the `tls` and `sqlite` features and `rust-can-cli`.
The Python package needs Python 3.10 and python-can 4.6.

## 0.4.0 (2026-12-29, not published)

LIN, CAN XL, pass-thru devices, the adapters of twelve more vendors, vehicle buses from
before CAN, and a Python package. As before, nothing has been tested on a real adapter or
with a vendor's driver; the README says what each backend was tested against. Code for 0.3.0
should work unchanged.

- **Pass-thru devices:** two backends for vehicle diagnostic adapters, through the driver
  that comes with them. Windows only.
  - `j2534`: SAE J2534-1 (04.04).
  - `rp1210`: TMC RP1210.
  - The new crate `rust-can-bridge32` runs 32-bit drivers for 64-bit programs. Its protocol
    for J2534 is that of CANExplorer's bridge.
- **CAN XL on SocketCAN:** used when the interface has it, from Linux 6.2, or asked for with
  the option `xl`. `XlFrame` has the RRS bit. candump's log files hold CAN XL frames, and
  `can send` and `can viewer` know them.
- **ELM327 adapters and buses from before CAN:** five backends in `canbus::legacy`, tested
  only against simulated adapters and control units. Each bus that isn't CAN has a trait of
  its own, and `AsCan` presents it as a CAN bus as CANExplorer does. Adapters can be on a
  serial port, Wi-Fi or, on Linux, classic Bluetooth.
  - `elm327`: CAN through ELM327 and OBDLink adapters.
  - `elm327_vpw`: J1850 VPW through the same.
  - `elm327_kline`: K-Line (ISO 9141-2, ISO 14230) through the same.
  - `kline_raw`: K-Line through a plain cable: ISO 14230 and VW's KW1281.
  - `j1708`: J1708, through an RS-485 adapter.
- **More vendors' adapters:** twelve backends, tested only against simulated libraries.
  - `tosun`: TOSUN, through libTSCAN, with CAN FD.
  - `zlg`: ZLG, through zlgcan, with CAN FD. Windows only.
  - `toomoss`: Toomoss, through the USB2XXX library, with CAN FD.
  - `ixxat`: HMS's Ixxat, through the VCI, with CAN FD. The adapter can send periodically by
    itself. Windows only.
  - `etas`: ETAS, through BOA, with CAN FD. Windows only.
  - `nixnet`, `nican`: National Instruments, through NI-XNET, with CAN FD, and the older
    NI-CAN, which is for 32-bit Windows programs.
  - `neovi`: Intrepid, through icsneo40 or libicsneo, with CAN FD.
  - `systec`: SYS TEC's USB-CANmodul. Windows only.
  - `iscan`: Thorsis's isCAN. Windows only.
  - `neousys`: the CAN ports of Neousys's computers.
  - `usb2can`: 8devices' USB2CAN, for 32-bit Windows programs.
- **MF4 files** (`mf4` feature of `rust-can-io`): reads and writes the bus logging part of
  ASAM MDF 4, compressed or not. A file that wasn't finished can still be read.
- **SQLite files** (`sqlite` feature): python-can's databases.
- **LIN:** `canbus::lin` has the `LinBus` trait, with headers, responses, checksums and
  errors as they are, and `Schedule`, which sends from a thread. `LinAsCan` shows LIN as CAN
  frames, as Linux's `sllin` driver does, and `canbus::open` uses it.
  - `plin`: PEAK, through PLIN-API. Windows only.
  - `kvaser_lin`: Kvaser, through LINlib.
  - `vector_lin`: Vector, through the XL Driver Library. Windows only.
  - `tosun_lin`: TOSUN, through libTSCAN. Slaves only listen.
  - `Sllin` is for the `sllin` driver itself.
- **LIN in BLF files:** `blf::Object::lin_message` and `LogWriter::write_lin`.
- **Python:** the package `rust-can-python`, in `python/`, gives python-can programs every
  backend as `rust_<name>`, and faster readers and writers of log files.
- `LogReader::open_as` and `LogWriter::create_as` take the format instead of going by the
  extension, and `LogReader::start` tells when the recording started.
- `can` has the new backends.
- Functions in `vendor_library!` can have a `cfg`.
- Fixed: TRC files with a message more than 213 days after the start couldn't be read.

Requires Rust 1.85, and a C compiler for the `tls` and `sqlite` features and `rust-can-cli`.
The Python package needs Python 3.10 and python-can 4.6.

## 0.3.0 (2026-12-28, not published)

Many more adapters, log files and a command-line program. As before, nothing has been tested
on a real CAN adapter; the README says what each backend was tested against. Code for 0.2.0
should work unchanged.

- **Vendors' adapters:** three backends, each a cargo feature. They load the vendor's
  library when a bus opens. They have only been tested against simulated libraries, not on
  adapters or with the vendors' drivers.
  - `pcan`: PEAK, through PCAN-Basic.
  - `kvaser`: Kvaser, through CANlib.
  - `vector`: Vector, through the XL Driver Library. Windows only.
- **Serial adapters:** six backends for adapters that look like a serial port, also over
  TCP (`socket://HOST:PORT`). They have only been tested against simulated adapters.
  - `slcan`: Lawicel's text protocol, as `CANable` and many others speak it, with CAN FD.
  - `serial`: python-can's protocol for serial lines.
  - `robotell`: Robotell USB-CAN.
  - `seeedstudio`, `usbcan_analyzer`: "USB-CAN Analyzer" modules, as python-can and
    CANExplorer drive them.
  - `gvret`: ESP32RET, Macchina M2 and others that SavvyCAN supports.
- **USB adapters with an open protocol:** four backends in pure Rust, without libusb or a
  vendor's library. They have only been tested against simulated adapters, and the part that
  talks to USB itself not at all yet.
  - `gs_usb`: candleLight and others that Linux's `gs_usb` driver knows, with CAN FD.
  - `cantact`: CANtact and CANtact Pro.
  - `canalystii`: CANalyst-II.
  - `panda`: comma.ai's red panda, and the one in the comma three, 3X and four.
- **Buses over the network:**
  - `udp_multicast`: shared with python-can programs over UDP multicast. Not tested on
    macOS.
  - `canexplorer_remote`: buses that CANExplorer's `can-server` shares, also over TLS
    (`tls` feature).
  - `panda_udp`: what a white panda receives, over Wi-Fi.
- **Detection:** `canbus::detect::detect` lists the channels of every backend, and says for
  each what came of it: found, nothing, not available and why, failed, or too slow.
  `check` tells which backends can work. Vendors' libraries can be asked in a process of
  their own, so that a crash does no harm. Other crates add theirs with
  `register_detector`.
- **Notifier:** `Notifier` receives from several buses and passes every message to
  `Listener`s, such as `BufferedReader`, `Redirect` (a gateway) and closures. A slow
  listener doesn't hold up the others. `AsyncNotifier` does the same for async buses.
- **Periodic sending:** `Periodic` sends frames at a fixed period, from one thread per bus,
  or by the kernel with SocketCAN. Tasks can change their frames while they run.
- **Log files:** the new crate `rust-can-io` reads and writes BLF, ASC, candump, TRC
  and CSV files, compressed or not, converts between them, and prints messages as python-can
  does. `RotatingWriter` starts a new file by size or time, and `Pacer` replays messages at
  the times they were recorded.
- **Command-line tools:** the new crate `rust-can-cli` has the program `can`, which records,
  replays, shows, sends, converts and bridges, with python-can's options. `can detect` lists
  the channels there are, and `can check` the interfaces that work.
- `ErrorFrame::from_linux` and `to_linux` convert the Linux kernel's error messages.
- `BusInfo::device` names the adapter, with its serial number or device ID.

Requires Rust 1.85, and a C compiler for the `tls` feature and `rust-can-cli`.

## 0.2.0 (2026-12-28)

The first real release: 0.1.0 only reserved the name. Nothing in it has been tested on a
real CAN adapter yet; the README says what each backend was tested against.

- **Frames:** classic, remote, CAN FD, CAN XL and error frames that can't be built
  invalid, with `embedded-can` identifiers and traits. `rust-can-core` is `no_std`.
- **Bit timing** for classic CAN and CAN FD, calculated as python-can does.
- **Buses:** the `Bus` trait, with filters, own messages, bus state and capabilities.
- **Configuration:** buses open by name, from code, a string such as
  `socketcan:can0@500k`, or python-can's configuration files and environment variables.
- **Backends:**
  - `virtual`: a bus inside the process, with error injection and simulated timing.
  - `socketcan`: Linux network interfaces.
  - `socketcand`: a Linux computer's interfaces over TCP, from any system.
- **Async** (`tokio` feature): every backend, SocketCAN without a thread of its own.
  `Stream` and `Sink` adapters with the `futures` feature.
- **For writing backends:** `register`, a conformance suite (`conformance` feature), and
  loading vendor libraries at runtime (`ffi` feature).

Requires Rust 1.85.
