# Changelog

This project follows [Semantic Versioning](https://semver.org). Before 1.0, a new minor
version may break existing code. `rust-can` and `rust-can-core` share their version.

## Unreleased

- **Backends** for three vendors' adapters, each a cargo feature. They load the vendor's
  library when a bus opens. They have only been tested against simulated libraries, not on
  adapters or with the vendors' drivers.
  - `pcan`: PEAK, through PCAN-Basic.
  - `kvaser`: Kvaser, through CANlib.
  - `vector`: Vector, through the XL Driver Library. Windows only.
- `BusInfo::device` names the adapter, with its serial number or device ID.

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
