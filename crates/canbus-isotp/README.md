# rust-can-isotp

ISO-TP (ISO 15765-2) for `rust-can`: messages longer than a CAN frame, as UDS and OBD-II
use them. On classic CAN and CAN FD, with normal, extended and mixed addressing.

```rust
use canbus_isotp::{Address, Config, IsoTp};

let bus = canbus::open("socketcan:can0".parse()?)?;
let address = Address::normal(id::standard(0x7E0)?, id::standard(0x7E8)?);
let mut ecu = IsoTp::new(bus, address, Config::default())?;
ecu.send(&[0x22, 0xF1, 0x90])?; // UDS: read the VIN
if let Some(answer) = ecu.recv(Some(Duration::from_secs(1)))? {
    println!("{answer:02X?}");
}
```

`Link` is the protocol alone, without a bus, a clock or threads, for async programs and
firmware. Without the default `std` feature the crate is `no_std` (it needs `alloc`).

With the feature `decode`, `IsoTpDecoder` reads what others send to each other.

In code, the crate is called `canbus_isotp`.
