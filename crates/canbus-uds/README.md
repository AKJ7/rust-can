# rust-can-uds

UDS (ISO 14229) for `rust-can`: diagnosing and flashing control units.

```rust
use canbus_isotp::{Address, Config, IsoTp};
use canbus_uds::{Client, Session, StatusMask};

let bus = canbus::open("socketcan:can0".parse()?)?;
let address = Address::normal(id::standard(0x7E0)?, id::standard(0x7E8)?);
let ecu = Client::new(IsoTp::new(bus, address, Config::default())?);

ecu.session(Session::EXTENDED)?;
ecu.keep_alive(Duration::from_secs(2))?;
let vin = ecu.read_data(0xF190)?;
for dtc in ecu.read_dtcs(StatusMask::CONFIRMED)? {
    println!("{dtc}");
}
```

- **`Client`:** a method for each service. It waits as long as the control unit asks for,
  repeats what it was too busy for, and can keep the session alive in the background. A
  refusal is an error with its code.
- **`Endpoint`:** several control units on one bus, and requests to all of them at once.
- **`Flash`:** programs a control unit with an Intel HEX or S-record file. It never repeats
  erasing or writing by itself.
- **`Server`:** a simulated control unit, for tests.
- **`Exchange`, `Request` and `Response`:** the protocol and its messages alone, without a
  transport, a clock or threads, for async programs and firmware. Without the default `std`
  feature the crate is `no_std` (it needs `alloc`).

What only a manufacturer knows is not in it: keys for security access, signatures and the
meaning of data come from functions that you write.

In code, the crate is called `canbus_uds`.
