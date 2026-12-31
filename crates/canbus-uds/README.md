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

## Other protocols

Each is a feature, and a module of the same name:

| Feature | What | Vehicles |
| --- | --- | --- |
| `obd` | OBD-II (SAE J1979, also J1979-2): values with units, fault codes, tests, VIN | every car |
| `kwp` | KWP2000 (ISO 14230-3), over K-Line, ISO-TP or TP 2.0 | of about 1996 to 2011 |
| `tp20` | TP 2.0, the VW group's transport protocol on CAN | of about 2000 to 2011 |
| `kw1281` | KW1281, the VW group's protocol before KWP2000 | of about 1995 to 2005 |
| `gmlan` | GMLAN diagnostics (GMW3110) | of GM, of about 2004 to 2016 |
| `lin` | LIN's transport protocol (ISO 17987-2) under UDS, and the configuration of nodes | with LIN nodes |
| `decode` | Decoders of all these and UDS, for traffic between others | |

```rust
use canbus_uds::kwp::{DtcGroup, KLine, KwpClient};
use canbus_uds::tp20::Tp20;

let engine = KwpClient::new(Tp20::connect(bus, 0x01)?); // a VW's engine, on CAN
let engine = KwpClient::new(KLine::new(kline_bus, 0x10)?); // or on a K-Line
for dtc in engine.dtcs(DtcGroup::All)? {
    println!("{:05} {}", dtc.code, dtc.sae()); // VW's number, or the usual P0420
}
```

Some of these have no public specification. The documentation of each module names its sources, and
says what is a guess. None of them has been tried on a real vehicle.

What only a manufacturer knows is not in it: keys for security access, signatures and the
meaning of data come from functions that you write.

In code, the crate is called `canbus_uds`.
