# rust-can-j1939

SAE J1939 for `rust-can`, the protocol of trucks, buses, and agricultural and construction
machines: parameter groups, address claiming, and long messages with the transport protocol,
the extended one, and that of J1939-22 on CAN FD.

```rust
use canbus_j1939::{Config, J1939, J1939Message, Name, Pgn};

let bus = canbus::open("socketcan:can0".parse()?)?;
let name = Name::from_raw(0x8000_0000_0000_1234);
let config = Config::default().with_address(0x80);
let node = J1939::open(bus, name, config)?; // claims the address

node.request(Pgn::new(0xFEEC)?, None)?; // who has a vehicle identification number?
while let Some(msg) = node.recv(Some(Duration::from_secs(2)))? {
    println!("{:02X} sent {}: {:02X?}", msg.source, msg.pgn, msg.data);
}
```

`Node` is the protocol alone, without a bus, a clock or threads, for async programs and
firmware. Without the default `std` feature the crate is `no_std` (it needs `alloc`).

More with these features:

- `decode`: `J1939Decoder` reads what others send to each other.
- `diagnostics`: fault codes in DM1 and DM2.
- `isobus`: ISO 11783, for an implement on a virtual terminal and a task controller. Not
  tested on a tractor.
- `nmea2000` and `rvc`: names of messages, and which ones of NMEA 2000 are fast packets.
- `j1587`: the messages on J1708, from before J1939.

Not included: what the parameters in other messages mean, as SAE sells that list.

In code, the crate is called `canbus_j1939`.
