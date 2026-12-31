# rust-can-j1939

SAE J1939 for `rust-can`, the protocol of trucks, buses, and agricultural and construction
machines: parameter groups, messages of up to 1785 bytes with the transport protocol, and
address claiming.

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

Not included: the extended transport protocol for more than 1785 bytes, J1939 on CAN FD
(J1939-22), and what the parameters in a message mean, as SAE sells that list.

With the feature `decode`, `J1939Decoder` reads what others send to each other.

In code, the crate is called `canbus_j1939`.
