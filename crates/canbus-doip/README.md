# rust-can-doip

DoIP (ISO 13400-2) for `rust-can`: diagnosing vehicles over Ethernet. It carries the messages of
`rust-can-uds`, whose `Client` works unchanged.

```rust
use canbus_doip::{Config, Connection, discover};
use canbus_uds::Client;

for vehicle in discover()? {
    println!("{} at {}", vehicle.announcement.vin(), vehicle.host);
}
let connection = Connection::open("169.254.10.20:13400", Config::default())?;
let engine = Client::new(connection.target(0x1001)?);
let gearbox = Client::new(connection.target(0x1002)?); // over the same connection
let vin = engine.read_data(0xF190)?;
```

- **`discover`** asks on all networks of the computer, by IPv4 and IPv6. `Discovery` asks on one,
  or a single vehicle, or for a VIN.
- **`Connection`** activates routing, waits for acknowledgements, and answers the gateway's
  questions whether the tester is still there.
- **`Gateway`** is the other end: with simulated control units for tests, or in front of real ones
  on a CAN bus.
- **`Message` and `Assembler`** are the protocol alone.

The feature `tls` encrypts connections, with certificates that you give it. It needs a C compiler.

Tested against `doipclient` and CANExplorer, but not on a real vehicle. The standard isn't free.
The layouts are those of these two and of Scapy.

In code, the crate is called `canbus_doip`.
