# rust-can-canopen

CANopen for `rust-can`, the protocol of machines, drives and medical devices: both devices and
the masters that control them.

```rust
use canbus_canopen::{Network, NmtCommand, NodeId};

let bus = canbus::open("socketcan:can0".parse()?)?;
let network = Network::open(bus)?;
println!("There are {:?}", network.scan()?);

let drive = network.node(NodeId::new(5)?);
let device_type: u32 = drive.read(0x1000, 0)?;
drive.write(0x1017, 0, &500_u16)?; // a heartbeat every 500 ms
drive.command(NmtCommand::Start);
while let Some(event) = network.recv_event(Some(Duration::from_secs(1)))? {
    println!("{event:?}"); // states, PDOs, emergencies
}
```

A device is an `ObjectDictionary`, from code or an EDS file, and answers by itself:

```rust
let eds = Eds::from_bytes(&std::fs::read("device.eds")?)?;
let node = Node::new(Some(NodeId::new(6)?), eds.objects, NodeConfig::default())?;
let device = network.add_device(node);
device.with(|node, _| node.set(0x2000, 0, &1500_u16))?; // sends the PDOs that have it
```

- **CiA 301:** the object dictionary, SDO (expedited, segmented and block transfer), PDO (all
  transmission types, and multiplexed ones), NMT, heartbeats and node guarding, SYNC, TIME, EMCY,
  and storing parameters.
- **CiA 305 (LSS):** giving nodes their node-ID and bitrate, with the fast scan.
- **CiA 306:** reading and writing EDS and DCF files.

`Node` and `Master` are the protocol alone, without a bus, a clock or threads, for async
programs and firmware. Without the default `std` feature the crate is `no_std` (it needs
`alloc`).

Not included: CANopen FD, safety-relevant objects (CiA 304), automatic start-up of a network and
redundant masters (CiA 302), device profiles such as CiA 402, and XML device descriptions
(CiA 311).

With the feature `decode`, `CanOpenDecoder` reads what others send to each other.

In code, the crate is called `canbus_canopen`.
