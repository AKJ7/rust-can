# rust-can-xcp

XCP and CCP 2.1 (ASAM MCD-1) for `rust-can`: reading and changing the memory of control units while
they run, measuring at their own pace, and programming them.

```rust
use canbus_xcp::{Can, CanConfig, DaqConfig, Signal, Xcp};

let ids = CanConfig::new(id::standard(0x7E0)?, id::standard(0x7E1)?);
let mut ecu = Xcp::connect(Can::new(bus, ids)?)?;
ecu.write(0x2000, &1500_u16.to_le_bytes())?;

let speed = Signal::new("speed", 0x1000, 2).at(1); // at event 1
let mut daq = ecu.measure(&[speed], &DaqConfig::default())?;
let tables = daq.record(Duration::from_secs(10))?; // an array of times, and one for each signal
```

- **Over CAN, CAN FD, UDP and TCP**, or anything that implements `Transport`.
- **Measuring** with lists that are made as needed, or the slave's fixed ones. Reading and writing
  goes on meanwhile. What got lost is counted.
- **Stimulating**, pages, checksums, seed and key with your own function, and programming.
- **`ccp`** has the same for CCP, except stimulating.
- **`Slave`** is a simulated control unit for tests.

What the addresses mean is in the control unit's A2L file, which `rust-can-a2l` reads.

Tested against pyXCP and CANExplorer, but not on a real control unit. The standards aren't free. The
layouts are those of open implementations.

In code, the crate is called `canbus_xcp`.
