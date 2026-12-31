# rust-can-a2l

A2L files (ASAM MCD-2 MC) for `rust-can`: what is where in a control unit's memory, and what it
means. With `rust-can-xcp` it measures and calibrates by name.

```rust
use canbus_a2l::{A2l, Values};
use canbus_xcp::{Can, DaqConfig, Xcp};

let a2l = A2l::open("engine.a2l")?;
let mut ecu = Xcp::connect(Can::new(bus, a2l.xcp_on_can()?)?)?;

a2l.write_to(&mut ecu, "IdleTarget", &Values::new([850.0]))?;
let map = a2l.read_from(&mut ecu, "FuelMap")?; // values and axes, in their units

let mut daq = ecu.measure(&a2l.signals(&["EngineSpeed"], 1)?, &DaqConfig::default())?;
let tables = daq.record(Duration::from_secs(10))?;
let speeds = a2l.column(&tables, "EngineSpeed", false)?;
```

- **Values, blocks, texts, curves and maps**, with all kinds of conversions and axes that are
  stored, shared, fixed or curves themselves.
- **A mistake doesn't end the reading.** `problems()` has what was left out, and why.
- **Any memory**: XCP and CCP with the feature `xcp`, an `Image` of a program, or your own `Memory`.
- **`Cdfx`** reads files with values, and changes the values in existing ones.

More than two axes, pointers in layouts, rescaled axes and the structures of version 1.7 aren't
supported.

Tested against CANExplorer and pya2l. The standards aren't free. What is in the files is taken from
these two.

In code, the crate is called `canbus_a2l`.
