# rust-can-db

Signal databases for [`rust-can`](https://crates.io/crates/rust-can): what the bits of each
message mean, from DBC, ARXML, KCD, SYM and DBF files, and LDF files for LIN. In code, the crate is called `canbus_db`.

```rust
use canbus_db::Database;

let db = Database::open("powertrain.dbc")?;
println!("{}", db.decode(&frame)?); // EngineData: EngineSpeed=1500 rpm, Gear=First

let frame = db.encode("EngineData", &[("EngineSpeed", 1500.0)])?;
```

- **Signals** in both byte orders, signed, floating point (16, 32 and 64 bits), or longer than 64
  bits, with scaling, units and names for values. Multiplexers can depend on each other.
- **Messages** are found by their identifier, or by their parameter group for J1939.
- **Encoding** checks the limits in the file, unless `EncodeOptions` says otherwise. Signals
  without a value have their initial one.

## Whole recordings

`decode_batch` takes one signal out of a `FrameBatch`, which `rust-can-io` reads files into:

```rust
let speed = db.signal("EngineData.EngineSpeed")?;
let mut samples = Samples::default();
while log.read_batch(&mut batch, 10_000)? > 0 {
    speed.extend_samples(&batch, &mut samples); // times and values
    batch.clear();
}
```

## Files

| Format | From | |
| --- | --- | --- |
| DBC | Vector | also written, with attributes, long names and extended multiplexing |
| ARXML | AUTOSAR 3 and 4 | CAN only: also multiplexed, container (short headers) and secured PDUs |
| KCD | Kayak | |
| SYM | PEAK | from version 6.0 on |
| DBF | BUSMASTER | |
| LDF | LIN 1.3 to 2.2, SAE J2602 and ISO 17987 | also written: see below |

Many files have mistakes. The first one is an error, or with `LoadOptions::with_lenient`, what is
wrong is left out and `Database::warnings` lists it. The encoding of the text is found out, or
given with `with_encoding`.

`Database::contents` is what a file says as plain data. Change it, build a new `Database` of it,
and write that with `to_dbc`, which also says what a DBC file can't hold.

If two messages have the same identifier, frames are decoded as the first. `Contents::retain_bus`
picks one of several buses.

## LIN

`Ldf` has all that is in a LIN description file: nodes, frames, signals, encodings and schedules. It
decodes and encodes, can be changed, and is written with `to_text`. With the feature `lin`, a master
runs its schedules:

```rust
let ldf = Ldf::open("door.ldf")?;
let task = ldf.schedule("Normal")?.run(&bus)?;
task.update(&ldf.encode("WindowControl", &[("Direction", "up")])?)?;
```

## Restbus

With the feature `restbus`, the messages of nodes that aren't there are sent at the cycle times
in the file:

```rust
let bus: Arc<dyn Bus> = canbus::open("socketcan:can0".parse()?)?.into();
let engine = Restbus::new(&db, &["Engine"])
    .modifier(|message, frame| add_checksum(message, frame))
    .start(&bus)?;
engine.set("EngineData", &[("EngineSpeed", 1500.0)])?;
```

## Speed

Compared with cantools 45 on Python 3.12, on an Intel Core Ultra 5 226V. The times are medians
from `tools/bench_db.py`:

| | rust-can-db | cantools | |
| --- | --- | --- | --- |
| Open a file | 118 µs | 6.6 ms | 56× |
| Decode a frame with 5 signals | 148 ns | 2.0 µs | 14× |
| Encode it | 532 ns | 5.7 µs | 11× |
| One signal of many frames, per frame | 6.3 ns | 1.9 µs | 307× |

cantools has no call for a single signal, so it decodes the whole message in the last row.

## Tests

The same files and random frames give the same values as in `cantools`, in both directions, and it
reads the DBC files that this writes. The parsers are tested with thousands of damaged files.
