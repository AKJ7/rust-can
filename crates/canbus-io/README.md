# rust-can-io

Reads and writes files of CAN messages, for `rust-can` or without it: Vector's BLF and ASC,
candump's logs (also with CAN XL), PEAK's TRC, python-can's CSV, and python-can's human-readable lines
(writing only). The text formats can be compressed (`.gz`).

Two formats are cargo features that are off by default:

- **`mf4`:** the bus logging part of ASAM MDF 4, as asammdf, python-can and data loggers
  write it. Files with signals instead of frames have nothing to read here.
- **`sqlite`:** python-can's databases (`.db`). It compiles SQLite, which needs a C compiler.

```rust
for msg in canbus_io::read("drive.asc")? {
    println!("{:?}", msg?.frame);
}
canbus_io::convert("in.trc", "out.log")?;
```

In code, the crate is called `canbus_io`.
