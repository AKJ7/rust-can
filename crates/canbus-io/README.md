# rust-can-io

Reads and writes files of CAN messages, for `rust-can` or without it: Vector's BLF and ASC,
candump's logs, PEAK's TRC, python-can's CSV, and python-can's human-readable lines
(writing only). The text formats can be compressed (`.gz`).

```rust
for msg in canbus_io::read("drive.asc")? {
    println!("{:?}", msg?.frame);
}
canbus_io::convert("in.trc", "out.log")?;
```

In code, the crate is called `canbus_io`.
