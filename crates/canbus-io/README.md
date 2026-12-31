# rust-can-io

Reads and writes files of CAN messages, for `rust-can` or without it: Vector's BLF and ASC,
candump's logs (also with CAN XL), PEAK's TRC, python-can's CSV, and python-can's human-readable lines
(writing only), and Wireshark's pcap and pcapng. The text formats can be compressed (`.gz`).
BLF, ASC, MF4, pcap and pcapng also hold LIN: `next_entry` and `write_entry` have both.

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

- **`seek`** goes on at a time, without reading a large file up to there.
- **`RotatingWriter`** starts a new file by size or age.
- **`TriggeredWriter`** keeps the last seconds in memory and only writes them when something happens,
  along with what follows.

In code, the crate is called `canbus_io`.
