# rust-can-bridge32

Most J2534 and RP1210 drivers, which vehicle diagnostic adapters come with, are 32-bit DLLs.
A 64-bit program can't load them. With this program next to it, one that uses
[rust-can](https://github.com/AKJ7/rust-can) can use them anyway: it starts the bridge by
itself when a driver needs it, and talks to it over its standard input and output.

Build it for 32-bit Windows, and put `rust-can-bridge32.exe` in the directory of the program:

```sh
rustup target add i686-pc-windows-msvc
cargo build --release -p rust-can-bridge32 --target i686-pc-windows-msvc
```

If it is somewhere else, give its path in the bus's `bridge` option or the environment variable
`RUST_CAN_BRIDGE`.

For J2534 it speaks version 1 of the protocol of CANExplorer's bridge, so either program can
use the other's bridge. The documentation of `canbus::passthru::bridge` describes it.
