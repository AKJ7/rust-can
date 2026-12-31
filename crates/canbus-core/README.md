# rust-can-core

The core of `rust-can`, which gives Rust one API over every CAN adapter: frames,
identifiers, bit timing, errors and the `Bus` traits, without any backend.

Most programs want `rust-can`, which re-exports all of this. Use this crate directly to
write a backend in a crate of its own, or to share frame types with firmware: without
the default `std` feature it is `no_std` (it needs `alloc`).

`Decoder` is the trait for reading protocols in the traffic of others, which the protocol crates
implement.

In code, the crate is called `canbus_core`.
