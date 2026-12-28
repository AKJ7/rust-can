#!/bin/sh
# Checks that rust-can and rust-can-io build without warnings with each feature alone, with none, and in
# the combinations that share code.
set -eu
cd "$(dirname "$0")/.."

export RUSTFLAGS="${RUSTFLAGS:--D warnings}"
for features in "" virtual socketcan socketcand pcan kvaser vector slcan serial robotell \
    seeedstudio usbcan_analyzer gvret gs_usb cantact canalystii panda usb udp_multicast \
    canexplorer_remote canexplorer_remote,tls tls panda_udp ffi tokio futures conformance \
    socketcan,tokio ffi,tokio slcan,tokio conformance,tokio socketcand,slcan; do
    echo "features: ${features:-none}"
    cargo check --quiet --locked -p rust-can --no-default-features --features "$features" "$@"
done
for features in "" gz blf; do
    echo "rust-can-io features: ${features:-none}"
    cargo check --quiet --locked -p rust-can-io --no-default-features --features "$features" "$@"
done
