#!/bin/sh
# Checks that rust-can and rust-can-io build without warnings with each feature alone, with none, and in
# the combinations that share code.
set -eu
cd "$(dirname "$0")/.."

export RUSTFLAGS="${RUSTFLAGS:--D warnings}"
for features in "" virtual socketcan socketcand pcan kvaser vector ffi tokio futures conformance \
    socketcan,tokio ffi,tokio conformance,tokio; do
    echo "features: ${features:-none}"
    cargo check --quiet --locked -p rust-can --no-default-features --features "$features" "$@"
done
echo "rust-can-io without features"
cargo check --quiet --locked -p rust-can-io --no-default-features "$@"
