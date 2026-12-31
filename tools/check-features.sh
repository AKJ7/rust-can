#!/bin/sh
# Checks that rust-can, rust-can-io, rust-can-isotp, rust-can-j1939, rust-can-canopen,
# rust-can-uds, rust-can-db, rust-can-doip, rust-can-xcp and rust-can-a2l build without warnings with each feature alone, with none, and in the combinations that share code.
set -eu
cd "$(dirname "$0")/.."

export RUSTFLAGS="${RUSTFLAGS:--D warnings}"
for features in "" virtual socketcan socketcand pcan kvaser kvaser_mac vector \
    tosun tosun,tosun_lin zlg toomoss ixxat etas nixnet nican neovi systec iscan neousys usb2can \
    j2534 rp1210 j2534,rp1210 \
    lin lin,socketcan plin kvaser_lin vector_lin tosun_lin kvaser,kvaser_lin vector,vector_lin slcan serial robotell \
    seeedstudio usbcan_analyzer gvret gs_usb cantact canalystii panda usb udp_multicast \
    canexplorer_remote canexplorer_remote,tls tls panda_udp \
    elm327 elm327_kline elm327_vpw j1708 kline_raw elm327_kline,kline_raw \
    elm327,elm327_kline,elm327_vpw,j1708,kline_raw ble_vendored ffi tokio futures conformance \
    socketcan,tokio ffi,tokio slcan,tokio conformance,tokio socketcand,slcan; do
    echo "features: ${features:-none}"
    cargo check --quiet --locked -p rust-can --no-default-features --features "$features" "$@"
done
for features in "" gz blf mf4 sqlite; do
    echo "rust-can-io features: ${features:-none}"
    cargo check --quiet --locked -p rust-can-io --no-default-features --features "$features" "$@"
done
for features in "" std; do
    for crate in rust-can-isotp rust-can-j1939 rust-can-canopen rust-can-uds; do
        echo "$crate features: ${features:-none}"
        cargo check --quiet --locked -p "$crate" --no-default-features --features "$features" "$@"
    done
done
for crate in rust-can-isotp rust-can-j1939 rust-can-canopen; do
    echo "$crate features: decode"
    cargo check --quiet --locked -p "$crate" --no-default-features --features decode "$@"
done
for features in diagnostics nmea2000 rvc isobus j1587 decode,nmea2000,rvc,isobus,j1587; do
    for std in "" std,; do
        echo "rust-can-j1939 features: $std$features"
        cargo check --quiet --locked -p rust-can-j1939 --no-default-features --features "$std$features" "$@"
    done
done
echo "rust-can-uds features: lin"
cargo check --quiet --locked -p rust-can-uds --no-default-features --features lin "$@"
for features in kwp tp20 kw1281 gmlan obd decode kwp,tp20,kw1281,gmlan,obd kwp,tp20,kw1281,gmlan,obd,decode; do
    for std in "" std,; do
        echo "rust-can-uds features: $std$features"
        cargo check --quiet --locked -p rust-can-uds --no-default-features --features "$std$features" "$@"
    done
done
for features in "" restbus lin; do
    echo "rust-can-db features: ${features:-none}"
    cargo check --quiet --locked -p rust-can-db --no-default-features --features "$features" "$@"
done
for features in "" tls; do
    echo "rust-can-doip features: ${features:-none}"
    cargo check --quiet --locked -p rust-can-doip --no-default-features --features "$features" "$@"
done
echo "rust-can-xcp"
cargo check --quiet --locked -p rust-can-xcp "$@"
for features in "" xcp; do
    echo "rust-can-a2l features: ${features:-none}"
    cargo check --quiet --locked -p rust-can-a2l --no-default-features --features "$features" "$@"
done
