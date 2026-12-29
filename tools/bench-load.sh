#!/bin/sh
# Sends 200 000 frames per second on eight virtual CAN interfaces, receives them in batches, and
# fails if one is lost. Needs the vcan kernel module, like tools/test-vcan.sh.
#
# Usage: tools/bench-load.sh [frames per second [seconds]]
set -eu
cd "$(dirname "$0")/.."

cargo build --release -p bench
export rate="${1:-200000}" seconds="${2:-60}"
if [ "$(id -u)" = 0 ]; then
    unshare="unshare --net"
else
    unshare="unshare --net --map-root-user"
fi
exec $unshare sh -euc '
    buses=
    for i in 0 1 2 3 4 5 6 7; do
        ip link add "vcan$i" type vcan
        ip link set "vcan$i" up
        buses="$buses socketcan:vcan$i"
    done
    # shellcheck disable=SC2086 # several words
    target/release/bench load "$rate" "$seconds" $buses
'
