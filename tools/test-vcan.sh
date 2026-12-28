#!/bin/sh
# Runs the tests that need Linux's virtual CAN interfaces, in a network namespace of
# their own. Needs the vcan kernel module (sudo modprobe vcan), but not root, unless the
# system forbids unprivileged user namespaces; then run it as root.
#
# Usage: tools/test-vcan.sh [socketcan|socketcand] [test arguments]
#
# The real socketcand is tested too, if it is in PATH or CANBUS_TEST_SOCKETCAND names it.
set -eu
cd "$(dirname "$0")/.."

# Built outside, where there is a network.
cargo test -p rust-can --no-run

case "${1:-}" in
    socketcan | socketcand)
        targets="--test $1"
        shift
        ;;
    *) targets="--test socketcan --test socketcand" ;;
esac

socketcand=${CANBUS_TEST_SOCKETCAND:-$(command -v socketcand || true)}
if [ -n "$socketcand" ]; then
    export CANBUS_TEST_SOCKETCAND="$socketcand"
fi
export CANBUS_TEST_VCAN=1

if [ "$(id -u)" = 0 ]; then
    unshare="unshare --net"
else
    unshare="unshare --net --map-root-user"
fi
# shellcheck disable=SC2086 # several words each
exec $unshare sh -euc '
    ip link set lo up
    exec cargo test --offline -p rust-can "$@"
' sh $targets "$@"
