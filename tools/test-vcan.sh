#!/bin/sh
# Runs the tests that need Linux's virtual CAN interfaces, in a network namespace of
# their own. Needs the vcan kernel module (sudo modprobe vcan), but not root, unless the
# system forbids unprivileged user namespaces; then run it as root.
#
# Usage: tools/test-vcan.sh [socketcan|socketcand|cli|isotp|j1939] [test arguments]
#
# The real socketcand is tested too, if it is in PATH or CANBUS_TEST_SOCKETCAND names it.
# ISO-TP is tested against the kernel's, with can-utils and the can-isotp module.
#
# J1939 too, with can-utils, Python and the can-j1939 module, but only if asked for: if such a
# test fails, the kernel may keep its interface until the next restart. Better use a virtual
# machine.
set -eu
cd "$(dirname "$0")/.."

# Built outside, where there is a network.
cargo test -p rust-can --no-run
cargo test -p rust-can-cli --test vcan --no-run
cargo test -p rust-can-isotp --test kernel --no-run
cargo test -p rust-can-j1939 --test kernel --no-run

library="-p rust-can --test socketcan --test socketcand"
cli="-p rust-can-cli --test vcan"
isotp="-p rust-can-isotp --test kernel"
j1939=
case "${1:-}" in
    socketcan | socketcand)
        library="-p rust-can --test $1"
        cli=
        isotp=
        shift
        ;;
    cli)
        library=
        isotp=
        shift
        ;;
    isotp)
        library=
        cli=
        shift
        ;;
    j1939)
        library=
        cli=
        isotp=
        j1939="-p rust-can-j1939 --test kernel"
        shift
        ;;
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
export library cli isotp j1939
exec $unshare sh -euc '
    ip link set lo up
    # shellcheck disable=SC2086 # several words each
    if [ -n "$library" ]; then cargo test --offline $library "$@"; fi
    # shellcheck disable=SC2086
    if [ -n "$cli" ]; then cargo test --offline $cli "$@"; fi
    # shellcheck disable=SC2086
    if [ -n "$isotp" ]; then cargo test --offline $isotp "$@"; fi
    # shellcheck disable=SC2086
    if [ -n "$j1939" ]; then cargo test --offline $j1939 "$@"; fi
' sh "$@"
