#!/usr/bin/env bash
# Publishes the crates that crates.io doesn't have in this version yet, in the order of their
# dependencies. Without --execute, it only does everything but the upload.
#
# Running it again after a failure goes on with those that are left. A published version can
# never be changed or removed.
set -euo pipefail
cd "$(dirname "$0")/.."

case "${1-}" in
    --execute) mode=() ;;
    "") mode=(--dry-run --allow-dirty) ;;
    *) echo "usage: $0 [--execute]" >&2; exit 2 ;;
esac

# The name and version of each crate that is meant for crates.io
crates=$(cargo metadata --no-deps --format-version 1 | python3 -c '
import json, sys
for package in json.load(sys.stdin)["packages"]:
    if package["publish"] is None:
        print(package["name"], package["version"])')

left=()
while read -r name version; do
    status=$(curl -sS --retry 3 -o /dev/null -w '%{http_code}' -A release-script \
        "https://crates.io/api/v1/crates/$name/$version")
    case $status in
        200) echo "$name $version is published already" ;;
        404) left+=(--package "$name") ;;
        *) echo "crates.io answered $status for $name" >&2; exit 1 ;;
    esac
done <<< "$crates"

if [ ${#left[@]} -eq 0 ]; then
    echo "nothing is left to publish"
    exit
fi
cargo publish --locked "${mode[@]}" "${left[@]}"
