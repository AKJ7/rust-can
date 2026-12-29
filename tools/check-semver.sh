#!/usr/bin/env bash
# Compares the API of each crate with its last version on crates.io, and fails if something
# broke that the new version number doesn't allow. Needs cargo-semver-checks.
set -euo pipefail
cd "$(dirname "$0")/.."

# The command-line programs have no API.
crates=$(cargo metadata --no-deps --format-version 1 | python3 -c '
import json, sys
for package in json.load(sys.stdin)["packages"]:
    if package["publish"] is None and any("lib" in t["kind"] for t in package["targets"]):
        print(package["name"])')

known=()
for name in $crates; do
    status=$(curl -sS --retry 3 -o /dev/null -w '%{http_code}' -A release-script \
        "https://crates.io/api/v1/crates/$name")
    case $status in
        200) known+=(--package "$name") ;;
        404) echo "$name was never published" ;;
        *) echo "crates.io answered $status for $name" >&2; exit 1 ;;
    esac
done
cargo semver-checks "${known[@]}"
