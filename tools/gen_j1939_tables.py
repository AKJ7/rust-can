#!/usr/bin/env python3
"""Makes the tables of parameter group names in crates/canbus-j1939/data.

    gen_j1939_tables.py nmea2000 canboat.json
    gen_j1939_tables.py rvc rvc-spec.yml        needs PyYAML

canboat.json is docs/canboat.json of github.com/canboat/canboat (Apache-2.0).

rvc-spec.yml is etc/rvc/rvc-spec.yml of github.com/linuxkidd/rvc-monitor-py, at commit
cf9d37fb3ef7d1d602e0673d9e8875c70ae30269 or before. Those are under Apache-2.0. Later ones are
under AGPL-3.0, which this project can't use, so the script refuses them.
"""

import collections
import json
import os
import pathlib
import sys

DATA = pathlib.Path(__file__).resolve().parent.parent / "crates/canbus-j1939/data"
# Several messages of the standard share these numbers, and their names have no good common start.
NAMES = {126208: "NMEA Group Function", 129808: "DSC Call Information"}


def is_proprietary(pgn: int) -> bool:
    """Every manufacturer has its own messages with these, so a name would mislead."""
    return pgn in (0xEF00, 0x1EF00) or 0xFF00 <= pgn <= 0xFFFF or 0x1FF00 <= pgn <= 0x1FFFF


def nmea2000(path: pathlib.Path) -> list[str]:
    spec = json.loads(path.read_text(encoding="utf-8"))
    if not spec["License"].startswith("Apache License Version 2.0"):
        sys.exit(f"{path} is under another license: {spec['License']}")
    groups = collections.defaultdict(list)
    for entry in spec["PGNs"]:
        if not entry.get("Fallback") and not is_proprietary(entry["PGN"]):
            groups[entry["PGN"]].append(entry)
    rows = []
    for pgn, entries in sorted(groups.items()):
        kinds = {entry["Type"] for entry in entries}
        if len(kinds) != 1:
            sys.exit(f"{pgn} has several types: {kinds}")
        names = sorted({entry["Description"] for entry in entries})
        name = NAMES.get(pgn) or os.path.commonprefix(names).rstrip(" -:")
        if not name:
            sys.exit(f"{pgn} needs a name in this script: {names}")
        fast = "true" if kinds == {"Fast"} else "false"
        rows.append(f"    (0x{pgn:05X}, {json.dumps(name, ensure_ascii=False)}, {fast}),")
    return rows


def rvc(path: pathlib.Path) -> list[str]:
    import yaml

    text = path.read_text(encoding="utf-8")
    head = text.split("---")[0]
    if "Apache License, Version 2.0" not in head or "AGPL" in head:
        sys.exit(f"{path} is not under Apache-2.0. Take the commit that this script names.")
    rows = {}
    for key, entry in yaml.load(text, Loader=yaml.BaseLoader).items():
        # Those with Z only hold what others share.
        if not isinstance(entry, dict) or key.startswith("Z"):
            continue
        pgn = int(key.replace("XX", "00"), 16)  # XX is a destination
        # A few have a destination in their number, which is no part of a parameter group number.
        if pgn >> 8 & 0xFF < 0xF0 and pgn & 0xFF:
            print(f"left out: {key} {entry['name']}")
        elif not is_proprietary(pgn) or pgn >= 0x1FF00:  # RV-C uses these for itself
            rows[pgn] = f"    (0x{pgn:05X}, {json.dumps(entry['name'])}),"
    return [row for _, row in sorted(rows.items())]


def main() -> None:
    tables = {"nmea2000": nmea2000, "rvc": rvc}
    if len(sys.argv) != 3 or sys.argv[1] not in tables:
        sys.exit(__doc__)
    rows = tables[sys.argv[1]](pathlib.Path(sys.argv[2]))
    DATA.mkdir(exist_ok=True)
    out = DATA / f"{sys.argv[1]}.in"
    head = "// Made by tools/gen_j1939_tables.py. NOTICE says where the names are from."
    out.write_text("\n".join([head, "&[", *rows, "]", ""]), encoding="utf-8")
    print(f"{len(rows)} names in {out}")


if __name__ == "__main__":
    main()
