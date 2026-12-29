#!/usr/bin/env python3
"""Makes the README's table of how well each backend is tested, from test logs.

    backend_status.py LOGS                  print the table
    backend_status.py LOGS --write README.md
    backend_status.py LOGS --check README.md  fail if the README says otherwise

LOGS is a directory of `cargo test` outputs named BACKEND.LEVEL.log. The level is `real`
for the thing itself (adapters on the hardware rig; the virtual bus, which has no
hardware; UDP multicast) or `simulated` for a stand-in (a simulated library, a vcan interface). A
backend without a passing log is experimental.
"""

import argparse
import pathlib
import re
import sys

# Every backend of the registry, with the systems it works on.
BACKENDS = {
    "virtual": "Every system",
    "socketcan": "Linux",
    "socketcand": "Every system",
    "pcan": "Windows, Linux, macOS",
    "kvaser": "Windows, Linux",
    "vector": "Windows",
    "tosun": "Windows, Linux",
    "zlg": "Windows",
    "toomoss": "Windows, Linux, macOS",
    "ixxat": "Windows",
    "etas": "Windows",
    "nixnet": "Windows, Linux",
    "nican": "Windows, 32-bit",
    "neovi": "Windows, Linux, macOS",
    "systec": "Windows",
    "iscan": "Windows",
    "neousys": "Windows, Linux",
    "usb2can": "Windows, 32-bit",
    "j2534": "Windows",
    "rp1210": "Windows",
    "plin": "Windows",
    "kvaser_lin": "Windows, Linux",
    "vector_lin": "Windows",
    "tosun_lin": "Windows, Linux",
    "slcan": "Every system",
    "serial": "Every system",
    "robotell": "Every system",
    "seeedstudio": "Every system",
    "usbcan_analyzer": "Every system",
    "gvret": "Every system",
    "gs_usb": "Windows, Linux, macOS",
    "cantact": "Windows, Linux, macOS",
    "canalystii": "Windows, Linux, macOS",
    "panda": "Windows, Linux, macOS",
    "udp_multicast": "Every system",
    "canexplorer_remote": "Every system",
    "panda_udp": "Every system",
    "elm327": "Every system",
    "elm327_vpw": "Every system",
    "elm327_kline": "Every system",
    "kline_raw": "Windows, Linux, macOS",
    "j1708": "Every system",
}
# These can't run the whole conformance suite: one doesn't send, some aren't CAN, and an ELM327
# misses what others send while it sends. Their own tests have to do.
OWN_TESTS = {"panda_udp", "elm327", "elm327_vpw", "elm327_kline", "kline_raw", "j1708"}
START, END = "<!-- backend status: start -->\n", "<!-- backend status: end -->"


def passed(log: pathlib.Path) -> bool:
    """Whether the conformance suite ran, if it can, and nothing failed."""
    if not log.exists():
        return False
    text = log.read_text(encoding="utf-8", errors="replace")
    text = re.sub(r"\x1b\[[0-9;]*m", "", text)
    results = re.findall(r"^test result: (\w+)", text, re.MULTILINE)
    suite = r"\S+" if log.name.split(".")[0] in OWN_TESTS else r"(\S+::)?(lin_)?conformance::\S+"
    ran = re.search(rf"^test {suite} \.\.\. ok$", text, re.MULTILINE)
    return bool(ran) and bool(results) and all(r == "ok" for r in results)


def table(logs: pathlib.Path) -> str:
    lines = ["| Interface | Works on | Status |", "| --- | --- | --- |"]
    for name, systems in BACKENDS.items():
        if passed(logs / f"{name}.real.log"):
            status = "stable"
        elif passed(logs / f"{name}.simulated.log"):
            status = "simulated"
        else:
            status = "experimental"
        lines.append(f"| `{name}` | {systems} | {status} |")
    return "\n".join(lines) + "\n"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("logs", type=pathlib.Path)
    action = parser.add_mutually_exclusive_group()
    action.add_argument("--check", type=pathlib.Path, metavar="FILE")
    action.add_argument("--write", type=pathlib.Path, metavar="FILE")
    args = parser.parse_args()

    new = table(args.logs)
    path = args.check or args.write
    if path is None:
        print(new, end="")
        return 0
    text = path.read_text(encoding="utf-8")
    before, start, rest = text.partition(START)
    old, end, after = rest.partition(END)
    if not start or not end:
        sys.exit(f"{path} has no status markers")
    if args.write:
        path.write_text(before + start + new + end + after, encoding="utf-8")
    elif old != new:
        print(f"{path} is out of date. The tests say:\n\n{new}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
