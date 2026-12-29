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

# Every backend of the registry, with what its tests run on.
BACKENDS = {
    "virtual": ("Every system", "itself"),
    "socketcan": ("Linux", "the kernel's `vcan` interfaces"),
    "socketcand": ("Every system", "socketcand 0.6.1 on `vcan`"),
    "pcan": ("Windows, Linux, macOS", "a simulated PCAN-Basic"),
    "kvaser": ("Windows, Linux", "a simulated CANlib"),
    "vector": ("Windows", "a simulated XL Driver Library"),
    "tosun": ("Windows, Linux", "a simulated libTSCAN"),
    "zlg": ("Windows", "a simulated zlgcan"),
    "toomoss": ("Windows, Linux, macOS", "a simulated USB2XXX library"),
    "ixxat": ("Windows", "a simulated VCI"),
    "etas": ("Windows", "a simulated BOA"),
    "nixnet": ("Windows, Linux", "a simulated NI-XNET"),
    "nican": ("Windows, 32-bit", "a simulated NI-CAN"),
    "neovi": ("Windows, Linux, macOS", "a simulated icsneo40"),
    "systec": ("Windows", "a simulated USB-CAN library"),
    "iscan": ("Windows", "a simulated isCAN library"),
    "neousys": ("Windows, Linux", "a simulated WDT_DIO"),
    "usb2can": ("Windows, 32-bit", "a simulated CANAL library"),
    "j2534": ("Windows", "a simulated J2534 driver"),
    "rp1210": ("Windows", "a simulated RP1210 driver"),
    "plin": ("Windows", "a simulated PLIN-API"),
    "kvaser_lin": ("Windows, Linux", "a simulated LINlib"),
    "vector_lin": ("Windows", "a simulated XL Driver Library"),
    "tosun_lin": ("Windows, Linux", "a simulated libTSCAN"),
    "slcan": ("Every system", "a simulated adapter"),
    "serial": ("Every system", "a simulated adapter"),
    "robotell": ("Every system", "a simulated adapter"),
    "seeedstudio": ("Every system", "a simulated adapter"),
    "usbcan_analyzer": ("Every system", "a simulated adapter"),
    "gvret": ("Every system", "a simulated adapter"),
    "gs_usb": ("Windows, Linux, macOS", "a simulated adapter"),
    "cantact": ("Windows, Linux, macOS", "a simulated adapter"),
    "canalystii": ("Windows, Linux, macOS", "a simulated adapter"),
    "panda": ("Windows, Linux, macOS", "a simulated panda"),
    "udp_multicast": ("Every system", "itself, but not on macOS"),
    "canexplorer_remote": ("Every system", "a simulated server"),
    "panda_udp": ("Every system", "a simulated panda, receiving only"),
    "elm327": ("Every system", "a simulated adapter"),
    "elm327_vpw": ("Every system", "a simulated adapter"),
    "elm327_kline": ("Every system", "a simulated adapter"),
    "kline_raw": ("Windows, Linux, macOS", "simulated control units"),
    "j1708": ("Every system", "a simulated bus"),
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
    lines = ["| Interface | Works on | Status | Tested against |", "| --- | --- | --- | --- |"]
    for name, (systems, against) in BACKENDS.items():
        if passed(logs / f"{name}.real.log"):
            status = "stable"
        elif passed(logs / f"{name}.simulated.log"):
            status = "simulated"
        else:
            status, against = "experimental", "–"
        lines.append(f"| `{name}` | {systems} | {status} | {against} |")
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
