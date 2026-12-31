#!/usr/bin/env python3
"""Makes the README's table of how well each backend is tested, from test logs.

    backend_status.py LOGS                  print the table
    backend_status.py LOGS --write README.md
    backend_status.py LOGS --check README.md  fail if the README says otherwise
    backend_status.py --check-reports       fail if a report is malformed

LOGS is a directory of `cargo test` outputs named BACKEND.LEVEL.log. The level is `real`
for the thing itself (adapters on the hardware rig; the virtual bus, which has no
hardware; UDP multicast) or `simulated` for a stand-in (a simulated library, a vcan interface). A
backend without a passing log is experimental.

A report of `can hwtest` in docs/hardware-reports makes a backend "tested on" the adapters in it,
if it passed. Of several about the same adapter, the latest counts.
"""

import argparse
import json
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
    "kvaser_mac": "macOS",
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
REPORTS = pathlib.Path(__file__).resolve().parent.parent / "docs" / "hardware-reports"
FORMAT = 1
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


def read_report(path: pathlib.Path) -> dict:
    """A report of `can hwtest`. Raises ValueError if it isn't one that can be used."""
    report = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(report, dict) or report.get("format") != FORMAT:
        raise ValueError(f"its format is not {FORMAT}")
    if not re.fullmatch(r"\d{4}-\d\d-\d\d", str(report.get("date"))):
        raise ValueError("it has no date")
    adapters, results = report.get("adapters"), report.get("results")
    if not isinstance(adapters, list) or len(adapters) != 2 or not results:
        raise ValueError("it needs two adapters and results")
    for adapter in adapters:
        if adapter.get("interface") not in BACKENDS:
            raise ValueError(f"there is no interface {adapter.get('interface')}")
    failed = [r["check"] for r in results if r["result"] == "failed"]
    if report.get("passed") and failed:
        raise ValueError(f"it says that it passed, but not {', '.join(failed)}")
    return report


def devices(reports: pathlib.Path) -> dict[str, list[str]]:
    """The adapters that passed, by interface."""
    latest = {}
    found = [read_report(path) for path in sorted(reports.glob("*.json"))]
    for report in sorted(found, key=lambda report: report["date"]):
        for adapter in report["adapters"]:
            # The interface has to do for those that don't tell, but not for virtual ones.
            if name := adapter.get("device") or adapter.get("driver"):
                latest[adapter["interface"], name] = report["passed"]
    tested = {}
    for (interface, name), passes in sorted(latest.items()):
        if passes:
            tested.setdefault(interface, []).append(name.replace("|", "\\|"))
    return tested


def table(logs: pathlib.Path, reports: pathlib.Path = REPORTS) -> str:
    tested = devices(reports)
    lines = ["| Interface | Works on | Status |", "| --- | --- | --- |"]
    for name, systems in BACKENDS.items():
        if passed(logs / f"{name}.real.log"):
            status = "stable"
        elif name in tested:
            status = f"tested on {', '.join(tested[name])}"
        elif passed(logs / f"{name}.simulated.log"):
            status = "simulated"
        else:
            status = "experimental"
        lines.append(f"| `{name}` | {systems} | {status} |")
    return "\n".join(lines) + "\n"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("logs", type=pathlib.Path, nargs="?")
    action = parser.add_mutually_exclusive_group()
    action.add_argument("--check", type=pathlib.Path, metavar="FILE")
    action.add_argument("--write", type=pathlib.Path, metavar="FILE")
    action.add_argument("--check-reports", action="store_true")
    args = parser.parse_args()
    if args.check_reports:
        for path in sorted(REPORTS.glob("*.json")):
            try:
                read_report(path)
            except (ValueError, KeyError, TypeError, AttributeError) as e:
                sys.exit(f"{path}: {e}")
        return 0
    if args.logs is None:
        parser.error("LOGS is missing")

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
