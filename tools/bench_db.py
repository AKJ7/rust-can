#!/usr/bin/env python3
"""Compares how fast rust-can-db and cantools are, and prints the table in the README.

    bench_db.py [FILE]      needs cantools and cargo; takes some seconds

Decodes and encodes a message with five signals of crates/canbus-db/tests/data/vehicle.dbc, and
takes one signal out of 100,000 frames. FILE is the database whose opening is measured, if it
should be another. The table has the medians.
"""

import pathlib
import statistics
import subprocess
import sys
import time

import cantools

ROOT = pathlib.Path(__file__).resolve().parent.parent
VEHICLE = ROOT / "crates/canbus-db/tests/data/vehicle.dbc"
COUNT = 100_000
REPEATS = 5
TITLES = {
    "open": "Open a file",
    "decode": "Decode a frame with 5 signals",
    "encode": "Encode it",
    "signal": "One signal of many frames, per frame",
}

now = time.perf_counter_ns


def counted(i: int) -> bytes:
    i = i * 2_654_435_761 & 0xFFFF_FFFF
    return i.to_bytes(4, "little") + i.to_bytes(4, "big")


def open_file(path: pathlib.Path) -> cantools.database.Database:
    return cantools.database.load_file(path, encoding="utf-8", strict=False)


def python_half(path: pathlib.Path) -> tuple[dict[str, float], dict[str, str]]:
    results = {}
    checks = {}

    def measure(name: str, count: int, function) -> None:
        times = []
        for _ in range(REPEATS):
            start = now()
            result = function()
            times.append((now() - start) / count)
        results[name] = statistics.median(times)
        if isinstance(result, float):
            checks[name] = f"{result:.3f}"

    measure("open", 1, lambda: open_file(path))
    db = open_file(VEHICLE)
    frames = [counted(i) for i in range(COUNT)]

    def decode() -> float:
        total = 0.0
        for data in frames:
            total += sum(db.decode_message(256, data, decode_choices=False).values())
        return total

    def encode() -> None:
        for i in range(COUNT):
            values = {
                "EngineSpeed": float(i % 16_000),
                "Torque": 100.0,
                "Temperature": 20.0,
                "Gear": 1.0,
                "Load": 50.0,
            }
            db.encode_message("EngineData", values)

    def signal() -> float:
        # It has nothing for a single signal.
        message = db.get_message_by_name("EngineData")
        return sum([message.decode(data, decode_choices=False)["EngineSpeed"] for data in frames])

    measure("decode", COUNT, decode)
    measure("encode", COUNT, encode)
    measure("signal", COUNT, signal)
    return results, checks


def rust_half(path: pathlib.Path) -> tuple[dict[str, float], dict[str, str]]:
    results = {}
    checks = {}
    cargo = ["cargo", "run", "--quiet", "--release", "-p", "bench", "--"]
    commands = [["database", str(VEHICLE)]]
    if path != VEHICLE:
        commands.append(["open", str(path)])
    for command in commands:
        done = subprocess.run([*cargo, *command], cwd=ROOT, check=True, stdout=subprocess.PIPE, text=True)
        for line in done.stdout.splitlines():
            name, value = line.split("\t")
            if name.startswith("check "):
                checks[name.removeprefix("check ")] = value
            else:
                results[name] = float(value)
    return results, checks


def readable(nanoseconds: float) -> str:
    for unit, size in (("ms", 1e6), ("µs", 1e3)):
        if nanoseconds >= size:
            return f"{nanoseconds / size:.1f} {unit}"
    return f"{nanoseconds:.{0 if nanoseconds >= 100 else 1}f} ns"


def main() -> None:
    path = pathlib.Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else VEHICLE
    rust, rust_checks = rust_half(path)
    python, python_checks = python_half(path)
    for name, expected in python_checks.items():
        if abs(float(expected) - float(rust_checks[name])) > 1e-6 * abs(float(expected)):
            sys.exit(f"{name}: rust-can has the sum {rust_checks[name]}, and cantools {expected}")
    print("| | rust-can | cantools | |")
    print("| --- | --- | --- | --- |")
    for name, title in TITLES.items():
        ratio = python[name] / rust[name]
        print(f"| {title} | {readable(rust[name])} | {readable(python[name])} | {ratio:.0f}× |")


main()
