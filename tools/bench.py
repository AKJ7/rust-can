#!/usr/bin/env python3
"""Compares how fast rust-can and python-can are, and prints the tables in the README.

    bench.py        needs python-can, asammdf and cargo; takes about a minute

- Frames: building one with eight bytes of data.
- Buses: sending 100 frames, then receiving them on another bus in the same thread; and how
  long a frame takes to another process and back.
- Log files: python-can writes a file in each format, both read it, and rust-can writes the
  same messages. Everybody's files are checked, by count and checksum.
- Batches: rust-can reads the same files into columns.

SocketCAN is measured on a vcan interface in a network namespace of its own, as in
test-vcan.sh. Without Linux, the vcan module or the right to do that, it is left out.
The tables have the medians. Leave the computer alone meanwhile.
"""

import argparse
import os
import pathlib
import platform
import random
import statistics
import subprocess
import sys
import tempfile
import time

import can

ROOT = pathlib.Path(__file__).resolve().parent.parent
FORMATS = {
    "blf": "BLF",
    "mf4": "MF4",
    "asc": "ASC",
    "log": "candump",
    "trc": "TRC",
    "csv": "CSV",
    "db": "SQLite",
}
BUSES = {
    "frame": "Build a frame",
    "virtual send": "`virtual`: send",
    "virtual receive": "`virtual`: receive",
    "socketcan send": "`socketcan`: send",
    "socketcan receive": "`socketcan`: receive",
    "round trip": "`socketcan`: to another process and back",
}
# python-can's SQLite writer saves this many at a time.
SQLITE_BATCH = can.io.sqlite.SqliteWriter.MAX_BUFFER_SIZE_BEFORE_WRITES + 1
MESSAGES = 200 * SQLITE_BATCH
REPEATS = 5
FILE_REPEATS = 3
BATCH = 100
WARM_UP = 1000
VCAN = "socketcan:vcan0"

now = time.perf_counter_ns


# The Python half, with the commands of tools/bench/src/main.rs.


def report(name: str, results: list[float]) -> None:
    print(f"{name}\t{statistics.median(results)}", flush=True)


def frame(i: int) -> can.Message:
    data = (*i.to_bytes(4, "little"), 5, 6, 7, 8)
    return can.Message(arbitration_id=i & 0x7FF, is_extended_id=False, data=data)


def open_bus(bus: str) -> can.BusABC:
    interface, channel = bus.split(":")
    return can.Bus(interface=interface, channel=channel)


def build_frames() -> None:
    count = 300_000
    results = []
    for _ in range(REPEATS):
        start = now()
        for i in range(count):
            frame(i)
        results.append((now() - start) / count)
    report("frame", results)


def send_and_receive(name: str, bus: str) -> None:
    rounds = 300
    frames = [frame(i) for i in range(BATCH)]
    sent, received = [], []
    with open_bus(bus) as sender, open_bus(bus) as receiver:
        for _ in range(REPEATS):
            sending = receiving = 0
            for _ in range(rounds):
                start = now()
                for msg in frames:
                    sender.send(msg)
                sending += now() - start
                start = now()
                for _ in frames:
                    if receiver.recv(1) is None:
                        sys.exit("a frame was lost")
                receiving += now() - start
            sent.append(sending / rounds / BATCH)
            received.append(receiving / rounds / BATCH)
    report(f"{name} send", sent)
    report(f"{name} receive", received)


def echo(bus: str) -> None:
    with open_bus(bus) as opened:
        print("ready", flush=True)
        while True:
            if msg := opened.recv():
                opened.send(msg)


def round_trip(bus: str) -> None:
    results = []
    with open_bus(bus) as opened:
        for i in range(WARM_UP + 20_000):
            msg = frame(i)
            start = now()
            opened.send(msg)
            answer = opened.recv(1)
            elapsed = now() - start
            if answer is None or answer.data != msg.data:
                sys.exit("no answer, or a wrong one")
            if i >= WARM_UP:
                results.append(elapsed)
    report("round trip", results)


def traffic() -> list[can.Message]:
    """What a car has: some hundred identifiers whose data changes a little each time."""
    randomness = random.Random(1)
    data = {i: bytearray(randomness.randbytes(8)) for i in range(0x100, 0x500, 5)}
    identifiers = list(data)
    messages = []
    for n in range(MESSAGES):
        identifier = randomness.choice(identifiers)
        data[identifier][randomness.randrange(8)] = randomness.randrange(256)
        messages.append(
            can.Message(
                timestamp=1.7e9 + n * 0.0003,
                arbitration_id=identifier,
                is_extended_id=False,
                data=bytes(data[identifier]),
                channel="can0",
            )
        )
    return messages


def checksum(messages) -> str:
    sums = [msg.arbitration_id + sum(msg.data) for msg in messages]
    return f"{len(sums)} {sum(sums)}"


def write(path: pathlib.Path, messages: list[can.Message]) -> float:
    path.unlink(missing_ok=True)
    start = now()
    writer = can.Logger(path)
    for msg in messages:
        writer(msg)
    if path.suffix == ".db":
        # Its stop() loses messages that its thread hasn't got to.
        while writer.num_frames < len(messages):
            time.sleep(0.001)
        elapsed = now() - start
        writer.stop()
    else:
        writer.stop()
        elapsed = now() - start
    return elapsed / len(messages)


def files(directory: str, *extensions: str) -> None:
    messages = traffic()
    print(f"expected\t{checksum(messages)}")
    for extension in extensions:
        path = pathlib.Path(directory, f"python.{extension}")
        report(
            f"write {extension}", [write(path, messages) for _ in range(FILE_REPEATS)]
        )
        results = []
        for _ in range(FILE_REPEATS):
            start = now()
            with can.LogReader(path) as reader:
                for _ in reader:
                    pass
            results.append((now() - start) / len(messages))
        report(f"read {extension}", results)
        check(directory, "python", extension)


def check(directory: str, writer: str, extension: str) -> None:
    with can.LogReader(pathlib.Path(directory, f"{writer}.{extension}")) as reader:
        print(f"check {extension}\t{checksum(reader)}", flush=True)


# Running both halves.


def fast_cpus() -> list[int]:
    """The CPUs with the highest clock rate, as some computers have slower ones too."""
    if not hasattr(os, "sched_getaffinity"):
        return []

    def rate(cpu: int) -> int:
        path = f"/sys/devices/system/cpu/cpu{cpu}/cpufreq/cpuinfo_max_freq"
        try:
            return int(pathlib.Path(path).read_text())
        except (OSError, ValueError):
            return 0

    rates = {cpu: rate(cpu) for cpu in sorted(os.sched_getaffinity(0))}
    return [cpu for cpu in rates if rates[cpu] == max(rates.values())]


def on_cpus(cpus: list[int], command: list[str]) -> list[str]:
    return ["taskset", "-c", ",".join(map(str, cpus)), *command] if cpus else command


def run(command: list[str], cpus: list[int]) -> dict[str, str]:
    done = subprocess.run(
        on_cpus(cpus, command), check=True, stdout=subprocess.PIPE, text=True
    )
    return dict(line.split("\t") for line in done.stdout.splitlines())


def measure_socketcan(half: list[str], cpus: list[int]) -> dict[str, str]:
    results = run([*half, "bus", "socketcan", VCAN], cpus[:1])
    command = on_cpus(cpus[1:2], [*half, "echo", VCAN])
    with subprocess.Popen(command, stdout=subprocess.PIPE, text=True) as other:
        try:
            other.stdout.readline()
            return results | run([*half, "round-trip", VCAN], cpus[:1])
        finally:
            other.kill()


def in_namespace(half: list[str]) -> list[str]:
    """The command that measures SocketCAN in a network namespace."""
    unshare = ["unshare", "--net"]
    if os.getuid() != 0:
        unshare.append("--map-root-user")
    script = 'ip link add vcan0 type vcan && ip link set vcan0 mtu 72 up && exec "$@"'
    return [
        *unshare,
        *("sh", "-c", script, "sh"),
        *(sys.executable, __file__, "socketcan", *half),
    ]


def table(title: str, names: dict[str, str], prefix: str, results: dict) -> str:
    def time_of(nanoseconds: float) -> str:
        if nanoseconds < 10:
            return f"{nanoseconds:.1f} ns"
        if nanoseconds < 1000:
            return f"{nanoseconds:.0f} ns"
        return f"{nanoseconds / 1000:.1f} µs"

    lines = [f"| {title} | rust-can | python-can | |", "| --- | --- | --- | --- |"]
    for name, label in names.items():
        try:
            rust, python = (float(results[h][prefix + name]) for h in ("rust", "python"))
        except KeyError:
            continue
        ratio = python / rust
        times = f"{ratio:.0f}" if ratio >= 10 else f"{ratio:.1f}"
        lines.append(f"| {label} | {time_of(rust)} | {time_of(python)} | {times}× |")
    return "\n".join(lines)


def main() -> None:
    argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    ).parse_args()
    build = ["cargo", "build", "--quiet", "--locked", "--release", "-p", "bench"]
    subprocess.run(build, cwd=ROOT, check=True)
    target = pathlib.Path(os.environ.get("CARGO_TARGET_DIR", "target"))
    program = ROOT / target / "release" / ("bench.exe" if os.name == "nt" else "bench")
    halves = {"python": [sys.executable, __file__], "rust": [str(program)]}
    cpus = fast_cpus()
    results = {}

    with tempfile.TemporaryDirectory() as directory:
        # Python first, as it writes the files that both read.
        for name, half in halves.items():
            print(f"Measuring {name}-can …", file=sys.stderr)
            results[name] = run([*half, "frame"], cpus[:1])
            results[name] |= run([*half, "bus", "virtual", "virtual:bench"], cpus[:1])
            if sys.platform == "linux":
                try:
                    results[name] |= run(in_namespace(half), [])
                except (OSError, subprocess.CalledProcessError) as e:
                    print(f"SocketCAN is left out: {e}", file=sys.stderr)
            results[name] |= run([*half, "files", directory, *FORMATS], cpus)
        batches = run([*halves["rust"], "batches", directory, *FORMATS], cpus)

        expected = results["python"]["expected"]
        for extension in FORMATS:
            command = [*halves["python"], "check", directory, "rust", extension]
            found = {
                "python-can, reading its own file": results["python"],
                "rust-can, reading python-can's file": results["rust"],
                "python-can, reading rust-can's file": run(command, []),
            }
            for who, result in found.items():
                if (got := result[f"check {extension}"]) != expected:
                    sys.exit(f"{extension}: {who}, got {got}, not {expected}")

    print(f"python-can {can.__version__}, Python {platform.python_version()}\n")
    print(table("Time per frame", BUSES, "", results), end="\n\n")
    print(table("Read, per message", FORMATS, "read ", results), end="\n\n")
    print(table("Write, per message", FORMATS, "write ", results), end="\n\n")
    print("| Read in batches of columns | Messages per second |\n| --- | --- |")
    for extension, label in FORMATS.items():
        rate = 1e3 / float(batches[f"read batches {extension}"])
        print(f"| {label} | {rate:.1f} million |")


COMMANDS = {
    "frame": build_frames,
    "bus": send_and_receive,
    "echo": echo,
    "round-trip": round_trip,
    "files": files,
    "check": check,
}

if __name__ == "__main__":
    if sys.argv[1:2] == ["socketcan"]:
        for key, value in measure_socketcan(sys.argv[2:], fast_cpus()).items():
            print(f"{key}\t{value}")
    elif sys.argv[1:] and sys.argv[1] in COMMANDS:
        COMMANDS[sys.argv[1]](*sys.argv[2:])
    else:
        main()
