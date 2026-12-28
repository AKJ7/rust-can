#!/usr/bin/env python3
"""Compares how fast rust-can-io and python-can read BLF files.

    bench_blf.py [--megabytes N]      needs python-can and cargo

Makes a file of about this size, with the kind of traffic that a car has: some hundred
identifiers whose data changes a little each time. python-can only reads the start of it,
which is enough to tell its speed.
"""

import argparse
import itertools
import pathlib
import random
import subprocess
import tempfile
import time

import can


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--megabytes", type=int, default=1000)
    size = parser.parse_args().megabytes * 1_000_000
    root = pathlib.Path(__file__).parent.parent
    cargo = ["cargo", "run", "--quiet", "--release", "-p", "rust-can-io"]
    subprocess.run([*cargo[:1], "build", *cargo[2:], "--examples"], cwd=root, check=True)

    with tempfile.TemporaryDirectory() as directory:
        path = pathlib.Path(directory) / "bench.blf"
        randomness = random.Random(1)
        data = {i: bytearray(randomness.randbytes(8)) for i in range(0x100, 0x500, 5)}
        with can.BLFWriter(path) as writer:
            identifiers = list(data)
            for n in range(100_000):
                identifier = randomness.choice(identifiers)
                payload = data[identifier]
                payload[randomness.randrange(8)] = randomness.randrange(256)
                writer(
                    can.Message(
                        timestamp=1.7e9 + n * 0.0003,
                        arbitration_id=identifier,
                        is_extended_id=False,
                        data=payload,
                        channel=0,
                    )
                )
        # The same containers again and again.
        content = path.read_bytes()
        header, containers = content[:144], content[144:]
        with path.open("wb") as file:
            file.write(header)
            for _ in range(max(1, size // len(containers))):
                file.write(containers)

        start = time.perf_counter()
        with can.LogReader(path) as reader:
            count = sum(1 for _ in itertools.islice(reader, 2_000_000))
        rate = count / (time.perf_counter() - start)
        print(f"python-can {can.__version__}: {rate / 1e6:.2f} million messages/s")
        for _ in range(3):
            command = [*cargo, "--example", "count", "--", path]
            subprocess.run(command, cwd=root, check=True)


if __name__ == "__main__":
    main()
