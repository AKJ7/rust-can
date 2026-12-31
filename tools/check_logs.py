#!/usr/bin/env python3
"""Checks that rust-can-io and python-can read each other's log files.

    check_logs.py check                 needs python-can, asammdf, scapy and cargo
    check_logs.py generate DIRECTORY    write the files crates/canbus-io/tests/data has

`check` lets python-can write a file in each format, converts it with rust-can-io to
candump's format, which holds everything, and compares what python-can reads there with
what it wrote. Then the other way around. For pcap and pcapng, scapy takes its place, and
asammdf reads LIN frames in MF4 files.
"""

import argparse
import json
import pathlib
import struct
import subprocess
import sys
import tempfile

import can

# At a whole millisecond, as python-can's ASC files cut off the rest.
START = 1_700_000_000.125
EXTENSIONS = ("asc", "blf", "log", "csv", "trc", "mf4", "db")
# They have no CAN FD, and python-can fills no frames up.
PLAIN = ("csv", "db")


def messages() -> list[can.Message]:
    """One of each kind, a quarter of a millisecond apart."""

    def message(arbitration_id: int, data: bytes = b"", **kwargs) -> can.Message:
        kwargs = {"is_extended_id": False, "channel": "can0"} | kwargs
        return can.Message(
            arbitration_id=arbitration_id, data=data, check=True, **kwargs
        )

    result = [
        message(0x123, b"\xde\xad\xbe\xef"),
        message(0x7FF, bytes(range(8)), is_rx=False, channel="can1"),
        message(0x5, b""),
        message(0x5, b"\x01", is_extended_id=True),
        message(0x1FFFFFFF, b"Abc123", is_extended_id=True),
        message(0x321, is_remote_frame=True, dlc=0),
        message(0x111, bytes(64), is_fd=True, bitrate_switch=True),
        message(
            0x12345678,
            bytes(range(12)),
            is_extended_id=True,
            is_fd=True,
            bitrate_switch=True,
            error_state_indicator=True,
        ),
        message(0x222, b"\x01\x02\x03", is_fd=True),
        can.Message(is_error_frame=True, channel="can0"),
        message(0x124, b"\x0a"),
    ]
    for i, msg in enumerate(result):
        msg.timestamp = START + i * 0.00025
    return result


def python_writes(msg: can.Message, extension: str) -> bool:
    return extension != "trc" or not (
        msg.is_fd or msg.is_error_frame or msg.is_remote_frame
    )


def rust_writes(msg: can.Message, extension: str) -> bool:
    return extension != "trc" or not msg.is_error_frame


def describe(msg: can.Message, extension: str) -> tuple:
    """What a file of this format says about a message."""
    time = round((msg.timestamp - START) * 1e6)
    if msg.is_error_frame:
        return (time, "error")
    result = (
        time,
        msg.arbitration_id,
        msg.is_extended_id,
        msg.is_remote_frame,
        bytes(msg.data),
    )
    if extension in PLAIN:
        return result
    channel = msg.channel
    if isinstance(channel, str):
        channel = int(channel.removeprefix("can"))
    return (
        *result,
        channel,
        msg.is_rx,
        msg.is_fd,
        msg.bitrate_switch,
        msg.error_state_indicator,
    )


def write(path: pathlib.Path) -> None:
    extension = path.suffix[1:]
    writer = {
        "asc": can.ASCWriter,
        "blf": can.BLFWriter,
        "log": can.CanutilsLogWriter,
        "csv": can.CSVWriter,
        "trc": can.TRCWriter,
        "mf4": can.MF4Writer,
        "db": can.SqliteWriter,
    }[extension](path)
    with writer:
        for msg in messages():
            if python_writes(msg, extension):
                writer(msg)


def read(path: pathlib.Path) -> list[can.Message]:
    options = {"relative_timestamp": False} if path.suffix == ".asc" else {}
    with can.LogReader(path, **options) as reader:
        result = list(reader)
    if path.suffix == ".trc":
        # It keeps the numbers of the file here, which count from 1, but not in ASC files.
        for msg in result:
            msg.channel -= 1
            # It has the types FE and BI the other way around than PEAK's description.
            if msg.error_state_indicator:
                msg.bitrate_switch = not msg.bitrate_switch
    return result


def compare(what: str, got: list[tuple], wanted: list[tuple]) -> bool:
    if got == wanted:
        print(f"ok      {what}: {len(got)} messages")
        return True
    print(f"FAILED  {what}: {len(got)} messages, not {len(wanted)}")
    for g, w in zip(got, wanted):
        if g != w:
            print(f"  got    {g}\n  wanted {w}")
    return False


def check_captures(convert: pathlib.Path, directory: pathlib.Path) -> bool:
    """pcap and pcapng files against scapy."""
    from scapy.layers.can import CAN, CANFD
    from scapy.utils import PcapNgWriter, PcapWriter, rdpcap

    def packet(msg: can.Message) -> CAN:
        flags = msg.is_extended_id * 4 + msg.is_remote_frame * 2 + msg.is_error_frame
        if msg.is_fd:
            fd = 4 + msg.error_state_indicator * 2 + msg.bitrate_switch
            result = CANFD(flags=flags, identifier=msg.arbitration_id, fd_flags=fd, data=bytes(msg.data))
        else:
            data = bytes(msg.dlc) if msg.is_remote_frame else bytes(msg.data)
            result = CAN(flags=flags, identifier=msg.arbitration_id, length=msg.dlc, data=data)
        result.time = msg.timestamp
        return result

    def fields(packet: CAN) -> tuple:
        # Without the padding, which scapy leaves in the data.
        data = bytes(packet.data)[: packet.length]
        fd = getattr(packet, "fd_flags", None)
        time = round((float(packet.time) - START) * 1e6)
        return (time, int(packet.flags), packet.identifier, int(fd) if fd else 0, data)

    ok = True
    source = [msg for msg in messages() if not msg.is_error_frame]
    log = directory / "capture.log"
    with can.CanutilsLogWriter(log) as writer:
        for msg in source:
            writer(msg)
    wanted = [fields(packet(msg)) for msg in source]
    for extension, writer in (("pcap", PcapWriter), ("pcapng", PcapNgWriter)):
        ours = directory / f"capture.{extension}"
        subprocess.run([convert, log, ours], check=True, stdout=sys.stderr)
        got = [fields(p) for p in rdpcap(str(ours))]
        ok &= compare(f"{extension} from rust-can-io, in scapy", got, wanted)

        theirs = directory / f"scapy.{extension}"
        writer = writer(str(theirs))
        for msg in source:
            writer.write(packet(msg))
        writer.close()
        back = directory / f"scapy-{extension}.log"
        subprocess.run([convert, theirs, back], check=True, stdout=sys.stderr)
        got = [fields(packet(msg)) for msg in read(back)]
        ok &= compare(f"{extension} from scapy", got, wanted)
    return ok


def check_lin(convert: pathlib.Path, directory: pathlib.Path) -> bool:
    """LIN frames in MF4 files against asammdf."""
    from asammdf import MDF

    # The link type for LIN: version, length and checksum type, PID, checksum, errors, data.
    frames = [(0x10, bytes([1, 2])), (0x2D, bytes(range(8))), (0x01, b"\xff")]
    source = directory / "lin.pcap"
    file = struct.pack("<IHHiIII", 0xA1B2C3D4, 2, 4, 0, 0, 0xFFFF, 212)
    for i, (frame_id, data) in enumerate(frames):
        bit = [frame_id >> n & 1 for n in range(6)]
        parity = (bit[0] ^ bit[1] ^ bit[2] ^ bit[4]) | (1 ^ bit[1] ^ bit[3] ^ bit[4] ^ bit[5]) << 1
        pid = frame_id | parity << 6
        total = pid
        for byte in data:
            total += byte
            total -= 255 * (total > 255)
        size = 8 if len(data) > 4 else 4
        head = bytes([1, 0, 0, 0, len(data) << 4 | 2, pid, 255 - total, 0])
        packet = head + data.ljust(size, b"\0")
        file += struct.pack("<IIII", 1_700_000_000 + i, 0, len(packet), len(packet)) + packet
    source.write_bytes(file)
    ours = directory / "lin.mf4"
    subprocess.run([convert, source, ours], check=True, stdout=sys.stderr)
    with MDF(ours) as file:
        group = next(
            i
            for i, group in enumerate(file.groups)
            if any(channel.name == "LIN_Frame" for channel in group.channels)
        )
        get = lambda name: file.get(f"LIN_Frame.{name}", group=group)  # noqa: E731
        ids, sizes, data = get("ID"), get("ReceivedDataByteCount"), get("DataBytes")
        got = [
            (round(time), int(i), bytes(row)[: int(size)])
            for time, i, size, row in zip(ids.timestamps, ids.samples, sizes.samples, data.samples)
        ]
    wanted = [(i, frame_id, data) for i, (frame_id, data) in enumerate(frames)]
    return compare("LIN in mf4 from rust-can-io, in asammdf", got, wanted)


def check() -> bool:
    root = pathlib.Path(__file__).parent.parent
    build = ["cargo", "build", "--quiet", "-p", "rust-can-io", "--example", "convert"]
    build += ["--all-features"]
    subprocess.run(build, cwd=root, check=True)
    metadata = subprocess.run(
        ["cargo", "metadata", "--no-deps", "--format-version=1"],
        cwd=root,
        check=True,
        capture_output=True,
        text=True,
    ).stdout
    convert = pathlib.Path(json.loads(metadata)["target_directory"])
    convert = convert / "debug" / "examples" / "convert"

    ok = True
    with tempfile.TemporaryDirectory() as directory:
        directory = pathlib.Path(directory)
        source = directory / "source.log"
        write(source)
        for extension in EXTENSIONS:
            theirs = directory / f"python.{extension}"
            write(theirs)
            converted = directory / f"python-{extension}.log"
            subprocess.run([convert, theirs, converted], check=True, stdout=sys.stderr)
            wanted = [
                describe(m, extension)
                for m in messages()
                if python_writes(m, extension)
            ]
            if extension in PLAIN:
                wanted = [w for w in wanted if w[1] != 0x222]
            got = [describe(m, extension) for m in read(converted)]
            if extension in PLAIN:
                got = [g for g in got if g[1] != 0x222]
            ok &= compare(f"{extension} from python-can", got, wanted)

            ours = directory / f"rust.{extension}"
            subprocess.run([convert, source, ours], check=True, stdout=sys.stderr)
            wanted = [
                describe(m, extension) for m in messages() if rust_writes(m, extension)
            ]
            got = [describe(m, extension) for m in read(ours)]
            ok &= compare(f"{extension} from rust-can-io", got, wanted)

            # The same file twice, to be sure that nothing gets lost on the way.
            again = directory / f"again.{extension}"
            subprocess.run([convert, ours, again], check=True, stdout=sys.stderr)
            same = ours.read_bytes() == again.read_bytes()
            print("ok     " if same else "FAILED ", f"{extension} unchanged when rewritten")
            ok &= same
        ok &= check_captures(convert, directory)
        ok &= check_lin(convert, directory)
    return ok


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("check")
    generate = commands.add_parser("generate")
    generate.add_argument("directory", type=pathlib.Path)
    args = parser.parse_args()
    if args.command == "check":
        return 0 if check() else 1
    for extension in EXTENSIONS:
        path = args.directory / f"python-can.{extension}"
        write(path)
        # TRC files contain their own path.
        content = path.read_bytes().replace(str(path.absolute()).encode(), path.name.encode())
        path.write_bytes(content)
    return 0


if __name__ == "__main__":
    sys.exit(main())
