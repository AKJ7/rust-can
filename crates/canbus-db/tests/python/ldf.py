"""What ldfparser makes of an LDF file and of frames, for tests/lin.rs.

Arguments: a file, and the same as rust-can wrote it. Input: a frame's name and data per line.
"""

import struct
import sys

import ldfparser


def normal(data):
    """Without what is written in another way, but means the same."""
    if isinstance(data, dict):
        return {key: normal(value) for key, value in data.items()}
    if isinstance(data, list):
        return [normal(value) for value in data]
    return round(data, 12) if isinstance(data, float) else data


def describe(value):
    if isinstance(value, str):
        return f"text {value}"
    if isinstance(value, float):
        return "float " + struct.pack(">d", value).hex()
    if isinstance(value, int):
        return f"int {value}"
    return f"bytes {list(value)}"


original, written = sys.argv[1:]
ours = normal(ldfparser.parse_ldf_to_dict(written))
theirs = normal(ldfparser.parse_ldf_to_dict(original))
for key in sorted(ours.keys() | theirs.keys()):
    # Empty sections aren't written.
    if (ours.get(key) or None) != (theirs.get(key) or None):
        sys.exit(f"{key}: {ours.get(key)} instead of {theirs.get(key)}")

ldf = ldfparser.parse_ldf(original)
for line in sys.stdin.read().splitlines():
    name, data = line.split("\t")
    frame = ldf.get_unconditional_frame(name)
    values = []
    for signal, raw in sorted(frame.decode_raw(bytearray.fromhex(data)).items()):
        encoding = ldf.get_signal(signal).encoding_type
        try:
            value = encoding.decode(raw, ldf.get_signal(signal)) if encoding else raw
        except (ValueError, TypeError):
            value = raw
        values.append(f"{signal}={describe(value)}")
    print("\t".join(values))
