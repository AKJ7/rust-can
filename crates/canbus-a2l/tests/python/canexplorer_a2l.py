"""Compares values with CANExplorer.

Arguments: the A2L file, the CDFX file (or -), and a mask for the memory, whose byte at each address is
(address * 7 % 251) & mask. Each line of the input is what the crate has read, written, or refused:

    name <TAB> values <TAB> axis <TAB> axis ...              what it has read
    =name <TAB> values <TAB> address <TAB> bytes in hex      what it changed when it wrote the values
    #name <TAB> values <TAB> axis ...                        what it has read in the CDFX file

Values are separated by the character 31, and texts start with "'".
"""

import asyncio
import math
import os
import sys

sys.path.insert(0, os.environ['CANEXPLORER_SOURCE'])

from can_explorer.core.calibration.a2l import load_a2l  # noqa: E402
from can_explorer.core.calibration.calibration import CalibrationError, read_value, write_value  # noqa: E402
from can_explorer.core.calibration.cdfx import load_cdfx  # noqa: E402


class Memory:
    byte_order = 'little'
    address_granularity = 1

    def __init__(self, mask):
        self.mask = mask
        self.changed = {}

    def byte(self, address):
        return self.changed.get(address, (address * 7 % 251) & self.mask)

    async def read(self, address, extension, size):
        return bytes(self.byte(address + i) for i in range(size))

    async def write(self, address, extension, data):
        self.changed.update({address + i: byte for i, byte in enumerate(data)})


def flat(value):
    if isinstance(value, (list, tuple)):
        return [item for part in value for item in flat(part)]
    return [value]


def values(text):
    return [item[1:] if item[0] == "'" else float(item) for item in text.split('\x1f')] if text else []


def same(ours, theirs):
    def one(a, b):
        if isinstance(a, str) or isinstance(b, str):
            return a == b
        b = math.nan if b is None else float(b)
        return (math.isnan(a) and math.isnan(b)) or a == b or math.isclose(a, b, rel_tol=1e-9, abs_tol=1e-12)

    return len(ours) == len(theirs) and all(one(a, b) for a, b in zip(ours, theirs))


async def main():
    document = load_a2l(sys.argv[1])
    dataset = load_cdfx(sys.argv[2]) if sys.argv[2] != '-' else {}
    mask = int(sys.argv[3])
    count = 0
    for line in sys.stdin:
        name, value, *rest = line.rstrip('\n').split('\t')
        value = values(value)
        if name[0] == '#':
            theirs = dataset[name[1:]]
            pairs = [(value, flat(theirs['value']))]
            pairs += [(values(axis), flat(points)) for axis, points in zip(rest, theirs.get('axes', []))]
        elif name[0] == '=':
            memory = Memory(mask)
            variable = document.variable(name[1:])
            written = value if len(value) > 1 or variable.kind != 'ASCII' else value[0]
            if variable.kind == 'MAP':
                width = len((await read_value(memory, variable, document)).axes[0])
                written = [value[i : i + width] for i in range(0, len(value), width)]
            await write_value(memory, variable, written, document)
            address, data = int(rest[0]), bytes.fromhex(rest[1])
            now = {address + i: byte for i, byte in enumerate(data)}
            for at in set(now) | set(memory.changed):
                before = (at * 7 % 251) & mask
                assert now.get(at, before) == memory.byte(at), f'{name} differs at {at:#x}'
            pairs = []
        else:
            theirs = await read_value(Memory(mask), document.variable(name), document)
            assert len(theirs.axes) == len(rest), name
            pairs = [(value, flat(theirs.value))]
            pairs += [(values(axis), points) for axis, points in zip(rest, theirs.axes)]
        for ours, other in pairs:
            assert same(ours, other), f'{name}: {ours} and {other}'
        count += 1
    print(count, 'ok')


if __name__ == '__main__':
    try:
        asyncio.run(main())
    except CalibrationError as e:
        sys.exit(f'refused: {e}')
