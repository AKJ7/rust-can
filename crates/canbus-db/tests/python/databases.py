"""Reads databases with cantools, for the tests in `python.rs`.

Each line of the input is a path and an encoding. The answer is what is in the file, random
frames with their values, and what the values are encoded to, up to a line `end`.
"""

import math
import random
import struct
import sys

import cantools
from cantools.database.can import Message
from cantools.database.namedsignalvalue import NamedSignalValue

FRAMES = 40


def number(value) -> str:
    if value is None:
        return '-'
    # Without a difference between 0.0 and -0.0
    return struct.pack('>d', float(value) + 0.0).hex()


def text(value) -> str:
    if value is None:
        return '-'
    return '"' + str(value).replace('\\', '\\\\').replace('\n', '\\n').replace('\t', '\\t').replace('\r', '\\r')


def comment(message):
    # In another language if there is none in English
    return message.comment or next(iter((message.comments or {}).values()), None)


def out(*fields) -> None:
    print(*fields, sep='\t')


def describe_signal(signal, protocol) -> None:
    out(
        'signal',
        text(signal.name),
        signal.start,
        signal.length,
        'little' if signal.byte_order == 'little_endian' else 'big',
        'float' if signal.is_float else 'signed' if signal.is_signed else 'unsigned',
        number(signal.scale),
        number(signal.offset),
        number(signal.minimum),
        number(signal.maximum),
        text(signal.unit),
        text(signal.comment),
        number(signal.raw_initial),
        signal.spn or '-',
        'multiplexer' if signal.is_multiplexer else '-',
        text(signal.multiplexer_signal),
        ','.join(map(str, sorted(signal.multiplexer_ids or []))),
        text(','.join(sorted(signal.receivers))),
        text(','.join(f'{int(k)}={v}' for k, v in sorted((signal.choices or {}).items()))),
    )


def describe(message: Message) -> None:
    out(
        'message',
        text(message.name),
        '-' if message.header_id is not None else f'{message.frame_id:X}',
        'extended' if message.is_extended_frame and message.header_id is None else 'standard',
        '-' if message.header_id is None else f'{message.header_id:X}',
        message.length,
        'fd' if message.is_fd else '-',
        'j1939' if message.protocol == 'j1939' else '-',
        message.cycle_time or '-',
        text(comment(message)),
        text(','.join(sorted(message.senders))),
        text(message.bus_name or None),
        len(message.contained_messages or []),
    )
    for signal in sorted(message.signals, key=lambda s: s.name):
        describe_signal(signal, message.protocol)
    for contained in message.contained_messages or []:
        describe(contained)


def raw_text(signal, value) -> str:
    if signal.is_float:
        return number(value)
    if signal.length > 64:
        return f'0x{value:0{(signal.length + 7) // 8 * 2}X}'
    return str(value)


def values(message: Message, data: bytes, prefix: str = '') -> list | None:
    """Of all signals that are there, or `None` if cantools can't say."""
    try:
        raw = message.decode_simple(data, decode_choices=False, scaling=False)
        scaled = message.decode_simple(data, decode_choices=False)
        named = message.decode_simple(data)
    except (cantools.database.DecodeError, KeyError):
        return None  # a multiplexer has a value that none depends on
    if not all(math.isfinite(value) for value in raw.values()):
        return None
    found = []
    for name, value in raw.items():
        signal = message.get_signal_by_name(name)
        choice = named[name]
        choice = str(choice) if isinstance(choice, NamedSignalValue) else None
        found.append((prefix + name, raw_text(signal, value), number(scaled[name]), text(choice)))
    return sorted(found)


def frames(message: Message) -> None:
    for _ in range(FRAMES):
        data = random.randbytes(message.length)
        if any(s.is_multiplexer for s in message.signals):
            # Most random values have no signals.
            for signal in message.signals:
                if signal.is_multiplexer and signal.length <= 8:
                    codes = [i for s in message.signals if s.multiplexer_signal == signal.name for i in s.multiplexer_ids]
                    word = int.from_bytes(data, 'little')
                    if signal.byte_order == 'little_endian':
                        word &= ~(((1 << signal.length) - 1) << signal.start)
                        data = (word | random.choice(codes) << signal.start).to_bytes(message.length, 'little')
        found = values(message, data)
        if found is None:
            continue
        out('frame', data.hex())
        for value in found:
            out('value', *value)
        raw = message.decode_simple(data, decode_choices=False, scaling=False)
        try:
            encoded = [message.encode(raw, scaling=False, strict=False, padding=padding) for padding in (False, True)]
        except OverflowError:
            continue  # signals that overlap, of which cantools can't write some
        out('encoded', encoded[0].hex())
        out('padded', encoded[1].hex())


def containers(message: Message) -> None:
    for _ in range(FRAMES):
        inner = random.sample(message.contained_messages, random.randint(1, len(message.contained_messages)))
        content = [(m, random.randbytes(m.length)) for m in inner]
        found = [values(m, data, m.name + '.') for m, data in content]
        if None in found:
            continue
        data = message.encode([(m.header_id, data) for m, data in content])
        # An unknown one, and the end
        data += bytes.fromhex('ABCDEF021234') + bytes(8)
        out('frame', data.hex())
        for value in sorted(sum(found, [])):
            out('value', *value)


def main() -> None:
    random.seed(1)
    print('ready', flush=True)
    for line in sys.stdin:
        path, encoding = line.rstrip('\n').split('\t')
        db = cantools.database.load_file(path, strict=False, encoding=encoding, cache_dir=None)
        out('nodes', text(','.join(node.name for node in db.nodes)))
        for bus in db.buses:
            if bus.name:
                out('bus', text(bus.name), bus.baudrate or '-', bus.fd_baudrate or '-')
        for message in db.messages:
            if len({signal.name for signal in message.signals}) < len(message.signals):
                # cantools changes all signals of a name, and we the first.
                out('skipped', text(message.name), f'{message.frame_id:X}')
                continue
            describe(message)
            if message.is_container:
                containers(message)
            else:
                frames(message)
        print('end', flush=True)


main()
