"""Writes a recording with conversations in several protocols between noise, and prints what
CANExplorer's decoders find in it: protocol, number of the frame, text and payload, with tabs
between them. The arguments are CANExplorer's folder, the recording and a seed."""

import random
import sys

sys.path.insert(0, sys.argv[1])

import can  # noqa: E402

from can_explorer.core.protocols import tp20  # noqa: E402
from can_explorer.core.protocols.isotp import IsoTpDecoder  # noqa: E402
from can_explorer.core.protocols.j1939 import J1939Decoder, J1939Id  # noqa: E402

rng = random.Random(int(sys.argv[3]))


def data(low, high):
    return rng.randbytes(rng.randint(low, high))


def isotp(request, response):
    message = data(1, 300)
    if len(message) <= 7:
        yield request, False, bytes([len(message)]) + message
        return
    yield request, False, bytes([0x10 | len(message) >> 8, len(message) & 0xFF]) + message[:6]
    yield response, False, bytes([0x30, 0, 0])
    for number, start in enumerate(range(6, len(message), 7), 1):
        if rng.random() < 0.01:  # Not recorded
            continue
        yield request, False, (bytes([0x20 | number & 15]) + message[start : start + 7]).ljust(8, b"\xcc")


def j1939(source, target):
    message = data(9, 400)
    packets = -(-len(message) // 7)
    pgn = bytes([0xCA, 0xFE, 0])
    size = len(message).to_bytes(2, "little")

    def control(sender, receiver, *head):
        return 0x1CEC0000 | receiver << 8 | sender, True, bytes(head).ljust(5, b"\xff") + pgn

    def packet(number):
        part = message[number * 7 - 7 : number * 7].ljust(7, b"\xff")
        return 0x1CEB0000 | target << 8 | source, True, bytes([number]) + part

    if target == 255:
        yield control(source, target, 32, *size, packets)
        for number in range(1, packets + 1):
            if rng.random() >= 0.01:
                yield packet(number)
        return
    yield control(source, target, 16, *size, packets)
    number = 1
    while number <= packets:
        count = min(rng.randint(1, 16), packets + 1 - number)
        yield control(target, source, 17, count, number)
        for n in range(number, number + count):
            yield packet(n)
        # Sometimes the receiver missed some, but not at the end of the message.
        again = rng.randint(0, count - 1) if rng.random() < 0.2 and number + count <= packets else 0
        number += count - again
    yield control(target, source, 19, *size, packets)


def vw(module, receive, transmit):
    yield 0x200, False, bytes([module, 0xC0, 0, 0x10, receive & 0xFF, receive >> 8, 1])
    ids = [receive & 0xFF, receive >> 8, transmit & 0xFF, transmit >> 8]
    yield 0x200 + module, False, bytes([0, 0xD0, *ids, 1])
    yield transmit, False, bytes([0xA0, 15, 0x8A, 0xFF, 0x32, 0xFF])
    yield receive, False, bytes([0xA1, 15, 0x8A, 0xFF, 0x32, 0xFF])
    numbers = {transmit: 0, receive: 0}
    for turn in range(rng.randint(1, 5)):
        sender, other = (transmit, receive) if turn % 2 == 0 else (receive, transmit)
        message = data(1, 200)
        message = len(message).to_bytes(2, "big") + message
        for start in range(0, len(message), 7):
            last = start + 7 >= len(message)
            kind = 1 if last else 2
            yield sender, False, bytes([kind << 4 | numbers[sender]]) + message[start : start + 7]
            numbers[sender] = numbers[sender] + 1 & 15
        yield other, False, bytes([0xB0 | numbers[sender]])
    yield transmit, False, bytes([0xA8])


def noise():
    for _ in range(300):
        if rng.random() < 0.5:
            head = rng.choice([rng.randrange(8), 0x20 | rng.randrange(16), 0x30, 0x40, 0xF0])
            yield rng.choice([0x7E0, 0x100, 0x101]), False, bytes([head]) + rng.randbytes(7)
        else:
            yield 0x18FE0000 | rng.randrange(0x10000), True, data(0, 8)


conversations = [noise()]
for n in range(12):
    conversations.append(isotp(0x7E1 + n % 4, 0x7E9 + n % 4) if n < 4 else isotp(0x600 + n, 0x640 + n))
    conversations.append(j1939(n, rng.choice([255, 0x80 + n])))
    conversations.append(vw(1 + n, 0x300 + n, 0x740 + n))

# Interleaved, each in its order
frames = []
while conversations:
    conversation = rng.choice(conversations)
    frame = next(conversation, None)
    if frame is None:
        conversations.remove(conversation)
    else:
        frames.append(frame)

with open(sys.argv[2], "w") as file:
    for number, (identifier, extended, content) in enumerate(frames):
        name = f"{identifier:08X}" if extended else f"{identifier:03X}"
        file.write(f"({number / 1000:.6f}) can0 {name}#{content.hex().upper()} R\n")

parts = []
feed = tp20.Tp20Reassembler.feed


def recorded(self, content):
    text, payload = feed(self, content)
    parts.append(payload)
    return text, payload


tp20.Tp20Reassembler.feed = recorded
of_isotp, of_j1939, of_vw = IsoTpDecoder(), J1939Decoder(), tp20.Tp20Decoder()


def found(protocol, number, text, payload):
    print(protocol, number, text, payload.hex().upper(), sep="\t")


for number, (identifier, extended, content) in enumerate(frames):
    msg = can.Message(arbitration_id=identifier, is_extended_id=extended, data=content)
    text, payload = of_isotp.feed(msg)
    if text is not None:
        # Others have first frames that are too short. CANExplorer takes those too.
        is_other = extended or 0x300 <= identifier < 0x310 or 0x740 <= identifier < 0x750
        found("isotp", number, "" if is_other else text, payload or b"")
    if extended:
        whole = of_j1939._transport.feed(J1939Id.from_can_id(identifier), content)
        found("j1939", number, "", whole[1][3] if whole and whole[1] else b"")
    parts.clear()
    if of_vw.describe(msg) is not None:
        found("tp20", number, "", parts[0] if parts and parts[0] else b"")
