"""ISO-TP (ISO 15765-2): messages of up to 4 GB between two nodes.

    with rust_can.Bus(interface="socketcan", channel="can0") as bus:
        link = isotp.IsoTp(bus, isotp.Address.normal(tx=0x7E0, rx=0x7E8))
        link.send(b"\\x22\\xf1\\x90")
        print(link.recv(timeout=1))

A connection answers in time without the GIL. It takes the messages of its bus object, so
open a second bus on the same channel to receive others.
"""

from __future__ import annotations

from ._native import Address, IsoTp

__all__ = ["Address", "IsoTp"]
