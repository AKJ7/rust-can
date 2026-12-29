"""SAE J1939: address claiming, and messages of up to 1785 bytes.

    with rust_can.Bus(interface="socketcan", channel="can0") as bus:
        node = j1939.J1939(bus, j1939.name(identity_number=1), address=0x80)
        node.request(0xFEEC, destination=0)
        while message := node.recv(timeout=1):
            print(message)

A node takes the messages of its bus object, so open a second bus on the same channel to
receive others.
"""

from __future__ import annotations

from ._native import J1939, J1939Message
from ._native import j1939_name as name
from ._native import j1939_name_fields as name_fields

__all__ = ["J1939", "J1939Message", "name", "name_fields"]
