"""The bus classes of this package, one for each interface, such as `SocketcanBus`.

`BACKENDS` says where the class of an interface is, as in python-can. Add one of your own, or
let your package have an entry point in the group `can.interface`.
"""

from __future__ import annotations

from importlib.metadata import entry_points

from . import _native
from .bus import RustBus

_CLASSES: dict[str, type[RustBus]] = {}
for _name in _native.interfaces():
    _class = "".join(part.capitalize() for part in _name.split("_")) + "Bus"
    _CLASSES[_class] = type(
        _class,
        (RustBus,),
        {"__doc__": f"The interface `{_name}`.", "__module__": __name__, "_name": _name},
    )
globals().update(_CLASSES)

#: The module and class of each interface.
BACKENDS: dict[str, tuple[str, str]] = {
    _bus._name: (__name__, _class) for _class, _bus in _CLASSES.items()
}
for _point in entry_points(group="can.interface"):
    # Not the plugin of this package, which is for python-can.
    if not _point.module.startswith("rust_can."):
        BACKENDS.setdefault(_point.name, (_point.module, _point.attr))

#: The names of all interfaces.
VALID_INTERFACES: frozenset[str] = frozenset(sorted(BACKENDS))


def __getattr__(name: str) -> type[RustBus]:
    # Only for type checkers: the classes are in this module already.
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
