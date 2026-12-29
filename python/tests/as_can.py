"""Lets a program that imports `can` get `rust_can` instead, to test how well it stands in.

As a plugin of pytest: `PYTHONPATH=python/tests pytest -p as_can …`.
"""

import importlib
import importlib.abc
import importlib.util
import sys
import types


class _Alias(importlib.abc.MetaPathFinder, importlib.abc.Loader):
    def find_spec(self, name, path=None, target=None):
        if name == "can" or name.startswith("can."):
            return importlib.util.spec_from_loader(name, self)
        return None

    def create_module(self, spec):
        # The very same module, not a second copy.
        try:
            return importlib.import_module(f"rust_{spec.name}")
        except ModuleNotFoundError as error:
            raise ModuleNotFoundError(
                f"rust_can has no module for {spec.name}", name=spec.name
            ) from error

    def exec_module(self, module):
        # Importing has changed these to those of the alias.
        name = module.__name__
        original = "rust_" + name.removeprefix("rust_")
        module.__name__ = original
        module.__spec__ = importlib.util.find_spec(original) or module.__spec__


for _name in [name for name in sys.modules if name == "can" or name.startswith("can.")]:
    del sys.modules[_name]
sys.meta_path.insert(0, _Alias())


def _stub(name, **contents):
    """A module that python-can's tests import, but that only matters for some of them."""
    module = types.ModuleType(name)
    vars(module).update(contents)
    sys.modules[name] = module


_stub("can.interfaces.pcan")
_stub("can.interfaces.pcan.pcan", PCAN_BITRATES={})
_stub(
    "can.interfaces.udp_multicast",
    UdpMulticastBus=types.SimpleNamespace(
        DEFAULT_GROUP_IPv4="239.74.163.2",
        DEFAULT_GROUP_IPv6="ff15:7079:7468:6f6e:6465:6d6f:6d63:6173",
    ),
)
_stub("can.interfaces.udp_multicast.utils", is_msgpack_installed=lambda **_: True)
