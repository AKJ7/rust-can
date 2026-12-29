"""Opening buses by the name of their interface, and finding the channels there are."""

from __future__ import annotations

import importlib
import logging
import sys
from collections.abc import Iterable, Sequence
from concurrent import futures
from typing import Any

from . import _native
from .bit_timing import BitTiming, BitTimingFd
from .bus import BusABC
from .exceptions import CanInterfaceNotImplementedError
from .interfaces import BACKENDS
from .typechecking import AutoDetectedConfig, Channel

_log = logging.getLogger(__name__)


def _plain(interface: str) -> str:
    """An interface without the `rust_` that it has as a plugin of python-can."""
    plain = interface.removeprefix("rust_")
    return plain if interface not in BACKENDS and plain in BACKENDS else interface


def _get_class_for_interface(interface: str) -> type[BusABC]:
    try:
        module, name = BACKENDS[_plain(interface)]
    except KeyError:
        raise CanInterfaceNotImplementedError(
            f"there is no CAN interface `{interface}`"
        ) from None
    try:
        found: type[BusABC] = getattr(importlib.import_module(module), name)
    except Exception as error:
        raise CanInterfaceNotImplementedError(
            f"the interface `{interface}` can't be loaded from {module}: {error}"
        ) from error
    return found


def Bus(  # noqa: N802
    channel: Channel | None = None,
    interface: str | None = None,
    config_context: str | None = None,
    ignore_config: bool = False,
    **kwargs: Any,
) -> BusABC:
    """Opens a bus.

    What isn't given comes from `rust_can.rc`, and then from python-can's configuration files
    and environment variables, such as `CAN_INTERFACE` and the section `[default]` of
    `~/can.conf`.

    :param interface: such as `"socketcan"`. `rust_can.interfaces.VALID_INTERFACES` has all.
    :param config_context: the section of the files that comes before `[default]`.
    :param ignore_config: whether to not look for files and variables.
    :param kwargs: options such as `bitrate`, `fd` and `can_filters`, and those of the
        interface. See :class:`rust_can.bus.RustBus`.
    :raises CanInterfaceNotImplementedError: if the interface doesn't work here.
    :raises CanInitializationError: if it can't be opened, or none is configured.
    """
    # Looked up here, as programs replace it.
    options = {**sys.modules[__package__].rc, **kwargs}
    if interface is not None:
        options["interface"] = interface
    if channel is not None:
        options["channel"] = channel
    options = {key: value for key, value in options.items() if value is not None}
    if not ignore_config:
        options = _configured(options, config_context)
    if "interface" not in options:
        raise CanInterfaceNotImplementedError("no interface was given")
    bus = _get_class_for_interface(options.pop("interface"))
    return bus(options.pop("channel", None), **options)


def _configured(options: dict[str, Any], context: str | None) -> dict[str, Any]:
    """These options with what the files and variables have besides."""
    # Python objects stay here, and the others go through too, so that they are checked
    # together and an interface is found.
    simple = {k: v for k, v in options.items() if isinstance(v, (str, int, float))}
    if "timing" in options:
        # It wins over any that is configured.
        simple.pop("f_clock", None)
    configured = _native.configuration(context, simple)
    values = configured.pop("timing", None)
    if values is not None:
        kind = BitTiming if len(values) == 6 else BitTimingFd
        configured["timing"] = kind(*values)
        for name in kind._names:
            options.pop(name, None)
    if not configured["channel"]:
        del configured["channel"]
    # What was given stays as it was, such as a channel that is a number.
    return {**configured, **options}


def detect_available_configs(
    interfaces: str | Iterable[str] | None = None, timeout: float = 5.0
) -> Sequence[AutoDetectedConfig]:
    """Finds channels, and returns what opens each: `Bus(**config)`.

    :param interfaces: which to ask. All of them if left out.
    :param timeout: how many seconds each may take. Those that take longer are left out.
    """
    if interfaces is None:
        names = list(BACKENDS)
    elif isinstance(interfaces, str):
        names = [_plain(interfaces)]
    else:
        names = [_plain(name) for name in interfaces]
    ours = {name for name in names if BACKENDS.get(name, ("",))[0] == "rust_can.interfaces"}
    others = [name for name in names if name not in ours]
    found: list[AutoDetectedConfig] = []
    if ours:
        found += _native.detect(sorted(ours), timeout)  # type: ignore[arg-type]
    if others:
        found += _detect_others(others, timeout)
    return found


def _detect_others(names: list[str], timeout: float) -> list[AutoDetectedConfig]:
    """Asks the interfaces of other packages, all at the same time."""

    def ask(name: str) -> list[AutoDetectedConfig]:
        try:
            configs = _get_class_for_interface(name)._detect_available_configs()
        except NotImplementedError:
            # Which most don't have.
            return []
        except Exception as error:
            _log.warning("%s: looking for channels failed: %s", name, error)
            return []
        return [{**config, "interface": name} for config in configs]  # type: ignore[misc]

    pool = futures.ThreadPoolExecutor(len(names))
    tasks = [pool.submit(ask, name) for name in names]
    done, late = futures.wait(tasks, timeout)
    pool.shutdown(wait=False, cancel_futures=True)
    if late:
        _log.warning("%d interfaces took too long to look for channels", len(late))
    return [config for task in tasks if task in done for config in task.result()]
