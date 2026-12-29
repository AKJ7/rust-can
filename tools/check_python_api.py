#!/usr/bin/env python3
"""Finds what Python programs use of python-can that the package rust_can doesn't have.

    tools/check_python_api.py PATH...

Prints each name with the places that use it. Only names that are written out are found, such
as `can.Message` or `from can.io import BLFReader`, but not methods of objects. Names in
`can.interfaces` are python-can's drivers, which are listed for themselves: programs that open
their buses with `can.Bus` don't need them.
"""

from __future__ import annotations

import argparse
import ast
import collections
import importlib
import pathlib
import sys


class Uses(ast.NodeVisitor):
    """Collects names such as `can.io.BLFReader`, with the lines that they are in."""

    def __init__(self) -> None:
        self.found: list[tuple[str, int]] = []
        # What each name in the file stands for
        self.names: dict[str, str] = {}

    def visit_Import(self, node: ast.Import) -> None:
        for alias in node.names:
            if alias.name.split(".")[0] == "can":
                self.names[alias.asname or "can"] = alias.name if alias.asname else "can"
                self.found.append((alias.name, node.lineno))

    def visit_ImportFrom(self, node: ast.ImportFrom) -> None:
        if node.level == 0 and node.module and node.module.split(".")[0] == "can":
            for alias in node.names:
                name = node.module if alias.name == "*" else f"{node.module}.{alias.name}"
                self.names[alias.asname or alias.name] = name
                self.found.append((name, node.lineno))

    def visit_Attribute(self, node: ast.Attribute) -> None:
        parts = [node.attr]
        value = node.value
        while isinstance(value, ast.Attribute):
            parts.append(value.attr)
            value = value.value
        if isinstance(value, ast.Name) and value.id in self.names:
            name = ".".join([self.names[value.id], *reversed(parts)])
            self.found.append((name, node.lineno))
        else:
            self.generic_visit(value)


def uses(source: str) -> list[tuple[str, int]]:
    """The names of python-can in a program. Imports come first, wherever they are."""
    tree = ast.parse(source)
    visitor = Uses()
    imports = (ast.Import, ast.ImportFrom)
    for node in ast.walk(tree):
        if isinstance(node, imports):
            visitor.visit(node)
    # Those in the tree are visited again, for the names they are in.
    count = len(visitor.found)
    visitor.visit(tree)
    seen = visitor.found[:count]
    return seen + [use for use in visitor.found[count:] if use not in seen]


def exists(name: str) -> bool:
    """Whether rust_can has a name of python-can."""
    parts = name.split(".")
    found = importlib.import_module("rust_can")
    for i, part in enumerate(parts[1:], 2):
        try:
            found = getattr(found, part)
        except AttributeError:
            try:
                found = importlib.import_module("rust_" + ".".join(parts[:i]))
            except ModuleNotFoundError:
                return False
    return True


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("paths", nargs="+", type=pathlib.Path, metavar="PATH")
    missing: dict[str, list[str]] = collections.defaultdict(list)
    for path in parser.parse_args().paths:
        for file in sorted(path.rglob("*.py")) if path.is_dir() else [path]:
            try:
                found = uses(file.read_text(encoding="utf-8"))
            except (SyntaxError, UnicodeDecodeError) as error:
                print(f"{file}: {error}", file=sys.stderr)
                continue
            for name, line in found:
                if not exists(name):
                    missing[name].append(f"{file}:{line}")
    drivers = {name for name in missing if name.startswith("can.interfaces.")}
    for title, names in [("Missing", missing.keys() - drivers), ("Drivers", drivers)]:
        if names:
            print(f"{title}:")
        for name in sorted(names):
            print(f"  {name}: {', '.join(missing[name])}")
    return bool(missing.keys() - drivers)


if __name__ == "__main__":
    sys.exit(main())
