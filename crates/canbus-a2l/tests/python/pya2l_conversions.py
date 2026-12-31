"""Compares conversions with pya2l: python pya2l_conversions.py FILE.

Each line of the input has the name of a conversion, a stored value, and what it means: a number, or a text that starts
with "'". Tabs are between them.
"""

import logging
import math
import sys

from pya2l import DB
from pya2l.api.inspect import CompuMethod

logging.disable(logging.CRITICAL)


def main():
    session = DB().import_a2l(sys.argv[1], in_memory=True, progress_bar=False, loglevel='ERROR')
    methods = {}
    count = 0
    for line in sys.stdin:
        name, stored, ours = line.rstrip('\n').split('\t')
        method = methods.setdefault(name, CompuMethod(session, name))
        theirs = method.int_to_physical(float(stored))
        if theirs is None:  # It has no word for this one. We give the number then.
            assert ours == stored, name
        elif ours[0] == "'":
            assert str(theirs) == ours[1:], f'{name}({stored}): {ours} and {theirs}'
        else:
            theirs = float(theirs)
            both = math.isclose(float(ours), theirs, rel_tol=1e-9, abs_tol=1e-9)
            assert both, f'{name}({stored}): {ours} and {theirs}'
        count += 1
    print(count, 'ok')


main()
