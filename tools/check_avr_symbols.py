#!/usr/bin/env python3
"""Fail when an AVR program links a symbol it must not contain, such as an allocation function."""
import argparse
import re
import subprocess
import sys
from pathlib import Path

# malloc and its family, the operator new and delete forms, and ETL's free store
NO_HEAP = r"^(malloc|calloc|realloc|free|__malloc_\w+|__brkval|__flp|_Zn[wa]\w+|_Zd[la]\w+)$|FreeStore"


def symbols(tool, elf):
    """Names of the symbols of an ELF file."""
    output = subprocess.run([tool, str(elf)], check=True, capture_output=True, text=True).stdout
    return [fields[-1] for fields in (line.split() for line in output.splitlines()) if len(fields) >= 2]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--nm", default="avr-nm")
    parser.add_argument("--forbid", action="append", default=[], metavar="REGEX",
                        help="regular expression searched in each symbol name")
    parser.add_argument("--no-heap", action="store_true", help="forbid the allocation functions")
    parser.add_argument("elfs", type=Path, nargs="+")
    args = parser.parse_args()
    patterns = [re.compile(pattern) for pattern in args.forbid + ([NO_HEAP] if args.no_heap else [])]
    if not patterns:
        parser.error("nothing to check: give --forbid or --no-heap")
    status = 0
    for elf in args.elfs:
        names = symbols(args.nm, elf)
        if not names:
            print(f"{elf.name}: no symbol table, nothing can be checked", file=sys.stderr)
            status = 1
            continue
        found = sorted({name for name in names for pattern in patterns if pattern.search(name)})
        if found:
            print(f"{elf.name}: forbidden symbols: {', '.join(found)}", file=sys.stderr)
            status = 1
        else:
            print(f"{elf.name}: {len(names)} symbols, none forbidden")
    return status


if __name__ == "__main__":
    sys.exit(main())
