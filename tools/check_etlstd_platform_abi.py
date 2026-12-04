#!/usr/bin/env python3
"""Check include/etlstd/platform.h, and a hook library, against the recorded platform ABI."""

import argparse
import json
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
HEADER = ROOT / "include/etlstd/platform.h"
RECORD = ROOT / "libstd/platform_abi.json"


def declarations(text):
    """Return the ABI version, the typedefs and constants, and the function signatures of the header."""
    version = int(re.search(r"#define ETLSTD_PLATFORM_ABI_VERSION (\d+)", text)[1])
    code = re.sub(r"/\*.*?\*/", "", text, flags=re.DOTALL)
    code = re.sub(r"__attribute__\(\(\w+\)\) ", "", code)
    types = re.findall(r"^(typedef [^;]+|#define ETLSTD_PANIC_\w+ \d+)", code, re.MULTILINE)
    functions = re.findall(r"^([^#\n][^;{}()]*\betlstd_\w+\([^;]*\)) ETLSTD_NOEXCEPT;", code, re.MULTILINE)
    return {"version": version, "types": types, "functions": functions}


def names(functions):
    """Return the names of the declared functions."""
    return sorted(re.search(r"\b(etlstd_\w+)\(", function)[1] for function in functions)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--nm", help="nm of the toolchain that built --archive")
    parser.add_argument("--archive", type=Path, help="library that must define exactly the declared hooks")
    args = parser.parse_args()

    declared = declarations(HEADER.read_text())
    recorded = json.loads(RECORD.read_text())
    errors = []
    if declared != recorded:
        if declared["version"] == recorded["version"]:
            removed = [item for key in ("types", "functions") for item in recorded[key] if item not in declared[key]]
            hint = ("an existing declaration changed: increment ETLSTD_PLATFORM_ABI_VERSION and update "
                    if removed else "record the new declarations in ")
        else:
            hint = "the ABI version changed: update "
        errors.append(f"{HEADER.name} differs from the recorded ABI; {hint}{RECORD.relative_to(ROOT)}")
    if args.archive:
        symbols = subprocess.run([args.nm, "-g", "--defined-only", str(args.archive)], check=True,
                                 capture_output=True, text=True).stdout
        defined = sorted(re.findall(r"^[0-9a-f]+ [A-Z] (\w+)$", symbols, re.MULTILINE))
        if defined != names(declared["functions"]):
            errors.append(f"{args.archive.name} defines {defined}, the ABI is {names(declared['functions'])}")
    for error in errors:
        print(error, file=sys.stderr)
    if errors:
        return 1
    print(f"platform ABI {declared['version']}: {len(declared['functions'])} hooks")
    return 0


if __name__ == "__main__":
    sys.exit(main())
