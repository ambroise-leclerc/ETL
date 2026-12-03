#!/usr/bin/env python3
"""Report the flash and SRAM use of AVR programs and fail when one exceeds its flash budget."""
import argparse
import json
import os
import re
import subprocess
import sys
from pathlib import Path


def sizes(tool, elf):
    """(flash, static SRAM) bytes of an ELF file; the simulator description section is not counted."""
    output = subprocess.run([tool, "-A", str(elf)], check=True, capture_output=True, text=True).stdout
    section = {name: int(size) for name, size in re.findall(r"^(\.\w+)\s+(\d+)", output, re.MULTILINE)}
    return section.get(".text", 0) + section.get(".data", 0), section.get(".data", 0) + section.get(".bss", 0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--size", default="avr-size")
    parser.add_argument("--budgets", type=Path, required=True)
    parser.add_argument("--mcu", required=True)
    parser.add_argument("elfs", type=Path, nargs="+")
    args = parser.parse_args()
    budgets = json.loads(args.budgets.read_text())[args.mcu]
    table = [f"### Size of the {args.mcu} target tests", "| Program | Flash | Budget | SRAM |", "| --- | --- | --- | --- |"]
    errors = []
    for elf in args.elfs:
        flash, sram = sizes(args.size, elf)
        budget = budgets.get(elf.stem)
        table.append(f"| {elf.stem} | {flash} | {budget} | {sram} |")
        if budget is None:
            errors.append(f"{elf.stem}: no flash budget for {args.mcu} in {args.budgets}")
        elif flash > budget:
            errors.append(f"{elf.stem}: {flash} bytes of flash exceed the budget of {budget}")
    print("\n".join(table))
    if os.environ.get("GITHUB_STEP_SUMMARY"):
        with open(os.environ["GITHUB_STEP_SUMMARY"], "a") as summary:
            summary.write("\n".join(table) + "\n")
    for error in errors:
        print(error, file=sys.stderr)
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
