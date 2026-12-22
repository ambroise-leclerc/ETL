#!/usr/bin/env python3
"""Report the flash and static SRAM use of AVR programs and fail when one exceeds its budget.

A budget is a number of bytes of flash, or {"flash": bytes, "sram": bytes} to bound the static SRAM too.
"""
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


def limits(budget):
    """(flash, static SRAM) budgets of an entry of the budget file; None for what it does not bound."""
    if isinstance(budget, dict):
        return budget.get("flash"), budget.get("sram")
    return budget, None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--size", default="avr-size")
    parser.add_argument("--budgets", type=Path, required=True)
    parser.add_argument("--mcu", required=True)
    parser.add_argument("elfs", type=Path, nargs="+")
    args = parser.parse_args()
    budgets = json.loads(args.budgets.read_text()).get(args.mcu)
    if budgets is None:
        print(f"no budget for {args.mcu} in {args.budgets}", file=sys.stderr)
        return 1
    table = [f"### Size of the {args.mcu} programs", "| Program | Flash | Budget | SRAM | Budget |",
             "| --- | --- | --- | --- | --- |"]
    errors = []
    for elf in args.elfs:
        flash, sram = sizes(args.size, elf)
        flash_budget, sram_budget = limits(budgets.get(elf.stem))
        table.append(f"| {elf.stem} | {flash} | {flash_budget} | {sram} | {'' if sram_budget is None else sram_budget} |")
        if flash_budget is None:
            errors.append(f"{elf.stem}: no flash budget for {args.mcu} in {args.budgets}")
        elif flash > flash_budget:
            errors.append(f"{elf.stem}: {flash} bytes of flash exceed the budget of {flash_budget}")
        if sram_budget is not None and sram > sram_budget:
            errors.append(f"{elf.stem}: {sram} bytes of static SRAM (.data + .bss) exceed the budget of {sram_budget}")
    print("\n".join(table))
    if os.environ.get("GITHUB_STEP_SUMMARY"):
        with open(os.environ["GITHUB_STEP_SUMMARY"], "a") as summary:
            summary.write("\n".join(table) + "\n")
    for error in errors:
        print(error, file=sys.stderr)
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
