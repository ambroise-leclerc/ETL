#!/usr/bin/env python3
"""Check that single-bit pin operations compile to sbi / cbi, without read-modify-write."""
import argparse
import re
import subprocess
import sys

EXPECTED = {
    "etl_pin_set": ["sbi", "ret"],
    "etl_pin_clear": ["cbi", "ret"],
    "etl_pin_toggle": ["sbi", "ret"],
    "etl_pin_set_output": ["sbi", "ret"],
    "etl_pin_set_input": ["cbi", "ret"],
    "etl_pin_pulse_high": ["sbi", "cbi", "ret"],
    "etl_pin_pulse_low": ["cbi", "sbi", "ret"],
}


def mnemonics(listing):
    """Map each function of an `objdump -d --no-show-raw-insn` listing to its instruction mnemonics."""
    functions, current = {}, None
    for line in listing.splitlines():
        label = re.match(r"[0-9a-f]+ <([^>]+)>:$", line)
        if label:
            current = functions.setdefault(label[1], [])
            continue
        instruction = re.match(r"\s*[0-9a-f]+:\s+([a-z]+)", line)
        if instruction and current is not None:
            current.append(instruction[1])
    return functions


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--objdump", default="avr-objdump")
    parser.add_argument("--object", required=True)
    args = parser.parse_args()
    # -ffunction-sections is not used: each function is a label of .text
    listing = subprocess.run([args.objdump, "-d", "--no-show-raw-insn", args.object], check=True,
                             capture_output=True, text=True).stdout
    found = mnemonics(listing)
    errors = [f"{name}: expected {expected}, got {found.get(name)}"
              for name, expected in EXPECTED.items() if found.get(name) != expected]
    print("\n".join(errors) if errors else f"{len(EXPECTED)} pin operations compile to sbi/cbi")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
