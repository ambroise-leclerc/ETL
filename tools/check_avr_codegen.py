#!/usr/bin/env python3
"""Check that single-bit pin operations compile to sbi / cbi, without read-modify-write.

With --family avrxt (devices with PORT / VPORT registers, test/avr/codegen_avrxt.cpp), also that an operation on
several bits of a port is one store to a set, clear or toggle register.
"""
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
STROBE = ["ldi", "sts", "ret"]
EXPECTED_AVRXT = EXPECTED | {
    "etl_pin_toggle": ["ldi", "out", "ret"],  # 1 written to VPORTx.IN
    "etl_rgb_led": ["sbi", "cbi", "sbi", "ret"],
    "etl_port_set_bits": STROBE,
    "etl_port_clear_bits": STROBE,
    "etl_port_toggle_bits": STROBE,
    "etl_port_set_output": STROBE,
    "etl_port_set_input": STROBE,
    "etl_port_change_bits": ["in", "ldi", "eor", "andi", "sts", "ret"],
    "etl_port_assign": ["ldi", "out", "ret"],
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
    parser.add_argument("--family", choices=("classic", "avrxt"), default="classic")
    args = parser.parse_args()
    # -ffunction-sections is not used: each function is a label of .text
    listing = subprocess.run([args.objdump, "-d", "--no-show-raw-insn", args.object], check=True,
                             capture_output=True, text=True).stdout
    found = mnemonics(listing)
    expectations = EXPECTED_AVRXT if args.family == "avrxt" else EXPECTED
    errors = [f"{name}: expected {expected}, got {found.get(name)}"
              for name, expected in expectations.items() if found.get(name) != expected]
    print("\n".join(errors) if errors else
          f"{len(expectations)} pin and port operations compile to the expected instructions"
          if args.family == "avrxt" else f"{len(EXPECTED)} pin operations compile to sbi/cbi")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
