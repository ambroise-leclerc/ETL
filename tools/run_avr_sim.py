#!/usr/bin/env python3
"""Run an AVR test program with simavr and compare its output (and optional port trace) with the expected one."""
import argparse
import re
import subprocess
import sys
import tempfile
from pathlib import Path


def program_output(log):
    """Lines printed by the program: console lines ("O:" prefix) and UART lines of simavr's log."""
    lines = []
    for line in re.sub(r"\x1b\[[0-9;]*m", "", log).splitlines():
        if line.startswith("O:"):
            lines.append(line[2:])
        elif line and not re.match(r"Loaded \d+ ", line):
            # simavr shows the newline ending a UART line as a dot
            lines.append(line[:-1] if line.endswith(".") else line)
    return lines


def trace_values(vcd, signal):
    """Successive distinct defined values of a signal in a VCD file."""
    identifier = re.search(rf"\$var \w+ \d+ (\S+) {re.escape(signal)} ", vcd)
    if not identifier:
        raise ValueError(f"signal {signal} is not in the trace")
    values = []
    for bits, name in re.findall(r"^b([01x]+) (\S+)$", vcd, re.MULTILINE):
        if name == identifier[1] and "x" not in bits and (not values or values[-1] != int(bits, 2)):
            values.append(int(bits, 2))
    return values


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--simavr", default="simavr")
    parser.add_argument("--mcu", required=True)
    parser.add_argument("--frequency", required=True, help="in Hz, a C suffix such as UL is accepted")
    parser.add_argument("--elf", type=Path, required=True)
    parser.add_argument("--expected", type=Path, required=True)
    parser.add_argument("--timeout", type=float, default=60)
    parser.add_argument("--vcd-signal")
    parser.add_argument("--vcd-values", help="comma-separated values the signal must take, in order")
    parser.add_argument("--link-map", type=Path, help="fail when the link map mentions libstdc++")
    args = parser.parse_args()
    if args.link_map and re.search(r"libstdc\+\+|GLIBCXX", args.link_map.read_text()):
        print(f"{args.link_map} contains libstdc++", file=sys.stderr)
        return 1
    with tempfile.TemporaryDirectory(prefix="etl-avr-sim-") as directory:
        try:
            result = subprocess.run([args.simavr, "-m", args.mcu, "-f", args.frequency.rstrip("UL"),
                                     str(args.elf.resolve())], cwd=directory, stdout=subprocess.PIPE,
                                    stderr=subprocess.PIPE, timeout=args.timeout)
        except subprocess.TimeoutExpired as expired:
            print((expired.stderr or b"").decode(errors="replace"))
            print(f"the program did not stop within {args.timeout} s", file=sys.stderr)
            return 1
        log = result.stderr.decode(errors="replace")
        actual = program_output(log)
        expected = args.expected.read_text().splitlines()
        print("\n".join(actual))
        if result.returncode != 0 or actual != expected:
            print(f"simavr exit status {result.returncode}; expected output:", *expected, "raw log:", log,
                  sep="\n", file=sys.stderr)
            return 1
        if args.vcd_signal:
            values = trace_values((Path(directory) / "trace.vcd").read_text(), args.vcd_signal)
            wanted = [int(value, 0) for value in args.vcd_values.split(",")]
            print(f"{args.vcd_signal} trace: {values}")
            if values != wanted:
                print(f"expected {args.vcd_signal} trace: {wanted}", file=sys.stderr)
                return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
