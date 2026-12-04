#!/usr/bin/env python3
"""Link a two-unit program against the installed package, with and without the FreeStore adapter."""

import argparse
import re
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
HOOKS = ("etlstd_allocate", "etlstd_deallocate")


def run(*command):
    """Run a tool and return its standard output; a failure shows what it printed."""
    result = subprocess.run([str(part) for part in command], capture_output=True, text=True)
    if result.returncode:
        raise RuntimeError(f"{' '.join(map(str, command))}\n{result.stdout}{result.stderr}")
    return result.stdout


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, required=True)
    parser.add_argument("--compiler", required=True)
    parser.add_argument("--mcu", required=True)
    parser.add_argument("--nm", required=True)
    args = parser.parse_args()

    with tempfile.TemporaryDirectory(prefix="etlstd-adapter-") as temporary:
        temp = Path(temporary)
        for adapter in (True, False):
            build = temp / ("adapter" if adapter else "default")
            run("cmake", "-S", ROOT / "test/etlstd_adapter/consumer", "-B", build,
                f"-DCMAKE_TOOLCHAIN_FILE={ROOT / 'cmake/avr-gcc-toolchain.cmake'}",
                f"-DCMAKE_CXX_COMPILER={args.compiler}", f"-DETL_AVR_MCU={args.mcu}",
                f"-DETLStd_DIR={args.build}", f"-DUSE_ADAPTER={'ON' if adapter else 'OFF'}")
            run("cmake", "--build", build)
            symbols = run(args.nm, build / "consumer")
            for hook in HOOKS:
                kinds = re.findall(rf" ([A-Za-z]) {hook}$", symbols, re.MULTILINE)
                # Strong (T) from the adapter, weak (W) from the avr-libc defaults
                if kinds != ["T" if adapter else "W"]:
                    raise RuntimeError(f"adapter={adapter}: {hook} is {kinds}")
            # The C heap of the program is redirected with the operators
            if bool(re.search(r" T __wrap_malloc$", symbols, re.MULTILINE)) != adapter:
                raise RuntimeError(f"adapter={adapter}: unexpected malloc redirection")
            if adapter and re.search(r" [TW] (malloc|free)$", symbols, re.MULTILINE):
                raise RuntimeError("the avr-libc heap is still linked next to the free store")
            if ("FreeStore" in run(args.nm, "-C", build / "consumer")) != adapter:
                raise RuntimeError(f"adapter={adapter}: unexpected FreeStore use")
            print(f"[ok] adapter={adapter}")


if __name__ == "__main__":
    main()
