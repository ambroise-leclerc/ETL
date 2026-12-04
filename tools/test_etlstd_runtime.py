#!/usr/bin/env python3
"""Check the ETLStd runtime archives: one definition per symbol, nothing linked unless referenced."""

import argparse
import re
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
# One of each replaceable family: they must all come from the archive
REQUIRED = ("operator new(unsigned int)", "operator new[](unsigned int)", "operator delete(void*)",
            "operator delete[](void*, unsigned int)", "std::terminate()", "std::set_new_handler(void (*)())",
            "std::exception::~exception()")
PROGRAM = """#include <cstdlib>
#include <exception>
#include <new>
#include <stdexcept>
int* volatile value;
const char* volatile message;
int main() {
    value = new int(1);
    delete value;
    value = new (std::nothrow) int[2];
    delete[] value;
    const std::logic_error error("x");
    message = error.what();
    if (value == nullptr) std::terminate();
    if (std::at_quick_exit([] {}) != 0 || std::atexit([] {}) != 0) std::abort();
    if (value != nullptr) std::quick_exit(0);
    return 0;
}
"""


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
    parser.add_argument("--nm", required=True)
    parser.add_argument("--mcu", required=True)
    parser.add_argument("--standard", required=True, help="the -std= option of the profiles")
    parser.add_argument("--profiles", nargs="+", default=["minimal", "full"], help="the profiles of the build")
    args = parser.parse_args()

    with tempfile.TemporaryDirectory(prefix="etlstd-runtime-") as temporary:
        temp = Path(temporary)
        for profile, flags in (("minimal", ["-fno-exceptions", "-fno-rtti"]), ("full", ["-fexceptions", "-frtti"])):
            archive = args.build / f"libetlstd_{profile}.a"
            if profile not in args.profiles:
                continue  # the toolchain has no libsupc++
            # Mangled names: the variants of a destructor demangle to the same text
            definitions = {}
            member = None
            for line in run(args.nm, "--defined-only", archive).splitlines():
                if line.endswith(":"):
                    member = line[:-1]
                    continue
                match = re.match(r"^[0-9a-f]+ ([A-Z]) (.+)$", line)
                if match:
                    definitions.setdefault(match[2], []).append(member)
            duplicates = {name: members for name, members in definitions.items() if len(members) > 1}
            if duplicates:
                raise RuntimeError(f"{archive.name}: symbols defined more than once: {duplicates}")
            demangled = run(args.nm, "-C", "--defined-only", archive)
            missing = [name for name in REQUIRED if not re.search(rf" [A-Z] {re.escape(name)}$", demangled, re.MULTILINE)]
            if missing:
                raise RuntimeError(f"{archive.name}: missing definitions: {missing}")

            # An empty program pulls the profile marker, and nothing else, from the archive
            compile_command = [args.compiler, args.standard, f"-mmcu={args.mcu}", "-Os", "-ffreestanding", *flags,
                               "-nostdinc++", "-isystem", args.build / "etlstd" / profile,
                               "-isystem", ROOT / "libstd/include/c++/v1", "-include", "__etl/config"]
            link = ["-nostdlib++", f"-Wl,-T,{ROOT / 'cmake/etlstd/profile.ld'}", archive,
                    args.build / "libetlstd_platform_avr.a"]
            empty = temp / "empty.cpp"
            empty.write_text("int main() { return 0; }\n")
            link_map = temp / f"empty-{profile}.map"
            run(*compile_command, empty, *link, f"-Wl,-Map,{link_map}", "-o", temp / "empty.elf")
            pulled = set(re.findall(rf"{re.escape(archive.name)}\(([^)]+)\)", link_map.read_text()))
            if len(pulled) != 1 or not next(iter(pulled)).startswith("profile.cpp"):
                raise RuntimeError(f"{archive.name}: an empty program pulls {sorted(pulled)}")

            program = temp / "program.cpp"
            program.write_text(PROGRAM)
            try:
                run(*compile_command, "-ffunction-sections", program, *link,
                    *(["-lsupc++"] if profile == "full" else []), "-Wl,--gc-sections", "-o", temp / f"program-{profile}.elf")
            except RuntimeError as error:
                # The exception support does not fit in the flash of the smallest devices
                others = re.search("undefined reference|multiple definition|cannot find", str(error))
                if profile != "full" or "overflowed" not in str(error) or others:
                    raise
            print(f"[ok] {archive.name}: {len(definitions)} symbols, each defined once")


if __name__ == "__main__":
    main()
