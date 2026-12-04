#!/usr/bin/env python3
"""Link the GCC ABI probes of each profile and check what the link pulls in: never libstdc++."""

import argparse
import re
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FORBIDDEN = re.compile(r"libstdc\+\+|GLIBCXX|-lstdc\+\+")


def run(*command):
    """Run a tool and return its output; a failure shows what it printed."""
    result = subprocess.run([str(part) for part in command], capture_output=True, text=True)
    if result.returncode:
        raise RuntimeError(f"{' '.join(map(str, command))}\n{result.stdout}{result.stderr}")
    return result.stdout + result.stderr


def check_clean(text, where):
    match = FORBIDDEN.search(text)
    if match:
        raise RuntimeError(f"{where} contains {match[0]}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, required=True)
    parser.add_argument("--compiler", required=True)
    parser.add_argument("--mcu", required=True)
    parser.add_argument("--standard", required=True, help="the -std= option of the profiles")
    parser.add_argument("--profiles", nargs="+", default=["minimal", "full"], help="the profiles of the build")
    args = parser.parse_args()

    # The maps of the profile smoke programs, when they were built
    for link_map in sorted(args.build.glob("*.map")):
        check_clean(link_map.read_text(), link_map.name)

    with tempfile.TemporaryDirectory(prefix="etlstd-abi-") as temporary:
        temp = Path(temporary)
        for profile, flags in (("minimal", ["-fno-exceptions", "-fno-rtti"]), ("full", ["-fexceptions", "-frtti"])):
            archive = args.build / f"libetlstd_{profile}.a"
            if profile not in args.profiles:
                print("[skip] full profile: this toolchain has no libsupc++")
                continue
            libraries = [archive, args.build / "libetlstd_platform_avr.a", *(["-lsupc++"] if profile == "full" else []),
                         "-lc", "-lgcc"]
            link_map = temp / f"{profile}.map"
            command = [args.compiler, args.standard, f"-mmcu={args.mcu}", "-Os", "-ffreestanding", *flags,
                       "-nostdinc++", "-isystem", args.build / "etlstd" / profile,
                       "-isystem", ROOT / "libstd/include/c++/v1", "-include", "__etl/config",
                       ROOT / "test/etlstd_abi" / f"{profile}.cpp", "-nostdlib++",
                       f"-Wl,-T,{ROOT / 'cmake/etlstd/profile.ld'}", *libraries, f"-Wl,-Map,{link_map}",
                       "-o", temp / f"{profile}.elf"]
            # The linker command the driver builds: reproducible, without an implicit libstdc++
            driver = run(*command, "-###")
            check_clean(driver, f"{profile} link line")
            try:
                run(*command)
            except RuntimeError as error:
                # The exception support does not fit in the flash of the smallest devices
                others = re.search("undefined reference|multiple definition|cannot find", str(error))
                if profile == "full" and "overflowed" in str(error) and not others:
                    print(f"[skip] full profile: the probes do not fit in {args.mcu}")
                    continue
                raise
            contents = link_map.read_text()
            check_clean(contents, f"{profile} link map")
            if ("libsupc++.a(" in contents) != (profile == "full"):
                raise RuntimeError(f"{profile}: unexpected use of libsupc++")
            print(f"[ok] {profile}: ABI probes link without libstdc++")


if __name__ == "__main__":
    main()
