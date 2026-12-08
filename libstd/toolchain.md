ETLStd toolchain requirements
=============================

| Profile | Libraries linked after the ETLStd archives | Toolchain |
| --- | --- | --- |
| minimal | avr-libc (`-lc`), `libgcc` | any AVR GCC 14.2 or newer |
| full | `libsupc++`, avr-libc, `libgcc` | an AVR GCC shipping `libsupc++.a` |

`-nostdlib++` keeps libstdc++ out of the link; ETLStd and libstdc++ are never linked together.

`libsupc++`
-----------

ETLStd defines the initialization guards of local statics and the pure and deleted virtual functions, in both
profiles ([`libstd/src/abi`](src/abi)). The rest of the C++ ABI of the full profile (exceptions, RTTI,
`dynamic_cast`) still comes from the `libsupc++.a` of the same GCC build as the compiler. ETLStd does not extract it
from `libstdc++.a`.

**Known limitation:** exceptions do not work on AVR with the modern-avr 14.2.0 toolchain (#188). The
default linker script also leaves `.gcc_except_table` in flash, where the unwinder does not read it.

**Packaging requirement:** the toolchain installs `libsupc++.a` for each AVR multilib, so that
`avr-g++ -mmcu=<mcu> -print-file-name=libsupc++.a` returns its path. The modern-avr 14.2.0 archive
pinned in [`tools/avr_toolchains.json`](../tools/avr_toolchains.json) (`libsupcxx: true`) does; the
other pinned toolchains and the Debian/Ubuntu `gcc-avr` package do not, and only build the minimal
profile.

`ETL_STD_FULL` selects the full profile: `AUTO` (default) builds it when `libsupc++` is found, `ON`
requires it and stops the configuration otherwise, `OFF` leaves it out. A package consumer can require
it with `find_package(ETLStd 0.2 CONFIG REQUIRED COMPONENTS Full)`: the component is reported found only
when the package has it and the consumer's toolchain provides `libsupc++`.

ABI assumptions
---------------

An installed package records the compiler that built it (`ETLStd_GCC_VERSION`, `ETLStd_HAS_FULL`).
A consumer with another GCC major or minor version is rejected: `libgcc`, `libsupc++` and the runtime
archives must come from one toolchain.

The `etlstd-abi` test links the ABI probes of `test/etlstd_abi` and rejects `libstdc++` or `GLIBCXX`
in the link line and link maps. The probes are linked, not run.
