ETLStd toolchain requirements
=============================

| Profile | Libraries linked after the ETLStd archives | Toolchain |
| --- | --- | --- |
| minimal | avr-libc (`-lc`), `libgcc` | any AVR GCC 14.2 or newer |
| full | avr-libc, `libgcc` | any AVR GCC 14.2 or newer; exceptions need 15 or newer |

`-nostdlib++` keeps libstdc++ out of the link; ETLStd and libstdc++ are never linked together.

Facilities which need a newer compiler
--------------------------------------

A few facilities of C++23 rest on a compiler feature which the oldest supported AVR GCC lacks. They are complete
with the compiler named here. The [conformance ledger](readme.md#c23-freestanding-conformance-ledger) records that
compiler in their `minimum_avr_gcc` field, and its release gate stays closed while the oldest supported AVR GCC is
older.

| Facility | Needs | With an older compiler |
| --- | --- | --- |
| Exceptions: `throw`, `std::exception_ptr`, nested exceptions | AVR GCC 15 | a `throw` calls `std::terminate` ([why](../docs/avr-exceptions.md)) |
| `std::is_implicit_lifetime`, `__cpp_lib_is_implicit_lifetime` | AVR GCC 16 | not declared: only a compiler builtin can answer for a class |
| The check that the type given to `std::start_lifetime_as` is an implicit-lifetime type | AVR GCC 16 | approximated: every implicit-lifetime type is accepted, and some classes which are not |

C++ ABI
-------

ETLStd provides the C++ ABI itself ([`libstd/src/abi`](src/abi)): no `libsupc++` is needed nor linked. Both
profiles define the initialization guards of local statics and the pure and deleted virtual functions; the full
profile adds RTTI, `dynamic_cast` and exceptions. The unwinder is that of `libgcc`.

Exceptions need an unwinder which does not truncate pointers, which AVR GCC has had since version 15
([details](../docs/avr-exceptions.md)). With an older compiler, the full profile is built and its `throw`
calls `std::terminate`. The configuration says so, and `ETLStd_EXCEPTIONS_USABLE` tells a package consumer.

`ETL_STD_FULL` (`ON` by default) builds the full profile. A package consumer can require it with
`find_package(ETLStd 0.2 CONFIG REQUIRED COMPONENTS Full)`.

ABI assumptions
---------------

An installed package records the compiler that built it (`ETLStd_GCC_VERSION`, `ETLStd_HAS_FULL`).
A consumer with another GCC major or minor version is rejected: `libgcc` and the runtime archives must come
from one toolchain. A consumer whose compiler disagrees on the support of exceptions is rejected too.

The `etlstd-abi` test links the ABI probes of `test/etlstd_abi` and rejects `libstdc++`, `libsupc++` or
`GLIBCXX` in the link line and link maps. The probes are linked, not run.
