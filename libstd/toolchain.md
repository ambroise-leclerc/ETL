ETLStd toolchain requirements
=============================

| Profile | Libraries linked after the ETLStd archives | Toolchain |
| --- | --- | --- |
| minimal | avr-libc (`-lc`), `libgcc` | any AVR GCC 16.1 or newer |
| full | avr-libc, `libgcc` | any AVR GCC 16.1 or newer |

`-nostdlib++` keeps libstdc++ out of the link; ETLStd and libstdc++ are never linked together.

Why AVR GCC 16.1
----------------

The configuration of ETLStd rejects an older AVR GCC. Two parts of C++23 rest on what it lacks:

| Facility | Needs | With an older compiler |
| --- | --- | --- |
| Exceptions: `throw`, `std::exception_ptr`, nested exceptions | AVR GCC 15 | the unwinder truncates pointers ([why](../docs/avr-exceptions.md)) |
| `std::is_implicit_lifetime`, `__cpp_lib_is_implicit_lifetime`, and the check that the type given to `std::start_lifetime_as` is an implicit-lifetime type | AVR GCC 16 | only a compiler builtin can answer for a class |

The [conformance ledger](readme.md#c23-freestanding-conformance-ledger) is measured against the oldest supported
AVR GCC. A facility which a later standard or defect report makes dependent on a newer compiler records it in its
`minimum_avr_gcc` field, which closes the release gate until the floor is raised again. No record has one today.

C++ ABI
-------

ETLStd provides the C++ ABI itself ([`libstd/src/abi`](src/abi)): no `libsupc++` is needed nor linked. Both
profiles define the initialization guards of local statics and the pure and deleted virtual functions; the full
profile adds RTTI, `dynamic_cast` and exceptions. The unwinder is that of `libgcc`.

Exceptions need an unwinder which does not truncate pointers, which AVR GCC has had since version 15
([details](../docs/avr-exceptions.md)). The runtime asserts it when it is compiled.

`ETL_STD_FULL` (`ON` by default) builds the full profile. A package consumer can require it with
`find_package(ETLStd 0.2 CONFIG REQUIRED COMPONENTS Full)`.

ABI assumptions
---------------

An installed package records the compiler that built it (`ETLStd_GCC_VERSION`, `ETLStd_HAS_FULL`).
A consumer with another GCC major or minor version is rejected: `libgcc` and the runtime archives must come
from one toolchain.

The `etlstd-abi` test links the ABI probes of `test/etlstd_abi` and rejects `libstdc++`, `libsupc++` or
`GLIBCXX` in the link line and link maps. The probes are linked, not run.
