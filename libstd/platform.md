ETLStd platform hooks
=====================

The ETLStd runtime reaches the hardware through the C functions of
[`include/etlstd/platform.h`](../include/etlstd/platform.h) only. The standard headers do not include it:
they declare standard entities, and the compiled runtime calls the hooks.

| Hook | Default (`libetlstd_platform_avr.a`) | Needed by |
| --- | --- | --- |
| `etlstd_allocate`, `etlstd_deallocate` | avr-libc `malloc` / `free`, with over-alignment | `operator new` / `operator delete` (both profiles) |
| `etlstd_panic` | `abort()` | `std::terminate` (both profiles) |
| `etlstd_ticks_per_second`, `etlstd_ticks`, `etlstd_sleep_ticks` | no clock: 0, 0, `false` | time and thread extensions, once provided |
| `etlstd_critical_enter`, `etlstd_critical_leave` | save `SREG` and `cli`; restore `SREG` | interrupt-backed atomics, once provided |

Every hook has a default, so none is mandatory to link. A program using a clock must define the three
clock hooks.

Replacing a hook
----------------

The defaults are weak. Define the function, with the exact signature of the header, in one of the
program's **object files**: it takes precedence. A definition placed in a static library listed after
the ETLStd archives is not guaranteed to be picked up.

Replace `etlstd_allocate` and `etlstd_deallocate` together.

ETL FreeStore adapter
---------------------

`ETL::StdPlatformFreeStore` is an opt-in target: neither ETLStd nor ETL links it by itself.

```cmake
target_link_libraries(app PRIVATE ETL::StdMinimal ETL::StdPlatformFreeStore)
```

It replaces `etlstd_allocate` / `etlstd_deallocate` with `etl::FreeStore`, bounded like avr-libc `malloc`.
An over-aligned request fails, and the profile's failure policy applies. `new` / `delete` and the
`etl::FreeStore` functions then share one heap. **`malloc` / `free` are not redirected** and still manage
the same memory on their own: a program linking the adapter must not call them.

The adapter forwards the three clock hooks only to a device providing a complete clock (frequency, tick
count and sleep). No ETL device counts time today, so the clock keeps its default: unavailable.

Without CMake, add the installed object file (`lib/ETLStd/<multilib>/objects*/etlstd_platform_freestore/`) to
the link line: it must not go through a static library.

ABI versioning
--------------

`ETLSTD_PLATFORM_ABI_VERSION` is the version of this contract. The declarations are recorded in
[`platform_abi.json`](platform_abi.json); the `etlstd-platform-abi` test fails when the header differs.
Changing an existing declaration requires a new version; adding one only requires recording it.
