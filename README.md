ETL
===

[![CI](https://github.com/ambroise-leclerc/ETL/actions/workflows/ci.yml/badge.svg)](https://github.com/ambroise-leclerc/ETL/actions/workflows/ci.yml)

*C++23 Embedded Template Library for AVR 8-bit microcontrollers.*

**ETL** is a header only template library geared towards the size and performance constraints of embedded applications.
Its main objective is to take advantage of the efficiency of generic programming and to produce the fastest possible binaries.

**ETL** provides compile-time abstractions whose strongly typed definitions can leverage high-level information and relations about the mcu's peripherals.

For example, type information about the PORT to which belongs a given PIN makes compile-time optimization of PORT manipulation possible.

```C++
template <typename PinRed, typename PinGreen, typename PinBlue>
class RGBLed {
  enum class bitColor : uint8_t { Red=1<<0, Green=1<<1, Blue=1<<2 };
public:
  void SetColor(uint8_t color) const {
     if (color & bitColor::Red) pinRed::Set(); else pinRed::Clear();
     if (color & bitColor::Green) pinGreen::Set(); else pinGreen::Clear();
     if (color & bitColor::Blue) pinBlue::Set(); else pinBlue::Clear();
    }    
};
```
If we create an RGBLed object connected to pins D7, B0 and B1 and call SetColor :

```C++
RGBLed<PinD7, PinB0, PinB1> myLed;

myLed.SetColor(0b101);
```
the compiler will produce the following assembly code :

```Assembly
5f 9a    sbi 0x0b, 7         ; 2 cycles
28 98    cbi 0x05, 0         ; 2 cycles
29 9a    sbi 0x05, 1         ; 2 cycles
```

And if another RGBLed is connected to pins B2, B3 and B4 :

```C++
RGBLed<PinB2, PinB3, PinB4> myLed2;

myLed2.SetColor(0b101);
```
almost the same output will be produced :

```Assembly
sbi 0x05, 2         ; 2 cycles
cbi 0x05, 3         ; 2 cycles
sbi 0x05, 4         ; 2 cycles
```

For this second RGBLed, a good hand-optimization would have used a global PORTB manipulation considering the fact that all pins belong to the same PORTB.
This optimization can easily be performed programmatically by testing at compile-time if the pins belong to a same port, using `std::is_same_v`.


```C++
template <typename PinRed, typename PinGreen, typename PinBlue>
class RGBLed {
public:
  void SetColor(uint8_t color) const {
    if (std::is_same_v<pinRed::Port, pinGreen::Port> &&
        std::is_same_v<pinRed::Port, pinBlue::Port>) {
      pinRed::Port::ChangeBits(pinRed::bitmask() | pinGreen::bitmask() | pinBlue::bitmask(), 
                                (color & bitColor::Red ? pinRed::bitmask() : 0) + 
                                (color & bitColor::Green ? pinGreen::bitmask() : 0) +
                                (color & bitColor::Blue ? pinBlue::bitmask() : 0));
    }      
    else {
     if (color & bitColor::Red)   pinRed::Set();    else pinRed::Clear();
     if (color & bitColor::Green) pinGreen::Set();  else pinGreen::Clear();
     if (color & bitColor::Blue)  pinBlue::Set();   else pinBlue::Clear();
    }      
  }
};
```

which now produces this code when all the pins belong to the same PORT, providing a +50% acceleration :

```Assembly
85 b1    in r24, 0x05        ; 1 cycle
8c 77    andi r24, 0x7c      ; 1 cycle
86 60    ori r24, 0x06       ; 1 cycle 
85 b9    out 0x05, r24       ; 1 cycle
```

Toolchain baseline
==================

ETL targets a single **C++23** baseline across the repository, and is validated in **C++26** as well:

- public headers require a C++23-capable compiler; `-DETL_CXX_STANDARD=26` builds ETL's own tests and AVR targets in C++26
- host tests build with **GCC 13+** or **Clang 18+** and are validated in CI with GCC 13, 14, 15, 16 and Clang 18, 23 in C++23, and with GCC 16 and Clang 23 in C++26
- AVR smoke builds target **avr-gcc 14.2+** and are validated in CI, in C++23 and C++26, with GCC 14.2 (modern-avr), 15.2 and 16.1 (ZakKemble)
- the AVR smoke targets build without libstdc++, relying only on avr-libc and the bundled `libstd`; the 15.2 and 16.1 CI jobs check this, as their toolchains ship no libstdc++
- the default build system baseline is **CMake 3.25+**; building in C++26 (`-DETL_CXX_STANDARD=26`) needs **CMake 3.30+**, the first release that knows GCC's C++26 option, and GCC 14+ or Clang 17+

The bundled `libstd` directory remains a focused compatibility layer for the subset of standard-library facilities ETL uses on embedded targets; it is not a full reimplementation of the entire C++23 standard library. In particular, `<string>` now means a small owning string subset with `string_view` interop, append/resize/reserve support, and explicit non-goals around full hosted `std::string` parity.

Within `libstd`, ETL now distinguishes between **supported**, **experimental**, and **placeholder** headers. The detailed support matrix lives in `libstd/readme.md`; in short, low-level headers ETL already depends on are maintained, `vector`/`random`/`thread` are experimental, and `string`/`tuple` are placeholders not yet fit for use.


Host-side build and tests
=========================

The repository is header-only, but it ships host-side tests for the mock architecture and the bundled `libstd` implementation, written as BDD scenarios on a small internal harness (`test/libstd_harness/`, no external test framework).

```sh
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

The same flows are available as CMake presets (`CMakePresets.json`, Ninja generator):

```sh
cmake --workflow --preset host            # C++23
cmake --workflow --preset host-cxx26      # C++26
cmake --workflow --preset host-sanitize   # C++26, ASan + UBSan, hardened standard library
cmake --workflow --preset host-coverage   # gcov instrumentation, see below
```

Instrumentation and verification
--------------------------------

| Option | Effect on the host test executables |
|---|---|
| `-DETL_CXX_STANDARD=23\|26` | language standard of the tests and AVR targets (default 23) |
| `-DETL_SANITIZERS=address,undefined` | `-fsanitize=` list, findings abort the test |
| `-DETL_ENABLE_HARDENING=ON` | checked standard-library preconditions and pattern-initialized automatic variables |
| `-DETL_ENABLE_COVERAGE=ON` | gcov instrumentation |

### Contracts

With a compiler which implements P2900 (GCC 16) and `-std=c++26`, `pre`, `post` and `contract_assert` work with ETLStd: `<contracts>` describes a violation, and the runtime provides a weak `handle_contract_violation` which does nothing. Define your own to record or report violations. After an `enforce` violation, `std::terminate` reaches the panic hook of the platform.

On a microcontroller, `-fcontract-evaluation-semantic=quick_enforce` gives the smallest code: no violation object, no handler.

### Hardened ETLStd

Define `ETLSTD_HARDENED=1` to check the hardened preconditions of the C++26 library (P3471) in the ETLStd headers: element access and views of `array`, `span`, `string`, `string_view`, `vector`, `inplace_vector`, `optional`, `bitset`, `shared_ptr<T[]>`, `counted_iterator`, `common_iterator` and `view_interface`. `-DETL_ENABLE_HARDENING=ON` defines it for the host tests.

- A violation terminates the program with `__builtin_trap()` (the quick-enforce semantic of contracts): no handler, no message. On AVR the trap calls `abort()`.
- In a constant expression, a violation is a compilation error.
- The checks work in C++23 and do not need the contract support of the compiler.
- Define the macro for the whole program. Translation units which disagree break the one definition rule.
- Without the macro the checks cost nothing: their predicates are not evaluated.

A coverage report of the library headers, after running the `host-coverage` workflow (use the `gcov` of the compiler that built the tests):

```sh
gcovr -r . build-host-coverage --filter 'include/etl/' --filter 'libstd/include/' --txt
```

Static analysis uses `clang-tidy` with the checks listed in `.clang-tidy`; CI gates on them with clang-tidy 23, in C++23 and C++26:

```sh
cmake --preset host -DCMAKE_CXX_COMPILER=clang++
run-clang-tidy -quiet -p build-host 'test/'
```

Useful test runner commands:

```sh
./build/TestsETL --list-tests                    # titles and tags of the Mock architecture scenarios
./build/TestsETL '[GPIO]'                        # by tag; '~[adc]' excludes one
./build/TestsETL 'ADC conversions'               # by title; 'Interrupt*' matches a prefix
ctest --test-dir build -R TestsETL               # the Mock architecture tests
ctest --test-dir build -L libstd                 # every libstd test
ctest --test-dir build -R libstd-thread -V       # one libstd suite, with its output
./build/libstd-isolated-tuple 'std::tuple'       # one scenario of a libstd suite
```

Each runner prints, per scenario, the number of BDD leaf paths and of checks it executed. It exits with 1 when a check fails, reporting the file, the line and the BDD path, and with 2 when no test matches the filters.

Writing a test (`test/libstd_harness/bdd.h`): every `GIVEN` / `WHEN` / `THEN` path runs the scenario from the start, so that sibling branches never share state. There is no macro; `require` takes an optional label, shown in place of the expression.

```cpp
#include "libstd_harness/bdd.h"

const auto vectors = bdd::scenario("interrupt vectors", "[interrupt]", [] {
    int overflows = 0;
    bdd::given("no handler", [&] {
        bdd::then("raising does nothing", [&] { bdd::require(overflows == 0, "overflows == 0"); });
    });
});
```

`bdd::when`, `bdd::and_when`, `bdd::require_false` and `bdd::require_throws<Exception>(lambda)` complete the API. Add a new file to `ETL_TESTS` in `CMakeLists.txt`; for a `libstd` suite, see `libstd/readme.md`.

Open AVR workflow
=================

The primary workflow is now an open, cross-platform AVR toolchain rather than Atmel Studio / Microchip Studio.

Recommended tools:

- host GCC 13+ (or Clang 18+) for local host builds and tests
- CMake 3.25+
- `avr-g++` 14.2+ for AVR validation, for example:
  - [ZakKemble/avr-gcc-build](https://github.com/ZakKemble/avr-gcc-build/releases) (GCC 15.2 or 16.1, no libstdc++)
  - [modern-avr/toolchain](https://github.com/modern-avr/toolchain/releases) (GCC 14.2, ships libstdc++)
  - [Microchip AVR 8-bit Toolchain](https://www.microchip.com/en-us/tools-resources/develop/microchip-studio/gcc-compilers) 4.x (GCC 15.1)
- `avrdude` for flashing

This repository includes an AVR smoke target that validates the headers with a real `avr-g++` build:

```sh
cmake -S . -B build-avr \
  -DCMAKE_TOOLCHAIN_FILE=cmake/avr-gcc-toolchain.cmake \
  -DETL_BUILD_HOST_TESTS=OFF \
  -DETL_BUILD_AVR_SMOKE=ON \
  -DETL_AVR_MCU=atmega328p \
  -DETL_AVR_F_CPU=16000000UL
cmake --build build-avr
```

The repository CI builds that path with three pinned toolchains (archives verified by SHA-256): `modern-avr/toolchain` `v14.2.0` and ZakKemble `avr-gcc` `15.2.0` and `16.1.0`. Each job reports the `avr-size` of the smoke binaries in its summary.

That produces:

- `build-avr/etl_avr_smoke.elf`
- `build-avr/etl_avr_smoke.hex`
- `build-avr/etl_avr_libstd_smoke.elf`
- `build-avr/etl_avr_libstd_smoke.hex`
- `build-avr/etl_avr_user_isr_smoke.elf` / `.hex` (user-defined USART ISR next to ETL)
- `build-avr/etl_avr_uart0_smoke.elf` / `.hex` (`Uart0` with the ETL interrupt handlers)
- `build-avr/etl_avr_multi_tu_smoke.elf` / `.hex` (ETL included from two translation units)
- `build-avr/etl_avr_custom_new_smoke.elf` / `.hex` (user replacement of `operator new` / `operator delete`)
- `build-avr/etl_avr_interrupt_smoke.elf` / `.hex` (handlers attached with `etl::Interrupt`)
- `build-avr/etl_avr_display_smoke.elf` / `.hex` (display contract with a driver without framebuffer)
- `build-avr/etl_avr_isr_equivalence_etl.elf` / `etl_avr_isr_equivalence_libc.elf` (same handlers with `etl::Interrupt` and avr-libc `ISR()`, compared by CI)
- `build-avr/etl_avr_enc28j60_echo.elf` / `.hex` (SPI master and [ENC28J60 driver](#ethernet-controller-enc28j60))

On ATmega328P, ATmega644P and ATmega32U4, `ctest --test-dir build-avr -R '^avr-smoke-'` bounds the flash and the static SRAM (`.data + .bss`) of `etl_avr_enc28j60_echo` with `test/avr/size_budgets.json`, and checks with `avr-nm` that it links no allocation function (`tools/check_avr_symbols.py --no-heap`). CI runs it for the ATmega328P with the three toolchains.

You can override `ETL_AVR_MCU` to validate another supported MCU such as `attiny84`.

Target tests on a simulator
---------------------------

`ETL_BUILD_AVR_SIM=ON` builds the programs of `test/avr` and runs them with
[simavr](https://github.com/buserror/simavr) through CTest, on ATmega328P and ATtiny84
(Debian/Ubuntu packages `simavr` and `libsimavr-dev`):

```sh
cmake -S . -B build-sim -DCMAKE_TOOLCHAIN_FILE=cmake/avr-gcc-toolchain.cmake \
  -DETL_BUILD_HOST_TESTS=OFF -DETL_BUILD_AVR_SIM=ON -DETL_AVR_MCU=atmega328p
cmake --build build-sim
ctest --test-dir build-sim --output-on-failure
```

- `avr-sim-*` compare what the program prints (simulator console, or USART0) with
  `test/avr/expected`; `avr-sim-gpio` also checks the `PORTB` trace. They cover `ioports`,
  `CircularBuffer`, Timer0 interrupts, USART0 transmission (ATmega328P) and some `libstd` suites.
- `etlstd-sim-<scenario>-<profile>` run the programs of `test/avr/std` against `ETL::StdMinimal` and
  `ETL::StdFull`: atomic critical sections, `steady_clock` / `sleep_for`, termination, allocation,
  `vector` / shared ownership. The full profile of allocation and `vector` does not run on ATtiny84. With
  AVR GCC 14, that of allocation skips the exhaustion checks, and the exceptions and RTTI program is built
  on ATmega328P but disabled ([why](docs/avr-exceptions.md)). A link map mentioning libstdc++ fails the
  test. CI pins simavr 1.6+dfsg-3build2 and selects these tests with `ctest -R '^(avr|etlstd)-sim'`.
- `etlstd-sim-abi_*` run `test/libstd/abi_*.cpp` on ATmega328P against the C++ ABI of
  [`libstd/src/abi`](libstd/src/abi). The host runs the same programs against its own, which checks their
  expectations. The exception ones, with `uncaught` and `noexcept_violation`, need AVR GCC 15 or newer.
- `avr-sim-codegen` checks that single-bit pin operations compile to `sbi` / `cbi`.
- `avr-sim-size` fails when a program exceeds its flash budget in `test/avr/size_budgets.json`
  (about 10 % above the largest of the CI toolchains). Raise a budget only for an intended growth.
  A budget written `{"flash": bytes, "sram": bytes}` also bounds the static SRAM (`.data + .bss`).

simavr 1.6 does not reproduce every device behavior: `sbi` on a `PINx` register toggles every
high pin of the port there, and only the addressed one on the hardware. UART reception is not covered.

ETLStd CMake package
--------------------

AVR smoke builds also build the two exported runtime profile targets, `ETL::StdMinimal`
and `ETL::StdFull`. Package version **0.2.0** follows the packaging milestone (#129).
During 0.x, CMake compatibility is limited to the same minor release (`SameMinorVersion`):
a request for 0.2 does not accept a future 0.3 or 0.9 package. To build and install the package
independently of the examples:

```sh
cmake -S . -B build-std \
  -DCMAKE_TOOLCHAIN_FILE=cmake/avr-gcc-toolchain.cmake \
  -DETL_AVR_MCU=atmega328p -DETL_BUILD_HOST_TESTS=OFF -DETL_BUILD_STD=ON
cmake --build build-std
cmake --install build-std --prefix /tmp/etlstd --component ETLStd
ctest --test-dir build-std -R etlstd-profile --output-on-failure
```

Consumers configure with the AVR toolchain, `ETL_AVR_MCU`, and `CMAKE_PREFIX_PATH=/tmp/etlstd`,
then select a profile through its target:

```cmake
find_package(ETLStd 0.2 CONFIG REQUIRED)
target_link_libraries(application PRIVATE ETL::StdMinimal) # or ETL::StdFull
```

For build-tree consumption, set `ETLStd_DIR` to `build-std` instead. Installed headers live
under `include/ETLStd/c++/v1` and platform headers under `include/ETLStd/vendor`; runtime archives
live under `lib/ETLStd/<GCC-multilib>`. A package can serve another MCU with the same GCC multilib.
Each install prefix describes **one multilib only**: `ETLStdTargets.cmake` and the configured
multilib are replaced on installation. Build and install a different multilib into a **distinct
prefix**, then point consumers at that prefix. Installing it over an existing prefix changes its
package selection, even if older archive files remain. The install prefix can be moved after installation.

Both targets select the C++ standard the package was built with (C++23 by default, C++26 with
`-DETL_CXX_STANDARD=26`; the package exposes the option as `ETLStd_CXX_STANDARD_OPTION`),
freestanding compilation and the canonical headers, and exclude the
compiler's C++ headers and libstdc++. Minimal disables exceptions and RTTI; full enables their
compiler options, applied only to C++ sources in mixed C/C++ targets.
`StdFull` also supplies the C++ runtime of exceptions and RTTI: no `libsupc++` is linked.
**Exceptions need AVR GCC 15 or newer** ([why](docs/avr-exceptions.md)). The target names follow the
package contract in #129/#130. These profiles do not expand the component support described in
[the libstd support matrix](libstd/readme.md).
The generated internal configuration rejects incompatible flags; linking translation units from
both profiles fails on `__etl_profile_mismatch_guard`, even with `--gc-sections`.
Profile references and marker variables are retained by the package's linker script in the
non-allocated `.etl.profile` INFO section. They add ELF metadata only: no constructor entries,
startup calls, flash or SRAM bytes, and no Intel HEX payload. The existing host `etl` target remains
independent, and host builds do not enable `ETL_BUILD_STD` by default.

Profile smoke binaries are `etl_avr_std_minimal_smoke.{elf,hex,map}` and
`etl_avr_std_full_smoke.{elf,hex,map}`. Build a single profile with
`cmake --build build-avr --target etl_avr_std_minimal_smoke_check` (or `full`).
The minimal smoke checks non-allocating standard headers independently of `<etl.h>`; the full
smoke includes `<etl.h>` for the current device-specific allocator and exercises `std::unique_ptr`.
A separate object-only target, `etl_avr_std_full_options_smoke`, compiles `try`/`catch`, `throw` and
`dynamic_cast` with `ETL::StdFull`. It is a dependency of the full check target on every MCU and
toolchain. Its objects are never linked into the executable, so this checks compiler selection
on devices too small for the exception runtime.
The check targets reject missing artifacts and maps containing `libstdc++`, `libsupc++`, `GLIBCXX`, or
the opposite profile archive. Both `avr-smoke` and `avr-profiles` use the pinned toolchains from
`tools/avr_toolchains.json`. CI builds all 26 combinations on **each** of modern-avr GCC 14.2,
ZakKemble GCC 15.2 and 16.1 (78 combinations in total), retaining all three artifacts for each.
Profile jobs share the toolchain cache and run at most six concurrently. Both AVR jobs install
that toolchain through [the shared setup action](.github/actions/setup-avr/action.yml).
Uploaded profile artifacts are retained for 14 days.

[Package/profile checks](tools/test_etlstd_profiles.py) cover build-tree and relocated install-tree
consumption with mixed C/C++ sources, flash/SRAM equivalence to unprofiled binaries,
multilib/archive diagnostics, 0.x version compatibility, subdirectory integration without
activating CTest, incompatible flags and mixed-profile link failures. In CI, `etlstd-profile`
runs only in `avr-smoke`: ATmega328P and ATtiny84 on all three toolchains. The remaining eleven
devices receive compile/link/artifact checks in `avr-profiles`, including the object-only full
options probe; package installation/relocation tests are not repeated for each device.
[Matrix checks](tools/check_avr_matrix.py) validate documentation and modeled devices and emit
the matrix consumed by [CI](.github/workflows/ci.yml).

ETLStd runtime
--------------

The profile archives define every non-inline entity of the library once, each replaceable function in its
own object: the global allocation and deallocation functions, the new-handler, `std::terminate` and its
handler, and the exception classes. A program links only what it references.

- Both profiles define the functions of the C++ ABI which the compiler calls for local statics and for pure and
  deleted virtual functions. There are no threads: a recursive initialization of a local static, or one entered again
  from an interrupt, calls `std::terminate`.
- The hardware is reached through the [platform hooks](libstd/platform.md), whose weak defaults
  (`ETL::StdPlatformAvr`, linked by both profiles) use the C library heap and `abort()`.
- Minimal: a failing `operator new` calls the new-handler, then `std::terminate`; the `std::nothrow` forms
  return `nullptr` and use the heap directly, not a replaced `operator new`.
- Full: a failing `operator new` throws `std::bad_alloc`. The profile adds the C++ ABI of exceptions and RTTI
  ([requirements](libstd/toolchain.md)). A program using the exception support does not fit in 4 KiB of flash.
- **Exceptions need AVR GCC 15 or newer.** With GCC 14, a `throw` calls `std::terminate`, including that of an
  exhausted `new` of the full profile. The cause is in GCC: [docs/avr-exceptions.md](docs/avr-exceptions.md).
  Do not throw from an interrupt handler.

**One heap per program.** `etl::FreeStore` manages the same memory as the C library heap, without
knowing about it. A profile program uses either `new` / `malloc`, or the `etl::FreeStore` functions,
never both, unless it links the [`ETL::StdPlatformFreeStore` adapter](libstd/platform.md#etl-freestore-adapter),
which makes `new`, `malloc` and `etl::FreeStore` the same heap.

Using ETLStd without CMake
--------------------------

After `cmake --install build-std --prefix /tmp/etlstd --component ETLStd`, `avr-g++` can use a profile
directly. Use the MCU the package was built for (or one of the same GCC multilib) and the same C++ standard:

```sh
P=/tmp/etlstd
MCU=atmega328p
PROFILE=minimal   # or full
PROFILE_FLAGS="-fno-exceptions -fno-rtti"   # full: -fexceptions -frtti

avr-g++ -std=c++23 -mmcu=$MCU -Os $PROFILE_FLAGS \
  -ffreestanding -nostdinc++ -fuse-cxa-atexit \
  -isystem $P/include/ETLStd/$PROFILE \
  -isystem $P/include/ETLStd/c++/v1 \
  -include __etl/config \
  main.cpp \
  -nostdlib++ -Wl,-T,$P/lib/ETLStd/profile.ld \
  -L$P/lib/ETLStd/$(avr-g++ -mmcu=$MCU -print-multi-directory) -letlstd_$PROFILE -letlstd_platform_avr -letlstd_abort \
  -o app.elf
```

With AVR GCC 15 or newer, a full-profile program also needs, after `-Wl,-T,$P/lib/ETLStd/profile.ld`, the
options `-Wl,--undefined=__etl_exception_heap_margin` and `-Wl,-T,$P/lib/ETLStd/<multilib>/exceptions.ld`, where
`<multilib>` is that of the `-L` option ([why](docs/avr-exceptions.md#what-the-full-profile-does)).
Add `-isystem $P/include/ETLStd/vendor` to use ETL's own headers (`<etl.h>`). The runtime archive must
come after the objects. `libgcc` and avr-libc are linked by the `avr-gcc` driver; `-nostdlib++` only
removes libstdc++. These commands are exercised by the `etlstd-profile-package` test.

**Host builds do not use ETLStd.** A host application built with ETL (tests, mock architecture) uses the
compiler's standard library: it must not add the ETLStd include directories nor link its archives.

Migrating from 0.1 to 0.2 and 0.3
---------------------------------

The standard headers now declare their facilities directly in `std`, under their standard names.

| Before | After |
| --- | --- |
| `#include <libstd/include/array>` | `#include <array>` |
| `ETLSTD::array<int, 2>` | `std::array<int, 2>` |
| `-I<repository>` for `libstd/include/...` | the `ETL::StdMinimal` / `ETL::StdFull` target, or the options above |

- **0.2** still accepts `<libstd/include/X>`, with two warnings: `<libstd/include/X> is deprecated, use the
  canonical libstd/include/c++/v1/X instead` and `ETLSTD is deprecated`. `ETLSTD` is then always `std`:
  defining it to another namespace has no effect any more.
- **0.3** removes the `<libstd/include/X>` wrappers and the `ETLSTD` macro. Code that still uses them stops
  compiling: build with `-Werror=cpp` on 0.2 to find every remaining use.

Troubleshooting
---------------

| Symptom | Cause and fix |
| --- | --- |
| `fatal error: array: No such file or directory` | The canonical headers are not on the include path. Link a profile target, or pass the `-isystem` options above. |
| A standard header comes from the compiler (paths containing `include/c++/<gcc version>` in `avr-g++ -H` output) | `-nostdinc++` is missing: toolchains that ship libstdc++, such as modern-avr, then supply their own headers. Add it. |
| Unexpected declarations or macros, wrong header picked | Wrong include order: the profile directory and `c++/v1` must be `-isystem` directories, so that they precede the toolchain headers, and no `-I` may expose another standard library. |
| `ETLStd profile conflicts with the compiler exception flags` (or `RTTI flags`) | The flags do not match the profile directory: minimal needs `-fno-exceptions -fno-rtti`, full needs `-fexceptions -frtti`. |
| `__etl_profile_mismatch_guard` defined twice at link time | Objects or archives of both profiles are linked together. Rebuild everything with one profile. |
| `undefined reference to __etl_profile_minimal` (or `_full`) | The runtime archive of the profile is missing from the link line, or is placed before the objects. |
| `__etl/config: No such file or directory` | The profile directory `include/ETLStd/<profile>` is missing. |
| `ETLStd has no runtime for MCU` | The package was built for another GCC multilib: build and install one for this MCU, in its own prefix. |
| The program stops before `main`, in the panic hook | A static object with a destructor could not register for `exit`: the allocation hook gave no memory. Give it some (8 bytes per object, plus the 2 of `malloc`), or set the `ETL_STD_NO_CXA_ATEXIT` property of the target (without CMake: leave `-fuse-cxa-atexit` out), see [the details](libstd/readme.md). |
| `libstdc++` or `GLIBCXX` in the link map (`-Wl,-Map,app.map`) | The link pulls libstdc++ in. Keep `-nostdlib++`, remove any explicit `-lstdc++` and objects built against libstdc++ headers. |

Supported AVR devices
---------------------

The CI profile matrix is generated from `tools/avr_matrix.json`. Both profiles compile and link
for every device below; `python3 tools/check_avr_matrix.py` checks this table against the matrix
and ETL's device dispatcher. These are compile/link checks, without simulator execution.
The last column gives the support level: the two devices which are not classic AVR are described
[below](#tinyavr-and-avr-dx-gpio-only).

`ETL_BUILD_AVR_SMOKE=ON` accepts only the 15 modeled devices in this table; selecting an unlisted
MCU (for example `atmega2560`) now fails at configuration time, even with an explicit clock.
The matrix's default `F_CPU` is recomputed on every configure and is not cached. An explicit
`-DETL_AVR_F_CPU=...` remains a persistent user override.

Migration notes for existing build and install directories:

- **Clock cache:** master already cached `ETL_AVR_F_CPU=16000000UL`. Existing build directories
  from master or earlier revisions of this branch therefore retain that value as an override,
  including after changing MCU. Its origin cannot be distinguished from an intentional user
  setting. Run `cmake -S . -B <build> -UETL_AVR_F_CPU` to resume MCU-derived defaults, or pass
  `-DETL_AVR_F_CPU=...` to select the intended clock explicitly.
- **Supported devices:** smoke configurations now reject MCUs outside the 15 modeled devices,
  including with an explicit clock. This is a configuration-time compatibility break.
- **Unknown AVR devices:** `<etl/ioports.h>` and `<etl/gpio.h>` used to select the Mock implementation
  for an AVR device which ETL does not describe. They now stop with an `#error`. Host builds still get
  the Mock.
- **Install prefixes:** use a separate ETLStd prefix for each GCC multilib; installing a second
  multilib into the same prefix replaces its exported package selection.

Artifact checks (`--artifacts DIR [--profile minimal|full]`) inspect outputs without reading the
manifest, README or device dispatcher. Matrix/documentation drift is checked separately by CI
and CTest. Artifact checking and matrix-output options are mutually exclusive.

| Device | F_CPU | Support |
| --- | --- | --- |
| `atmega32u4` | `8000000UL` | classic AVR |
| `atmega48a` | `8000000UL` | classic AVR |
| `atmega48pa` | `8000000UL` | classic AVR |
| `atmega88a` | `8000000UL` | classic AVR |
| `atmega88pa` | `8000000UL` | classic AVR |
| `atmega168a` | `8000000UL` | classic AVR |
| `atmega168p` | `8000000UL` | classic AVR |
| `atmega168pa` | `8000000UL` | classic AVR |
| `atmega328` | `8000000UL` | classic AVR |
| `atmega328p` | `16000000UL` | classic AVR |
| `atmega644a` | `8000000UL` | classic AVR |
| `atmega644p` | `8000000UL` | classic AVR |
| `attiny84` | `8000000UL` | classic AVR |
| `attiny1616` | `3333333UL` | GPIO and delays only, compiled but never run |
| `avr128da48` | `4000000UL` | GPIO and delays only, compiled but never run |

tinyAVR and AVR Dx: GPIO only
-----------------------------

The ATtiny1616 (tinyAVR 1-series) and the AVR128DA48 (AVR DA) are the first two devices of the families
with `PORTx` / `VPORTx` registers. Their support level is deliberately stated narrowly:

- **Provided:** `etl::Device` (memory sizes, `McuFrequency`, `delayTicks`, `enableInterrupts`),
  `etl::delayMicroseconds`, and the `PortX` / `PinXn` classes of the pins of the package, with the
  members of the classic devices. `etl::Interrupt` attaches a handler to a vector number
  (`etl::InterruptVector<PORTA_PORT_vect_num>`).
- **Checked:** every header compiles and both ETLStd profiles link, with the three toolchains of the
  CI; the pin and port operations are tested on the host against a model of the registers written
  from the data sheets; the instructions of the GPIO operations are checked in the object code
  (`sbi` / `cbi` for one pin, one `sts` for several bits of a port).
- **Not done: no program for these devices was run, on a simulator or on hardware.** The CI simulator
  does not know them.
- **Not provided:** UART, timers, ADC, SPI, pin change and port interrupt handling, watchdog,
  `PORTMUX`, event system, custom logic. Their headers compile and declare nothing for these devices.

`F_CPU` must be the frequency the program runs at: ETL does not configure the clock controller. The
values of the table are those of the data sheets for a device after reset (20 MHz divided by 6, and
4 MHz).

```cpp
#include <etl.h>
#include <etl/delay.h>

using Led = etl::PinB0;
using Button = etl::PinA1;

int main() {
    Led::setOutput();                       // sbi
    Button::enablePullUp();                 // PINnCTRL: not the output value, as on a classic AVR
    etl::PortC::setBits(0b0101);            // one write to OUTSET, nothing read
    for (;;) {
        Led::set(!Button::test());
        etl::delayMicroseconds<1000>();
    }
}
```

Differences with the classic devices, in the same API:

- `PortX::setBits`, `clearBits`, `toggleBits`, `setOutput(mask)` and `setInput(mask)` are single writes
  to a set, clear or toggle register. `changeBits(mask, value)` reads the output once and toggles the
  bits which differ; the bits of `value` outside `mask` are ignored.
- Pull-up, inversion and input sense are members of the pin (`enablePullUp`, `enableInversion`,
  `setInputSense(etl::InputSense::FallingEdge)`...), which read and write its `PINnCTRL` register.
- A pin which is an input only (PF6 of the AVR128DA48) has no `set`, `clear`, `toggle` or `setOutput`.
- The device headers are generated: `tools/avrxt_devices.json` is the hand-written description,
  `python3 tools/generate_avrxt_headers.py` writes `ETLDevice_*.h`, `gpio_*.h` and `ioports_*.h`, and a
  test fails when they are out of date.

[docs/modern-avr.md](docs/modern-avr.md) holds the study, what was verified and how, and what remains.

Using ETL in your own AVR project
=================================

1. Configure your project to compile with C++23 or later (C++26 is validated in CI).
2. Add the include path `.../ETL/include`.
3. On AVR, add the bundled standard library as a *system* include directory, so that it is searched before the compiler's own C++ directories: `-isystem .../ETL/libstd/include/c++/v1`. ETL headers include standard headers by their standard names (`<memory>`, `<array>`, ...). On a host build, do not add it: ETL then uses the compiler's standard library.

4. Add `#include <etl.h>` in your source file.

Peripheral headers
------------------

`<etl.h>` and `<etl/ioports.h>` give access to everything below. Each function also has its own self-contained header, for the code which needs only one:

| Header | Content |
| --- | --- |
| `<etl/gpio.h>` | `PortN` and `PinXn` classes |
| `<etl/timers.h>` | `TimerN` classes and their interrupt vectors (classic AVR) |
| `<etl/spi.h>` | `SpiMaster`, `SpiPins` (classic AVR except the ATtiny84, and Mock), `SpiSpcr`, `SpiSpdr`, `SpiSpsr` (classic AVR, except the ATtiny84) |
| `<etl/pin_change.h>` | `PinChangeControlRegister`, and `PinChangeIRQn` on the devices where ETL provides them |
| `<etl/uart.h>` | `FrameFormat`, UART pin traits (classic AVR and Mock), `Uart0` / `Uart1` on the devices where ETL provides them |

A header is empty on a target where ETL provides nothing for its function. Interrupt handlers are attached with `<etl/interrupt.h>`.

Analog to digital converter
---------------------------

`etl::Adc<Reference, Resolution, CpuFrequency>` drives the converter in single conversion mode. All its methods are static, and the settings are checked at compile time. By default it uses the AVcc reference, 10 bits and `F_CPU`.

```cpp
using Sensor = etl::Adc<>;
using Thermometer = etl::Adc<etl::AdcReference::Internal1V1, etl::AdcResolution::Bits8>;

Sensor::disableDigitalInput<etl::PinC0>();             // optional, saves power
Sensor::enable();
uint16_t value = Sensor::read<etl::PinC0>();           // blocking

Sensor::select<etl::PinC1>();                          // non-blocking
Sensor::start();
while (!Sensor::ready()) { /* ... */ }
value = Sensor::result();

etl::Interrupt<Sensor::ConversionComplete>::attach<[] { /* Sensor::result() */ }>();
Sensor::enableInterrupt();                             // then sei() and Sensor::start()
Sensor::disable();
```

- Sources are the analog port pins, `AdcInput<N>` (ADCN, e.g. ADC6 and ADC7 of the 32-pin ATmega328P), `AdcBandgap`, `AdcGround` and `AdcTemperature` (not on the ATmega644). Differential inputs and auto triggering are not supported.
- References: `Vcc` and `External` on all devices; `Internal1V1` on the ATmega48/88/168/328, ATmega644 and ATtiny84; `Internal2V56` on the ATmega644 and ATmega32U4. Never select another reference than `External` while a voltage drives the AREF pin.
- The prescaler is the smallest one keeping the ADC clock at most at 200 kHz (10 bits) or 1 MHz (8 bits). A clock outside of the range from 50 kHz to this maximum does not compile.
- `enable()` sets the prescaler: call it again when switching between configurations with different resolutions.
- Discard the first conversion after a reference change, and let the bandgap or temperature sensor settle.

SPI master
----------

`etl::SpiMaster<ClockDivider, Mode, BitOrder>` (`<etl/spi.h>`) drives the hardware SPI peripheral of the ATmega48/88/168/328, ATmega644 and ATmega32U4 as a master. All its methods are static, and the settings are template parameters checked at compile time: the SPI clock is `F_CPU / ClockDivider` (2 to 128, 4 by default), in mode 0, most significant bit first by default.

```cpp
using Spi = etl::SpiMaster<2>;                         // F_CPU / 2, mode 0, MSB first
using Sensor = etl::SpiMaster<16, etl::SpiMode::Mode3>;

Spi::start();                                          // pins and peripheral
etl::PinB1::set();                                     // chip select of the device, any pin: released,
etl::PinB1::setOutput();                               // then made an output
etl::PinB1::clear();                                   // selects the device
uint8_t status = Spi::transfer(0x05);                  // sends a byte, returns the byte received
Spi::write(command, sizeof(command));                  // blocks
Spi::read(answer, sizeof(answer));
etl::PinB1::set();
```

- The pins are those of the device, named by `etl::SpiPins`: `Mosi`, `Miso`, `Sck` and `Ss` (PB3, PB4, PB5 and PB2 on the ATmega328P family; PB5, PB6, PB7 and PB4 on the ATmega644; PB2, PB3, PB1 and PB0 on the ATmega32U4).
- `start()` makes SS an output driven high: an AVR master whose SS pin is an input driven low falls back to slave mode, and a transfer then never ends. SS can be the chip select of a device, or any other output; it must stay an output while the master is started. `SpiMaster` drives no chip select itself.
- Transfers are blocking and use no interrupt. Two `SpiMaster` types with different settings share the peripheral: call `start()` of the one to use before talking to its device.
- The ATtiny84 has no SPI peripheral (its USI is not supported): `<etl/spi.h>` is empty there and defines `ETL_NO_SPI_MASTER`.
- Host tests use `etl::MockSpi` (`include/etl/architecture/spi_Mock.h`): it records the bytes sent, returns injected responses, or passes each byte to a device model (`MockSpi::device`).

Ethernet controller (ENC28J60)
------------------------------

`etl::Enc28j60<ChipSelect, Spi, Mac, Filter>` (`<etl/drivers/enc28j60.h>`) drives a Microchip ENC28J60, a 10BASE-T Ethernet controller behind an SPI bus. It is the first layer of the network support described in [docs/network.md](docs/network.md); there is no IP stack yet.

**The driver has never run on a controller.** It was written from the data sheet (DS39662) and the silicon errata (DS80349), and is tested on the host against a model of the controller written from the same documents (`test/Enc28j60Simu.h`). The AVR builds prove that it compiles and how large it is, nothing more.

```cpp
using Spi = etl::SpiMaster<2>;
using Ethernet = etl::Enc28j60<etl::PinB2, Spi, etl::MacAddress{{0x02, 0x00, 0x00, 0x45, 0x54, 0x4c}}>;

Spi::start();
if (!Ethernet::start()) { /* no controller, or its oscillator or PHY does not answer */ }

if (Ethernet::nextFrame()) {                           // the oldest received frame becomes the current one
    uint8_t header[14];
    Ethernet::receive(0, sizeof(header), header);      // any part of it; Ethernet::peek(offset) for one byte
    uint16_t length = Ethernet::frameLength();
    Ethernet::releaseFrame();
}

if (Ethernet::transmitBegin()) {                       // false while the previous frame is being sent
    Ethernet::transmitWrite(header, sizeof(header));   // as many pieces as needed
    Ethernet::transmitWrite(payload, payloadLength);
    Ethernet::transmitWriteAt(18, &lengthField, 2);    // a field known after the payload
    Ethernet::transmitEnd();                           // returns at once
    auto result = Ethernet::transmitWait();            // Sent, Aborted or TimedOut (500 ms at most)
}
```

- **No frame buffer in SRAM.** The driver keeps 11 bytes of state. Frames stay in the 8 KiB of the controller: 6 KiB of receive ring, 512 bytes of scratch area for the application (`scratchWrite`, `scratchRead`, `scratchPeek`) and one frame being transmitted. It allocates nothing, and its register settings are a table in flash.
- **Nothing waits for ever.** The waits for the oscillator, the PHY and the end of a transmission are bounded and report their failure through the return value. `start()` can be called again, in particular after `fault()` (an impossible packet header in the receive ring).
- **Receive filters.** The controller keeps the frames sent to `Mac` and, by default (`Enc28j60Filter::Ipv6Multicast`), the IPv6 multicast frames: destination `33:33:xx:xx:xx:xx` with the ethertype `0x86DD`, selected by its pattern match filter. Broadcasts (ARP) and nearly every other multicast are dropped by the hardware: that filter compares a checksum of the four bytes, so a frame whose bytes give the same sum passes, and the program checks the destination and the ethertype of the frames it reads. `Enc28j60Filter::AllMulticast` accepts every multicast and broadcast frame instead. Frames with a bad CRC are always dropped.
- **INT line (optional).** `Ethernet::enableInterrupt<Vector>()` attaches a handler which only sets a flag, read with `Ethernet::interruptPending()`; the application configures the external interrupt of the pin (falling edge). Without it, poll `Ethernet::nextFrame()` or `Ethernet::pendingFrames()`. Keep an occasional poll even with the interrupt: the errata sheet says that the flag behind INT is not reliable.
- **Link.** `Ethernet::linkUp()`, and `readPhy` / `writePhy` for the PHY registers. The link is forced to half duplex: the controller does not auto-negotiate, and a partner which does falls back to 10BASE-T half duplex.

Wiring (`examples/avr/enc28j60_echo.cpp` echoes raw frames with this wiring):

| ENC28J60 | ATmega328P | ATmega644P | ATmega32U4 | Notes |
| --- | --- | --- | --- | --- |
| SCK | PB5 | PB7 | PB1 | |
| SI | PB3 (MOSI) | PB5 | PB2 | |
| SO | PB4 (MISO) | PB6 | PB3 | 3.3 V output |
| CS | PB2 (SS) | PB4 | PB0 | any output pin: it is the first template argument |
| INT | PD2 (INT0) | PD2 | PD0 | optional, 3.3 V output |
| RESET | | | | pulled up to 3.3 V: the driver uses the reset command |

- **3.3 V part.** The controller is powered from 3.3 V (3.1 to 3.6 V) and can draw up to about 180 mA while transmitting, more than the 3.3 V regulator of many 5 V boards provides. Its inputs tolerate 5 V, but its outputs (SO, INT) are 3.3 V CMOS levels, below the guaranteed input high level of an AVR running at 5 V (0.6 VCC): use a level translator on these lines as the data sheet shows, or run the AVR at 3.3 V.
- **SPI clock.** Mode 0, at most 20 MHz. The errata sheet asks for at least 8 MHz on the oldest silicon revisions, or the microcontroller clocked from the CLKOUT pin: with a 16 MHz AVR use `SpiMaster<2>`.
- **Limits.** 10BASE-T, half duplex only. Frames of 1514 bytes at most without the CRC (no VLAN tag, no jumbo frame). The checksum and DMA engine of the controller is not used. A frame lost to a late collision is reported as `Aborted` and not sent again. The link state is polled, not signalled by INT. One instance per controller: the state is static.

Displays
--------

`<etl/drivers/gfx/display.hpp>` is the contract shared by display drivers: the `etl::gfx::Display` concept (`selectWindow`, `setPixel`, `fill`, 1 bit blit of a `Bitmask`), implemented by deriving from `etl::gfx::DisplayBase` (CRTP, no virtual call, no storage, drawing clipped to the screen). The origin is the top-left pixel. The color and bitmap types are in `<etl/drivers/gfx/bitmap.hpp>`.

A driver only has to provide `writePixel`; `writeRect` and `writeWindow` are optional, for panel controllers which can do better. No framebuffer is needed:

```cpp
class Panel : public etl::gfx::DisplayBase<Panel, 128, 64> {
public:
    void writePixel(uint16_t x, uint16_t y, uint8_t r, uint8_t g, uint8_t b); // send to the panel
};

constexpr etl::gfx::Bitmask<5, 3> arrow{"  *  "
                                        " *** "
                                        "*****"};

Panel panel;
panel.fill(0, 0, 128, 64, etl::gfx::RGB24{0, 0, 0});
panel.fill(10, 10, etl::gfx::RGB24{255, 0, 0}, arrow);
```

On AVR, a `constexpr` bitmask is still copied to SRAM. `<etl/drivers/gfx/win32gdi.hpp>` implements the same contract in a Windows window.

Text output
-----------

`<charconv>` provides the C++23 integer `std::to_chars` and `std::from_chars` (no floating point). On top of it, `<etl/text_stream.h>` formats text into any type with a `put(char)` member, without heap, virtual call nor stream state:

```cpp
#include <etl/drivers/gfx/text_sink.hpp>
#include <etl/text_stream.h>

using Serial = etl::Uart0<9600, etl::FrameFormat::_8N1, char>;
etl::TextStream<etl::UartSink<Serial>> log;                // diagnostics, in the role of std::clog

Panel panel;                                               // any etl::gfx::Display, see above
etl::TextStream screen{etl::gfx::DisplayTextSink<Panel>{panel}};

Serial::start();
sei();                                                     // Uart0::write waits for its interrupt
log << "ADC " << value << " 0x" << etl::hex(value) << '\n';
screen.sink().moveTo(0, 8);
screen << "ready";
```

- This is deliberately not `std::ostream` / `std::cout`. Those names carry a large contract (`ios_base` state, locales, `streambuf`, manipulators) that this facility does not meet, and a partial class under a standard name would break code expecting it. The stream and its sinks are therefore in `namespace etl`, no `<ostream>` nor `<iostream>` header is provided, and only `<charconv>` adds to `std`. There are no global stream objects: the program declares the ones it needs, with its own USART settings.
- As with `std::ostream` defaults, `char`, `signed char` and `unsigned char` (so `uint8_t`) are printed as characters: write `+value` for a number. `bool` prints `0` or `1`. `etl::hex` and `etl::bin` select the base of one value. Floating point and non-text pointers do not compile.
- To print your own type, write `template <typename Sink> etl::TextStream<Sink> &operator<<(etl::TextStream<Sink> &, const Type &)`.
- `UartSink` works with `Uart0` / `Uart1`, which exist on the ATmega328P and ATmega644. `write` blocks while the queue is full, so do not use it with interrupts disabled or from an interrupt handler.
- `DisplayTextSink` draws 6x8 opaque cells with a 5x7 ASCII font (475 bytes, kept in flash on AVR). Lines wrap; there is no scrolling, text returns to the top after the last line.

Interrupts
----------

Interrupt handlers are attached to the vectors that the device headers declare on each peripheral, without macros:

```cpp
static volatile uint8_t ticks;

static void onOverflow() { ticks = ticks + 1; }

[[gnu::naked]] void onCompareMatchB() {        // saves what it uses and ends with reti
    asm volatile("sbi %0, 0\n\treti" :: "I"(_SFR_IO_ADDR(GPIOR0)));
}

int main() {
    etl::Interrupt<etl::Timer0::Overflow>::attach<onOverflow>();
    etl::Interrupt<etl::Timer0::CompareMatchA>::attach<[] { /* ... */ }, etl::IsrKind::NonBlocking>();
    etl::Interrupt<etl::Timer0::CompareMatchB>::attach<onCompareMatchB, etl::IsrKind::Naked>();
    etl::Interrupt<etl::PinChangeIRQ0::Trigger>::attach<[] { /* ... */ }>();
    // ... enable the interrupt sources, then sei()
}
```

- `attach()` binds the handler at link time and generates no code: the vector is installed as soon as the program contains the call. It does not enable the interrupt source.
- `IsrKind::Blocking` (default) and `IsrKind::NonBlocking` match avr-libc `ISR()` and `ISR_NOBLOCK`. A lambda, or a `static` or `inline` function, is inlined into the interrupt code, which is then identical to an `ISR()` with the same body (checked by CI). A function with external linkage is called, as from an `ISR()`.
- `IsrKind::Naked` reaches a `[[gnu::naked]]` function through one jump from the vector.
- Attaching the same handler from several source files is fine. Attaching another handler, or defining an avr-libc `ISR()`, for the same vector is a build error (`symbol '__vector_16' is already defined` or `multiple definition of '__vector_16'`).
- Vector names: `TimerN::Overflow`, `TimerN::CompareMatchA`/`B`/`C`/`D`, `TimerN::Capture`, `PinChangeIRQN::Trigger`. Any other vector can be named with `etl::InterruptVector<USART_RX_vect_num>`.
- On the host, `Interrupt<V>::raise()` runs the attached handler, so that handlers can be unit-tested.

The hardware UART drivers (`Uart0`, and `Uart1` on the ATmega644) use the same mechanism: `start()` attaches their handlers, so a program that does not start a UART keeps the USART vectors free for its own handlers.

ETL is header-only and can be included from any number of translation units.

`<new>` only declares the global `operator new` / `operator delete`: they are defined by the ETL runtime, `libstd/src/runtime`. For the header-only `etl` CMake target on AVR, they allocate from `etl::FreeStore`, and an allocation failure calls `std::terminate` (`new (std::nothrow)` returns `nullptr`). They are weak definitions: to use your own allocator, define these functions in one of your source files, and they take precedence. The free store is set up on its first use, so a program that never allocates pays nothing for it.

Without CMake, add to your sources the `.cpp` files of `libstd/src/runtime`, and those of `libstd/src/platform` except `allocation.cpp`.

If your project uses the freestore helpers, ETL provides:

```
etl::FreeStore::GetMemorySize()
etl::FreeStore::GetMemoryFragmentation()
etl::FreeStore::GetFreeMemory()
```

An optional freestore trace log can be activated by defining `ETL_FREESTORE_LOG_DEPTH` before including `etl.h`:

```
#define ETL_FREESTORE_LOG_DEPTH 64
#include <etl.h>
```

This exposes:

```
uint8_t etl::FreeStore::FreeStoreDebugTrace::log_counter;
Operation etl::FreeStore::FreeStoreDebugTrace::log_operation[];
void* etl::FreeStore::FreeStoreDebugTrace::log_address[];
```

Flashing with avrdude
=====================

Once you have built a `.hex` file, a typical flashing command looks like:

```sh
avrdude -c <programmer> -p <mcu> -U flash:w:build-avr/etl_avr_smoke.hex:i
```

[docs/programming.md](docs/programming.md) covers production flows: programming interfaces and tools,
fuses and lock bits kept in the ELF, traceability, debugging, and the `flash` / `verify` / `production`
CMake targets of [cmake/AVRProgramming.cmake](cmake/AVRProgramming.cmake).

Modern AVR devices (tinyAVR 0/1/2, AVR Dx/Ex): two pilots have [GPIO only](#tinyavr-and-avr-dx-gpio-only);
[docs/modern-avr.md](docs/modern-avr.md) holds the study and the remaining work.

There is no network support yet: [docs/network.md](docs/network.md) scopes an ENC28J60 driver, a minimal
IPv6 stack and an AVR profile of stdnet ([#153](https://github.com/ambroise-leclerc/ETL/issues/153)).
  
