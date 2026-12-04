# Copilot instructions for ETL

## Build and test

- The repository is header-only; the default CMake flow builds the host-side tests:
  - `cmake -S . -B build`
  - `cmake --build build`
- Run the full suite with `ctest --test-dir build --output-on-failure` or `./build/TestsETL`
- List the Mock architecture scenarios with `./build/TestsETL --list-tests`
- Run some of them by tag, title or title prefix, for example:
  - `./build/TestsETL '[GPIO]'`
  - `./build/TestsETL 'Interrupt*'`
- Run the libstd suites with `ctest --test-dir build -L libstd`
- AVR smoke builds use the dedicated toolchain file:
  - `cmake -S . -B build-avr -DCMAKE_TOOLCHAIN_FILE=cmake/avr-gcc-toolchain.cmake -DETL_BUILD_HOST_TESTS=OFF -DETL_BUILD_AVR_SMOKE=ON -DETL_AVR_MCU=atmega328p -DETL_AVR_F_CPU=16000000UL`
  - `cmake --build build-avr`
- The repository targets **C++23 everywhere** and is also validated in **C++26** (`-DETL_CXX_STANDARD=26`). Current documented floors are **CMake 3.25+**, **host GCC 13+ / Clang 18+**, and **AVR GCC 14.2+** for the AVR smoke path.
- CI is GitHub Actions in `.github/workflows/ci.yml`: host matrix, sanitizers, clang-tidy, coverage and AVR builds.
- `CMakePresets.json` provides `host`, `host-cxx26`, `host-sanitize`, `host-coverage`, `avr` and `avr-cxx26`.
- Static analysis is `clang-tidy` with `.clang-tidy` (gated in CI). Formatting is controlled by `.clang-format`.

## High-level architecture

- `include/etl/` is the main product. `include/etl.h` is the umbrella header, and the library is designed as a header-only embedded template library for AVR-class microcontrollers.
- `include/etl/ioports.h` is the target-selection layer. It chooses an implementation from `include/etl/architecture/` based on preprocessor macros such as `__AVR_*__`, `__ESP_*__`, or `__Mock_Mock__`.
- The core API is built around static port/pin types instead of runtime objects. `PortN` and `PinN` classes expose operations like `set`, `clear`, `setOutput`, and `changeBits`, plus compile-time metadata like `Pin::Port`, `Pin::bit()`, and `Pin::bitmask()`. The README's RGB LED examples reflect this compile-time composition model.
- `libstd/include/` is ETL's bundled standard-library subset for targets that do not provide a usable C++ standard library. ETL code uses the `ETLSTD` namespace alias so the same headers can work with host `std` or bundled `etlstd`.
- `libstd/readme.md` defines a support policy for bundled headers: some are **supported**, some are **experimental**, and some remain **placeholder** headers. Do not assume every header under `libstd/include/` is equally mature.
- `CMakeLists.txt` now separates the host test runner from the AVR smoke build. The AVR path is a compile/link validation target, not a flashed firmware application.
- Host-side tests run against the mock architecture in `include/etl/architecture/MockCore.h` and `test/MockDevice.h`. `Device::yield()` is the central simulation step: it flushes staged register writes, applies `Device::pragma("BitLink" ...)` wiring, and dispatches pin-change callbacks.

## Key repository conventions

- New test files are not auto-discovered. Add them to `ETL_TESTS` in `CMakeLists.txt` (compiled into `TestsETL`), or register a libstd suite with `etl_add_libstd_isolated_test`.
- Tests are BDD scenarios on the internal harness (`test/libstd_harness/bdd.h`: `bdd::scenario`, `given`, `when`, `then`, `require`), without external framework or macro; `test/libstd_harness/main.cpp` provides `main`.
- Tests that exercise GPIO, ports, or interrupts usually define `__Mock_Mock__` before including ETL headers so `ioports.h` resolves to the mock backend.
- Tests of the bundled standard-library subset are isolated executables (`-ffreestanding -nostdinc++`) which include the standard headers by their standard names (see `libstd/readme.md`).
- Consumers need both the repository root and `include/` on their include path because ETL headers refer to bundled headers with `libstd/include/...` paths.
- Because the repository baseline is now C++23, update docs, tests, and examples consistently when changing standard requirements; avoid leaving mixed C++14/C++17/C++23 claims behind.
- In the mock backend, many port and pin helpers call `Device::yield()` internally. Preserve that yield-driven flow in tests and mock-oriented code instead of bypassing it with direct register mutation unless the test is intentionally inspecting raw register state.
