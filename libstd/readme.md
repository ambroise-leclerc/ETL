C++ Standard Library for ETL
============================


A bundled standard-library subset for ETL.

**ETL** is a header only template library geared towards the size and performance constraints of embedded applications. The repository now targets a **C++23** baseline, but AVR environments still benefit from a bundled standard-library subset that covers the facilities ETL actually uses on embedded targets.

When ETL is consumed from another build system on AVR, add `include/` to the compiler include path and `libstd/include/c++/v1` as a system include directory (`-isystem`), so that it is searched before the compiler's own C++ directories. ETL headers include standard headers by their standard names; on a host build, do not add the canonical root and ETL uses the compiler's standard library.

Layout
======

The canonical standard headers live in `libstd/include/c++/v1/` and their reserved implementation headers in `libstd/include/c++/v1/__etl/`. The former `libstd/include/<header>` paths remain for release 0.2 as generated wrappers that emit a deprecation warning and include the canonical header; they are removed in release 0.3. Regenerate them with `python3 tools/generate_libstd_compat_headers.py`; the `libstd-compat-headers` CTest runs the same script with `--check` and fails on missing, extra or stale wrappers.

The canonical headers declare their facilities directly in `std` (the former `ETLSTD` macro survives only as a deprecated alias set by the legacy wrappers, through `libstd/include/c++/compat/etlstd.h`). They therefore cannot be compiled next to the host standard library: their suites under `test/libstd/`, and `test/CircularBuffer.cpp`, are isolated test executables (see below). `libstd-source-policy` (`tools/check_libstd_namespace.py`, self-tested by `libstd-source-policy-self-test`) rejects `ETLSTD`/`etlstd`, `namespace etlstd` and `<libstd/include/...>` includes in `libstd/include/c++`, `include/`, `examples/` and `test/`, except for the 0.2 compatibility files listed in `tools/libstd_source_policy_allowlist.txt` (stale entries fail; the allowlist becomes empty when 0.3 removes the bridge), and `libstd-header-*` compile `<array>`, `<memory>` and `<tuple>` with `-nostdinc++` against the canonical include root only.

Using it, and migrating
=======================

Platform hooks: [platform.md](platform.md). Toolchain requirements: [toolchain.md](toolchain.md).

See the README of the repository: [ETLStd CMake package](../README.md#etlstd-cmake-package), [direct `avr-g++` use](../README.md#using-etlstd-without-cmake), [migration from `ETLSTD` and `<libstd/include/X>`](../README.md#migrating-from-01-to-02-and-03) and [troubleshooting](../README.md#troubleshooting). Both profiles, `ETL::StdMinimal` and `ETL::StdFull`, are built for the [supported AVR devices](../README.md#supported-avr-devices).

Support policy
==============

The bundled `libstd` surface is intentionally smaller than the hosted standard library. Headers in this directory fall into three categories:

| Status | Meaning |
| --- | --- |
| **Supported** | ETL relies on this header directly, it is part of the maintained embedded subset, and it should have active tests or compile validation. |
| **Experimental** | The header is being developed as an embedded-oriented subset, but the API and behavioral contract are still narrower or less stable than the hosted standard library. |
| **Placeholder** | The header exists for roadmap or compatibility reasons but should not be treated as part of the supported ETL surface yet. |

Current classification:

| Header family | Status | Notes |
| --- | --- | --- |
| `memory`, `utility`, `type_traits`, `cstddef`, `cstdint`, `limits`, `ratio`, `chrono`, `iterator`, `array`, `bitset`, `charconv`, `string`, `vector`, `functional`, `queue`, `string_view`, `exception`, `stdexcept`, `initializer_list`, `new`, `tuple`, `bit`, `compare`, `concepts`, `cstdarg`, `cstdlib` (freestanding part), `version`, `typeinfo`, `source_location`, `coroutine`, `atomic`, `thread`, `random`, `span`, `optional`, `inplace_vector` (C++26) | Supported | These headers are part of the maintained embedded subset and are expected to stay usable under the current C++23 baseline. |

`<version>` defines the feature-test macros of complete facilities only. `<cstdlib>` provides the freestanding part: `size_t`, `NULL` and the termination functions. On AVR, a `stdlib.h` wrapper next to the canonical headers declares `abort` `noexcept` and adds `_Exit`, `quick_exit` and `at_quick_exit`, which the runtime defines. The runtime also replaces the `abort` of avr-libc, which runs the `atexit` functions and the static destructors.

`exit` destroys the static objects and calls the `atexit` functions in one order, the reverse of the end of their construction and of their registration. avr-libc runs every `atexit` function first: the runtime replaces its `atexit` and defines `__cxa_atexit`, and the profiles compile with `-fuse-cxa-atexit`, so that each static object with a non-trivial destructor registers when its construction ends. A registration takes memory from the allocation hook of the [platform](platform.md): 4 bytes for an `atexit` function and 8 for a static object, plus the 2 of `malloc`. When there is none left, `atexit` returns a non-zero value; a static object which cannot register calls `std::terminate`, rather than escape its destruction silently. A program whose allocation hook gives no memory therefore opts out, as follows. As it allocates, `atexit` must not be called from an interrupt handler (`at_quick_exit`, which does not allocate, may be). A program which never leaves `main` can opt out: with CMake, `set_target_properties(app PROPERTIES ETL_STD_NO_CXA_ATEXIT ON)` (an option added to the target would precede that of the profile, which wins); in a direct command, leave `-fuse-cxa-atexit` out. Its static objects then register nothing, and `exit` runs their destructors after every `atexit` function, as avr-libc does.

`<type_traits>` and `<ratio>` follow C++23. Traits that only the compiler can answer are declared when it has the builtin, with their feature-test macro: `is_implicit_lifetime` needs GCC 16 or a recent Clang (every supported AVR GCC has it), and Clang has neither `is_corresponding_member` nor `is_pointer_interconvertible_with_class`. `<ratio>` declares the SI prefixes that a 64-bit `intmax_t` represents (`atto` to `exa`). The piecewise constructor of `pair`, declared by `<utility>`, is defined by `<tuple>`. `<array>` provides the tuple interface (`get`, `tuple_size`, `tuple_element`).

`<tuple>`, `<functional>` and `<memory>` follow C++23, with this exception: `__cpp_lib_boyer_moore_searcher` is not defined although `default_searcher` is provided. The placeholders go up to `_10`. `<memory>` includes `<new>`.

Shared ownership (`shared_ptr`, `weak_ptr`, `enable_shared_from_this`, `owner_less` and the creation, cast and deleter functions) follows C++23 and allocates (full profile use). `atomic<shared_ptr>`, the deprecated atomic access functions, the stream inserter, `out_ptr` and `inout_ptr` are not provided. The reference counts use the compiler `__atomic_*` builtins; on AVR they are updated with the interrupts masked (the inline critical section of `<atomic>`, not the replaceable platform hooks), so nothing is lock-free. A count which would overflow calls `std::terminate`.

`<vector>` follows C++23 and allocates, without the `vector<bool>` specialization (declared, never defined) nor `std::pmr`. `max_size()` keeps sizes in bytes within `ptrdiff_t` (32767 bytes on AVR).

Migrating from the former subset: `shared_ptr::unique()` is gone (use `use_count() == 1`), `reset(nullptr)` no longer compiles (use `reset()`), a `shared_ptr` built from a null raw pointer owns it (`use_count()` is 1), vector iterators are no longer raw pointers, growth copies the elements whose move may throw and starts at the needed size instead of `etl::Device::defaultBufferSize`, and `<vector>` no longer includes `<etl/ETLDevice.h>`.

`<inplace_vector>` (C++26) never allocates. The functions which the draft marks freestanding-deleted are provided: without exceptions, exceeding the capacity or `at()` out of range calls `std::terminate`, so that code which must go on uses `try_push_back` or `try_emplace_back`. A constant expression accepts the element types which are trivially default constructible and trivially destructible; the others need the trivial unions of C++26, and `__cpp_lib_constexpr_inplace_vector` is only defined with them.

`<optional>` provides the C++23 `optional` with its monadic operations, and in C++26 its range support and `optional<T&>`. `value()` throws `bad_optional_access` with exceptions; without them it is deleted, as a freestanding implementation may do, so that the minimal profile uses `has_value()`, `operator*` or `value_or`. `optional` is not formattable: there is no `<format>`.

`<iterator>` follows C++23, without the stream iterators, which are not freestanding.

`<ranges>` follows C++23, without the stream views, with these exceptions: there are no integer-class types, so the difference type of `iota_view` over a 64-bit type and of `cartesian_product_view` is `long long`. `__cpp_lib_ranges` and the macros of the individual views are defined. `lazy_split_view` and `cartesian_product_view` follow the resolutions of LWG 4249 and LWG 3777, which the ledger lists among its defect reports.

`<algorithm>` provides the C++23 `std` and `std::ranges` algorithms, without the execution policies. Nothing allocates: `stable_sort` and `inplace_merge` merge in place (O(N log^2 N) and O(N log N) comparisons) and `stable_partition` partitions by rotations. `shuffle` and `sample` draw unbiased indices from the generator. `std::random_shuffle`, removed in C++17, is gone. `<numeric>` is not provided.

`<atomic>` follows C++23. The `atomic_signed_lock_free` and `atomic_unsigned_lock_free` aliases, optional in a freestanding implementation, are not provided, and neither are the deprecated `atomic_init` and `ATOMIC_VAR_INIT`.

* **AVR**: there is no `libatomic` and no object is lock-free (`ATOMIC_*_LOCK_FREE` is 0, `is_always_lock_free` and `is_lock_free()` are false). Loads and stores of one byte are single instructions; every other operation saves `SREG`, executes `cli`, operates and restores `SREG`, so that sections nest and interrupts stay masked if they already were. Interrupts are masked for a time proportional to the size of the object, and floating-point arithmetic runs inside the section. This protects the main program and its interrupt handlers from each other, nothing else (not a DMA controller). The memory orders only constrain the compiler.
* **Other targets** use the compiler `__atomic_*` builtins. An object which is not lock-free there needs `libatomic` at link time.
* **Waiting**: `wait()` polls the value on every target and `notify_one()` / `notify_all()` do nothing. On AVR, without threads, only an interrupt handler can change the value: `wait()` never returns if it is called with the interrupts masked, or from a handler that the writer cannot preempt. It does not sleep the CPU.
* **Padding bits** take no part in `compare_exchange` and `wait` with GCC, hence on AVR. A host Clang without `__builtin_clear_padding`, such as Clang 18, only clears the padding of the x87 `long double`: for a class type with padding every byte is compared there, so `compare_exchange` may fail, and `wait` return, although the value representation is unchanged. Give the padding a name and a value, or use a compiler which has the builtin. `atomic_ref` also rejects a cv-qualified value type.

`<new>`, `<typeinfo>` and `<exception>` follow the Itanium C++ ABI as GCC uses it: in the full profile, ETLStd provides the exception propagation, the RTTI and the throwing language operations ([`src/abi`](src/abi)); [avr-exceptions.md](../docs/avr-exceptions.md) gives the limits of exceptions on AVR. Without exceptions, a failing throwing `operator new` and `throw_with_nested` call `std::terminate`, and every `exception_ptr` is null. `std::exception` holds no message and has no constructor from a string. `<stdexcept>` follows C++23: `logic_error`, `runtime_error` and their derived classes copy the string they are given, into memory of `operator new` which the copies of the exception share; their constructors from a `std::string` are in the runtime, like the others. The exceptions which the library itself throws (`out_of_range` from `at()`, `length_error`...) carry a string literal and allocate nothing. `<source_location>` strings occupy SRAM on AVR. The conformance ledger gives the status of each entity.

`<charconv>` provides the integer `to_chars` / `from_chars` with their whole C++23 contract (`constexpr`, `__cpp_lib_constexpr_charconv`), `to_chars_result` and `from_chars_result`. The floating-point overloads and `chars_format` are not provided, and `__cpp_lib_to_chars` is not defined. `std::errc` is complete and declared by `<charconv>`; there is no `<system_error>` header. Enumerators whose POSIX macro avr-libc lacks have implementation values. `<charconv>` and the headers added with it or later have no deprecated `<libstd/include/...>` wrapper.

There is no `<ostream>` nor `<iostream>`: a small subset would not meet the contract of the standard classes. Text output is the ETL facility [`etl::TextStream`](../README.md#text-output), in `namespace etl`.

Any header not present in the classification table above should be treated as non-contractual until it is added and given a status.

The goal of this library is a complete standard library for ETL's targets, C++ runtime included. It is not complete yet. It primarily covers the following families of facilities:

- `new`, `delete`, `new[]`, `delete[]`, placement new and delete operators
- a Freestore implementation used by the new and delete operators.
- `std::move` and `std::forward` needed for xvalue support, move semantics and perfect forwarding.
- `std::unique_ptr` and `std::make_unique`
- `<type_traits>`
- `<cstddef>`
- `<functional>`
- `<iterator>`
- `<initializer_list>`
- `<utility>`
- `<array>`
- `<exception>`
- `<string_view>`
- `<string>`

`<array>`, `<bitset>`, `<string_view>` and `<string>` follow C++23. Their failed checks throw; without exceptions they call `std::terminate`. For `array<T, 0>`, `operator[]`, `front()` and `back()` report an out of range error. The hosted parts are absent: stream operators, `getline`, the numeric conversions (`stoi`, `to_string`...) and `std::pmr`.

* `<queue>` has no default container, since there is no `<deque>`: name one, such as `etl::CircularBuffer<T, N>`. `priority_queue` is not provided.
* `<string>` follows C++23, with allocators which have a class-type pointer or no default constructor, and defines `__cpp_lib_string_udls`. It allocates (full profile use): there is no small-string optimization, an empty string owns no memory, and a failed allocation or an excessive length leaves the string unchanged. `max_size()` is 32766 `char` on AVR.
* `char_traits` is defined for the five character types only. Its `off_type`, `pos_type` and `state_type` are `std::streamoff`, `std::fpos<std::mbstate_t>` and `std::mbstate_t`, which `<string_view>` and `<string>` declare: there is no `<ios>`, `<iosfwd>` nor `<cwchar>`. avr-libc has no multibyte conversion, so `mbstate_t` holds nothing there.
* `<string_view>` and `<string>` no longer include `<etl/ioports.h>`: include it where `etl::Device` is used.

Migrating from the former subset: the classes of `<stdexcept>` no longer have a default constructor, and copy their message; `string::view()` is gone (the string converts to `string_view`), `array::elems` has a reserved name, `substr` and `copy` throw `out_of_range` for a position past the end, a default `string_view` has a null `data()`, and `bitset::set` / `reset` / `flip` check their position.

`<chrono>` provides the C++23 durations, time points, their traits, arithmetic, comparisons, `duration_cast`, `time_point_cast`, `floor`, `ceil`, `round`, `abs`, `is_clock` and the duration literals (`__cpp_lib_chrono_udls`). The calendar, the time zones, `hh_mm_ss`, formatting, stream input and output, `system_clock` and `high_resolution_clock` are not provided, and `__cpp_lib_chrono` is not defined.

**Timing services** need a platform clock. Define `ETLSTD_CLOCK_FREQUENCY`, its ticks per second, for the whole program (the same value in every translation unit), and the three clock hooks of [platform.md](platform.md). `std::chrono::steady_clock` (period `ratio<1, ETLSTD_CLOCK_FREQUENCY>`) and `std::this_thread::sleep_for` are then declared, with `include/` on the include path; without the macro they do not exist and using them does not compile. Nothing else of `<thread>` is provided. `sleep_for` returns at once for a non-positive duration, otherwise it rounds up to ticks and sleeps through `etlstd_sleep_ticks`; it never uses `etl::Device`. A hook which cannot sleep, or another `etlstd_ticks_per_second()`, calls `std::terminate`. `now()` extends the 32-bit tick count in software: call it at least once every 2^32 ticks, or periods are lost (the clock never goes backwards).

`<random>` provides `uniform_int_distribution` only, unbiased (rejection sampling), usable with any uniform random bit generator. No standard engine is provided, hence no `default_random_engine`. The xorshift generator is the ETL facility `etl::xorshift32_engine` of `<etl/random.h>`.

`floor`, `ceil` and `round` give the nearest bound of an integral destination for a count beyond it (`floor` of a value below every destination value, and `ceil` above, have no exact answer and give the bound too). This holds for periods which are multiples of one another; between other ratios, a count near the limits of the representation may still overflow. `floor` and `ceil` to `float` or `double` give the adjacent representable value.

The integer duration literals diverge from N4950: they are literal operator templates (`template <char...>`), as in libstdc++, so that a literal which does not fit is rejected. The declared `operator""s(unsigned long long)` and its five siblings do not exist: beware that a direct call such as `operator""s(1ULL)` still compiles, selects the `long double` overload and gives a floating duration. Write `seconds(n)` for a computed count.

Migrating from the former subset:

* Direct calls of the integer literal operators become constructions: `operator""ms(n)` is `milliseconds(n)`.
* `std::xorshift32_engine` and `std::default_random_engine` become `etl::xorshift32_engine` (`#include <etl/random.h>`); there is no `std` alias. `uniform_int_distribution` draws other sequences than before.
* The predefined durations are signed (`seconds::rep` was `uint32_t`) and `duration` is no longer implicitly constructible from a count: write `milliseconds(n)`.
* `sleep_for` no longer calls `etl::Device::delayTicks` and `std::this_thread::clock_cycles` is gone: either configure the clock, or use `etl::delayMicroseconds<N>()` of `<etl/delay.h>` for a fixed busy wait, as the ETL drivers do.


C++23 freestanding conformance ledger
=====================================

`libstd/conformance/cxx23-freestanding.yml` is the source of truth for conformance claims. The support table above only describes what ETL maintains: **it is not a conformance claim**. The file uses the JSON subset of YAML, so the checker needs no third-party module.

The baseline is WG21 N4950 and P1642R11, with the C++23 defect reports accepted by 2026-07-22 (`metadata` records the references and the freeze date). `mandatory` lists every freestanding obligation of that baseline; `extensions` lists what ETL provides beyond it and never counts toward mandatory coverage.

| Field | Content |
| --- | --- |
| `id` | Stable identifier, `fs.<header>.<entity>` (`ext.` for extensions). |
| `header` | Standard header, such as `<type_traits>`. |
| `entity` | Entity or overload group. A class entry covers its whole public contract; a function entry covers all its freestanding overloads. |
| `status` | `missing` (nothing provided), `partial` (provided, incomplete or not audited), `implemented` (complete, evidence incomplete), `verified` (complete and tested). |
| `profile` | `minimal`, `full` or `both`. A mandatory entity must cover both profiles, with `both` or two records. |
| `feature_test_macro` | `{name, value}` with the N4950 value, or `null` with a `No feature-test macro:` justification in `notes`. |
| `source_paths`, `test_paths` | Repository-relative files. Both must be non-empty for `verified`. |
| `notes` | Free text, never empty. |
| `api_matrix` | Optional: status of each group of members of a class. A `verified` record needs every group `verified`. |
| `minimum_avr_gcc` | Optional: the oldest AVR GCC with which the entity meets its contract, such as `"17"`, when the oldest supported one (16.1) does not. Such a record blocks the release gate. |
| `normative_reference` | Document, section and URL. |

```sh
python3 tools/check_libstd_conformance.py               # schema, duplicates, paths, verification evidence
python3 tools/check_libstd_conformance.py --self-test   # checker fixtures and inventory guards
python3 tools/check_libstd_conformance.py --release-1.0 # release gate
cmake --build build --target check-libstd-conformance
ctest --test-dir build -R libstd-conformance
```

Without the option, incomplete records are allowed; a `verified` record without its source or test files is not. **1.0 release rule:** no 1.0 release until `--release-1.0` succeeds, that is every mandatory record, in every profile, is `verified` with the oldest supported AVR GCC, 16.1 ([toolchain.md](toolchain.md)). A record which is complete only with a newer compiler (`minimum_avr_gcc`) blocks the release until the floor is raised to that compiler. The gate succeeds since the floor is 16.1, and CI runs it, with the self-test: a mandatory record which stops being `verified` fails the build.

The checker validates declared evidence, not C++ semantics: set `verified` only after checking the whole contract of the entry. Changing the mandatory inventory (identifiers, entities, profiles or macros) also requires updating the guards in `tools/test_libstd_conformance.py`.

C compatibility headers
=======================

`<cassert>`, `<cctype>`, `<cerrno>`, `<cfenv>`, `<cfloat>`, `<climits>`, `<clocale>`, `<cstddef>` and `<cstdint>` include the C header once, at global scope, and import the names C++ requires in `std`. `libstd-c-header-*` compile each of them alone and in both C / C++ inclusion orders; AVR builds compile the same files for both profiles.

What avr-libc does not provide stays absent: there is no floating-point environment (`<cfenv>` then declares nothing), `struct lconv` is incomplete, and its `<locale.h>` lacks `extern "C"` (a `locale.h` wrapper next to the canonical headers adds it). The headers add the `errno` and `long long` limit macros that C++ requires and the AVR toolchain lacks.

Isolated test executables
=========================

Suites that exercise the canonical headers are built as standalone executables with `-std=c++23` (or `-std=c++26` with `-DETL_CXX_STANDARD=26`) `-ffreestanding -nostdinc++`, the canonical include root `libstd/include/c++/v1` and no Threads or host C++ headers. `ctest -L libstd` runs every `libstd` test; the executables are named `libstd-isolated-<name>`.

To add a suite:

1. Write `test/libstd/<name>.cpp`. Include `"../libstd_harness/bdd.h"` (BDD scenarios, see the repository README), then the standard headers by their standard names (`<array>`, ...), and use `using namespace std;`.
2. Declare scenarios with `bdd::scenario` and check with `bdd::require`. The underlying `harness.h` also offers the flat `TEST_CASE("title")`, `CHECK(expr)`, `CHECK_EQ(a, b)` and `CHECK_THROWS_AS(expr, Type)`, which the suites shared with the AVR simulator use. Failures print `file:line` on stderr and the executable exits non-zero. An unexpected exception fails the current test at its declaration location; the remaining tests still run and the final summary is printed.
3. Register it in `CMakeLists.txt` with `etl_add_libstd_isolated_test(<name> test/libstd/<name>.cpp)`.

`harness.h` is the single test core of the repository: `TestsETL` uses it too, next to the host standard library.

`libstd-isolated-failing-fixture` and `libstd-isolated-failing-scenarios` fail on purpose (`WILL_FAIL`) to check that failures reach the exit status; `bdd-diagnostic-*` check their diagnostics and `bdd-selftest` the isolation of sibling branches. `test/libstd_harness/stubs/etl/` replaces the Mock device for `<thread>` (delays are only logged); the executables still link the host runtime (exceptions) until runtime archives land separately.

Some libstd gaps show in the suites, which work around them without dropping an assertion: there is no `std::to_string` (the tuple suite formats its integers); there is no `<cstring>` (`<string.h>` is used).
