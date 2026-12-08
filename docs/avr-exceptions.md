# Why C++ exceptions do not work on AVR

Diagnosis of [#188](https://github.com/ambroise-leclerc/ETL/issues/188). The defect is in GCC, not in ETL: the
program below fails without any ETL code.

GCC 15 fixed it ([PR 117681](https://gcc.gnu.org/bugzilla/show_bug.cgi?id=117681), committed to remove a build
warning); the `releases/gcc-14` branch, up to 14.4.0, does not have the fix.

Observed with the modern-avr GCC 14.2.0 toolchain (the pinned one which provides `libsupc++`) on a simulated
ATmega328P (simavr 1.6), not on hardware. The source references are those of GCC 14.3.0.

## Cause

AVR uses the setjmp/longjmp (SjLj) exception scheme. Its unwinder keeps pointers in `_Unwind_Word`, whose width is
given by the target hook `TARGET_UNWIND_WORD_MODE`. The AVR back end does not define it, so the default applies: the
mode of a register, 8 bits. `sizeof(_Unwind_Word)` is 1 while a pointer is 2 bytes wide.

Two pointers are therefore truncated:

1. **The handler frame is never recognised.** The first unwinding pass stores the address of the frame which has the
   handler in `_Unwind_Exception::private_2`, an `_Unwind_Word`. The second pass compares it with the full address
   (`libgcc/unwind.inc`, `uw_identify_context (context) == exc->private_2`). No frame matches.
2. **The handler receives a wrong exception.** The personality routine passes the address of the exception to the
   landing pad in `_Unwind_Word data[0]`. The compiled landing pad reads one byte and sign-extends it:

   ```asm
   ldd r24, Y+5          ; low byte of the pointer only
   mov r0, r24
   add r0, r0
   sbc r25, r25          ; the high byte is made from the sign bit
   ...
   call __cxa_begin_catch
   ```

   A cleanup passes the same value to `_Unwind_SjLj_Resume`.

## Evidence

The reproducer:

```cpp
#include <avr/interrupt.h>
#include <avr/io.h>
#include <avr/sleep.h>

// GPIOR0 is declared as the simavr console (see test/avr/sim_mcu.c)
static void put(const char *s) {
    while (*s)
        GPIOR0 = *s++;
    GPIOR0 = '\r';
}

[[gnu::noinline]] void thrower() {
    put("throwing");
    throw 42;
}

int main() {
    try {
        thrower();
    } catch (int value) {
        put(value == 42 ? "caught 42" : "caught a wrong value");
    }
    put("end");
    cli();
    sleep_mode();
}
```

Saved as `eh.cpp` and built from the root of this repository, with the exception tables moved to `.data` (see
[below](#a-second-obstacle-the-exception-tables)); `$SIMAVR` is the directory of the simavr headers, `/usr/include/simavr`
on Debian and Ubuntu:

```sh
avr-g++ -mmcu=atmega328p -nostartfiles -nostdlib -Wl,--verbose -o /dev/null 2>/dev/null |
    sed -n '/^====/,/^====/p' | sed '1d;$d' |
    sed 's/_edata = \. ;/*(.gcc_except_table .gcc_except_table.*)\n    _edata = . ;/' > eh.ld
avr-gcc -mmcu=atmega328p -Os -DF_CPU=16000000UL -DETL_SIM_MCU='"atmega328p"' -I$SIMAVR -c test/avr/sim_mcu.c
avr-g++ -mmcu=atmega328p -Os -fexceptions -ffunction-sections -fdata-sections eh.cpp sim_mcu.o -lsupc++ -o eh.elf \
    -Wl,--gc-sections -Wl,--undefined=_mmcu -Wl,--section-start=.mmcu=0x910000 -Wl,-T,eh.ld
simavr -m atmega328p -f 16000000 eh.elf
```

It prints `throwing` and never stops. Wrapping `__gxx_personality_sj0` (`-Wl,--wrap`) to log its calls shows:

| Pass | `actions` received | Result |
|---|---|---|
| search | `_UA_SEARCH_PHASE` (1) | `_URC_HANDLER_FOUND` (6) |
| cleanup, same frame | `_UA_CLEANUP_PHASE` (2), without `_UA_HANDLER_FRAME` (4) | `_URC_CONTINUE_UNWIND` (8) |

The unwinder then reaches the end of the stack, and `__cxa_throw` calls `std::terminate`.

## GCC fix

PR 117681 sets `TARGET_UNWIND_WORD_MODE` to `Pmode`. The hook changes the layout of `_Unwind_Exception` and of the
SjLj function context: the compiler, `libgcc` and the C++ runtime must all be built with it. Devices with more than
64 KiB of flash have not been considered.

### Verification

The same change, with `HImode`, was applied to GCC 14.3.0: that compiler was built (`--target=avr`, compiler and
`libgcc`), and `libsupc++` was compiled from the same sources with it. GCC does not build `libstdc++` for AVR unless
configured with `--enable-libstdcxx`. On a simulated ATmega328P, linked with `--gc-sections` and the tables in `.data`:

| Program | Unpatched (modern-avr 14.2.0) | Patched (14.3.0) |
|---|---|---|
| the reproducer above | never stops | `caught 42` |
| destructors, catch by base class, rethrow | stops responding after the destructors | all handlers and destructors run |
| `test/avr/std/exception_rtti.cpp`, full profile | disabled | passes, 6 checks |
| exhaustion checks of `test/avr/std/allocation.cpp`, full profile ¹ | not run | pass with a larger heap margin, see below |

¹ The test excludes these checks from the full profile: the exclusion was removed, and `__malloc_margin` set in the
test, for this experiment only.

The other simulator tests of the repository pass with the patched compiler too. Nothing was run on hardware.

**Heap margin.** `malloc` of avr-libc lets the heap grow up to `__malloc_margin` bytes from the stack pointer, 32 by
default. Unwinding needs more stack than that: after the heap is exhausted, throwing `std::bad_alloc` overwrites the
heap. The exhaustion checks pass with `__malloc_margin = 128`.

## Why ETL does not work around it

The truncation is compiled into every landing pad, in user code as well. Restoring the pointer would need link-time
wrappers around the personality routine and the `__cxa` functions, with global state which nested exceptions and
interrupts would corrupt.

## A second obstacle: the exception tables

The default linker script leaves `.gcc_except_table` in flash, while the personality routine reads it from data
memory. The simulator tests link with a copy of the default script which places the tables in `.data`
(`cmake/AVRSim.cmake`). `ETL::StdFull` does not do it for its consumers; it is only useful once the compiler is
fixed.

## With AVR GCC 14

Do not rely on `throw` / `catch` on AVR, nor on anything of the full profile which needs them: an exhausted `new`,
`at()`, `std::exception_ptr`. Use the minimal profile, where a failed check calls `std::terminate`.

To tell whether a compiler is affected:

```cpp
#include <unwind.h>
static_assert(sizeof(_Unwind_Word) >= sizeof(void *), "SjLj exceptions truncate pointers");
```

Passing it does not show that exceptions work: it only looks at the compiler. `libgcc` and `libsupc++` must have been
built with the same width, the exception tables must be in data memory, and a program like the one above must be run.
