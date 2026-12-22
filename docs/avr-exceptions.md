# C++ exceptions on AVR

With **AVR GCC 15 or newer**, `ETL::StdFull` supports exceptions. With AVR GCC 14, they cannot work: a `throw`
calls `std::terminate`. The reason is a defect of GCC, not of ETL ([#188](https://github.com/ambroise-leclerc/ETL/issues/188)).

Everything here was observed on a simulated ATmega328P (simavr 1.6), not on hardware.

## What the full profile does

The C++ runtime is that of ETL ([`libstd/src/abi`](../libstd/src/abi)), with the unwinder of `libgcc`: no
`libsupc++` is linked. Linking `ETL::StdFull` with a compiler whose exceptions work also sets two things which the
toolchain defaults get wrong.

- **The exception tables.** The default linker script leaves `.gcc_except_table` in flash, while the personality
  routine reads it from data memory. The target links with a copy of the default script which places the tables in
  `.data`, so they occupy SRAM. A program with its own linker script sets the `ETL_STD_CUSTOM_LINKER_SCRIPT` target
  property, and places the tables in `.data` itself.
- **The heap margin.** `malloc` of avr-libc lets the heap grow up to `__malloc_margin` bytes from the stack pointer,
  32 by default. Unwinding needs more stack than that: after the heap is exhausted, throwing `std::bad_alloc` would
  overwrite the heap. The margin is raised to 128 before `main`; a larger one is kept.

## Limits

- Do not throw from an interrupt handler, nor let an exception leave one.
- An exception object is allocated with the allocation hook of the [platform](../libstd/platform.md). When it fails,
  two reserved slots serve the objects of 8 bytes at most; otherwise `std::terminate` is called.
- RTTI names, virtual tables and exception tables are in SRAM, of which an ATmega328P has 2 KiB.
- A program using exceptions does not fit in 4 KiB of flash.
- Devices with more than 64 KiB of flash have not been considered.
- **`noexcept` is not always enforced.** AVR GCC 15.2 and 16.1 register no unwinding context for a function whose
  only exception region is its `noexcept` boundary, that is one without handler and without object to destroy. An
  exception which reaches such a function is not stopped there: the search goes on in its callers, where a handler
  may catch it. Without one, `std::terminate` is called, as for any exception without handler. Where the guarantee
  matters, give the function a handler of its own (`catch (...) { std::terminate(); }`); the runtime does so around
  the functions of the program which it calls from `exit` and `quick_exit`.
- **Array lengths.** For `new T[n]`, these compilers throw `std::bad_array_new_length` when the size in bytes does
  not fit in `size_t`, also from the `std::nothrow` form, which should give a null pointer. They do not check a
  negative length of elements of one byte: the allocation function receives a huge size and fails with
  `std::bad_alloc`, or a null pointer.

## Why AVR GCC 14 cannot work

AVR uses the setjmp/longjmp (SjLj) exception scheme. Its unwinder keeps pointers in `_Unwind_Word`, whose width is
given by the target hook `TARGET_UNWIND_WORD_MODE`. The AVR back end of GCC 14 does not define it, so the default
applies: the mode of a register, 8 bits. `sizeof(_Unwind_Word)` is 1 while a pointer is 2 bytes wide.

Two pointers are therefore truncated (references to GCC 14.3.0):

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

GCC 15 fixed it ([PR 117681](https://gcc.gnu.org/bugzilla/show_bug.cgi?id=117681), committed to remove a build
warning); the `releases/gcc-14` branch, up to 14.4.0, does not have the fix. The truncation is compiled into every
landing pad, in user code as well: ETL does not work around it.

To tell whether a compiler is affected, as the configuration of ETLStd does:

```cpp
#include <unwind.h>
static_assert(sizeof(_Unwind_Word) >= sizeof(void *), "SjLj exceptions truncate pointers");
```

Passing it does not show that exceptions work: it only looks at the compiler. `libgcc` must have been built with the
same width, which the simulator tests exercise.

With such a compiler, use the minimal profile, where a failed check calls `std::terminate`; in the full profile,
anything which needs a `throw` ends there too: an exhausted `new`, `at()`, `std::rethrow_exception`.
