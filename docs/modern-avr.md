# Study: modern AVR families (tinyAVR 0/1/2, AVR Dx/Ex)

Scoping document for [#146](https://github.com/ambroise-leclerc/ETL/issues/146), and record of what
was done since. Pilot devices: **ATtiny1616** (tinyAVR 1-series) and **AVR128DA48** (AVR DA).

**Status (2026-12-22): phases 0 to 2 of the [plan](#phased-plan) are implemented.** ETL describes both
pilots and provides their GPIO and fixed delays; both ETLStd profiles build and link for them with the
three toolchains pinned at that date (AVR GCC 14.2, 15.2 and 16.1); the instructions of the pin and port
operations are checked in CI. Since #216 the supported floor is AVR GCC 16.1 and CI uses that toolchain only: what
this study checked with the two older ones is not checked any more. No
program for these devices was ever run, on hardware or on a simulator: see
[What is verified](#what-is-verified). Nothing else is implemented: no port interrupt handling, UART,
timer, ADC, SPI, `PORTMUX`, `EVSYS` or `CCL`.

Each statement is one of:

- **[checked]**: observed by compiling or reading files locally (the study on 2026-12-04, the
  implementation on 2026-12-22);
- **[doc]**: taken from the cited documentation, not verified here. The data sheets quoted are
  [DS40002204A](https://ww1.microchip.com/downloads/en/DeviceDoc/ATtiny1614-16-17-DataSheet-DS40002204A.pdf)
  (ATtiny1614/1616/1617) and
  [DS40002183B](https://ww1.microchip.com/downloads/en/DeviceDoc/AVR128DA28-32-48-64-DataSheet-DS40002183B.pdf)
  (AVR128DA28/32/48/64, a preliminary revision: later ones were not read);
- **[assumed]**: background knowledge or a proposal, to confirm before relying on it.

Nothing was run on hardware or on a simulator.

## What is verified

| Claim | How |
|---|---|
| Both pilots are accepted by the three pinned toolchains, with their headers and startup files | compiled and linked, see [Pinned toolchains](#pinned-toolchains-phase-0) |
| `PortA`..., `PinA0`... exist for the pins of the package, with the members of the classic devices | compiled for both devices (`test/headers`, `examples/avr/device_smoke.cpp`), CI loop over every device |
| The templates read and write the intended registers: one write to a set, clear or toggle register for a multi-bit operation, a toggle written to `VPORTx.IN`, `PINnCTRL` fields kept apart | host tests on a **model** of the registers (`test/AvrxtGpioTest.cpp`, `test/avrxt/mock_registers.h`). The model follows the data sheets, not a device |
| Single-bit `set` / `clear` / `setOutput` / `setInput` are `sbi` / `cbi`; `setBits`, `clearBits`, `toggleBits` are `ldi` + `sts` | instructions of the object file, `tools/check_avr_codegen.py --family avrxt`, on both pilots, three toolchains, C++23 and C++26 |
| Memory sizes, `PINnCTRL` masks and input sense values of the device table | `static_assert` against the avr-libc header, in the generated headers |
| `ETL::StdMinimal` and `ETL::StdFull` build and link | `etl_avr_std_<profile>_smoke_check`, as the `avr-profiles` CI job |
| Fuse and lock examples, production images, avrdude command line | compiled; images compared byte by byte; command line printed by a stand-in for avrdude |
| The registers behave as the data sheets say; a program starts, runs, takes an interrupt, throws | **not verified** |
| Pins of the packages, clock after reset | **not verifiable against a toolchain**: transcribed from the data sheets into `tools/avrxt_devices.json` |

## Summary

- The three toolchains pinned by CI compile and link for both pilots, without Device Family Pack
  **[checked]**.
- ETL's dispatchers selected the **Mock** implementation for an unknown device; an AVR target now gets
  an `#error` (host builds keep the Mock) **[checked, CTest `unmodeled-avr-device-*`]**.
- The new PORT model suits ETL: single-bit operations stay `sbi` / `cbi`, multi-bit set, clear and
  toggle become single writes **[checked, code generation]**.
- Compile support was cheap to add; runtime verification is the hard part, as no support for these
  devices is known in simavr (used by CI). It has not started.

## Toolchain support

### What was checked

Local toolchain **[checked]**: Ubuntu packages `gcc-avr 1:14.2.0-2build1` (`avr-g++ --version`
reports 14.3.0), `avr-libc 2.2.1`, `binutils-avr 2.43.50`.

| Check | ATtiny1616 | AVR128DA48 |
|---|---|---|
| `-mmcu=` accepted, `<avr/io.h>` and startup files present | yes | yes |
| Small program (VPORT, OUTSET, OUTTGL, `_PROTECTED_WRITE`, `ISR`) compiles and links, `-std=c++23` | yes | yes |
| Multilib | `avrxmega3` | `avrxmega4` |
| `__AVR_ARCH__` | 103 | 104 |
| `etl::Interrupt<etl::InterruptVector<PORTA_PORT_vect_num>>::attach` and `FUSES`, C++23 and C++26 | links, `__vector_3` | links, `__vector_6` |
| `libstd/src/platform/*.cpp`, scalar `new` / `delete`, freestore allocation, `terminate`, compiled alone (C++23) | compile | compile |
| `<etl/interrupt.h>`, `<etl/CircularBuffer.h>`, `<etl/watchdog.h>`, `<etl/ETLDevice.h>` included alone | compile | compile |
| `<etl/gpio.h>`, `<etl/ioports.h>`, `<etl/delay.h>`, `<etl.h>` | **fail**: `MockDevice.h` not found | **fail**: same |

"Compile" is not "work": no runtime behaviour was exercised, and an included header may provide
nothing for the device (`<etl/ETLDevice.h>` has no matching branch, so it declares nothing).

The failures come from the dispatchers: `ioports.h` and `gpio.h` end with
`#else #include ".../ioports_Mock.h"` (or `gpio_Mock.h`). This happens for any unmodeled AVR, and a
project that has a `MockDevice.h` on its include path would silently build the mock for a real
target. An `#error` for `__AVR__` should be added regardless of this study.

`<etl/freestore.h>` and `<etl/interrupts.h>` also fail when included alone with these flags;
`freestore.h` fails the same way for ATmega328P, so this is not specific to modern devices.

Device headers and specs are also present locally for the other families of the issue
(`attiny202`, `attiny3227`, `avr64db48`, `avr64dd32`, `avr64du32`, `avr64ea48`, `avr32eb32`, ...)
**[checked, presence only]**.

### Pinned toolchains (phase 0)

Checked on 2026-12-22 with local installations of the three toolchains of
[`tools/avr_toolchains.json`](../tools/avr_toolchains.json) (their archives were unpacked earlier on
the development machine; the checksums were not compared again for this check). For each toolchain
and each pilot:

```sh
avr-g++ -std=c++23 -Os -mmcu=<mcu> probe.cpp -o probe.elf   # VPORT, OUTSET, OUTTGL, _PROTECTED_WRITE, ISR
avr-g++ -mmcu=<mcu> -print-multi-directory
avr-g++ -mmcu=<mcu> -print-file-name=crt<mcu>.o
avr-g++ -mmcu=<mcu> -E -dM -x c++ /dev/null
```

| Toolchain | AVR-LibC | binutils | ATtiny1616 | AVR128DA48 |
|---|---|---|---|---|
| modern-avr 14.2.0 | 2.2.1 | 2.43.1 | links, `avrxmega3`, `crtattiny1616.o` found | links, `avrxmega4`, `crtavr128da48.o` found |
| avr-gcc 15.2.0 (ZakKemble) | 2.2.1 | 2.45 | same | same |
| avr-gcc 16.1.0 (ZakKemble) | 2.3.2 | 2.46.1 | same | same |

All three define `__AVR_XMEGA__`, `__AVR_ARCH__` 103 / 104 and `__AVR_ATtiny1616__` /
`__AVR_AVR128DA48__`; the AVR128DA48 also gets `__AVR_HAVE_FLMAP__` and `__AVR_HAVE_RAMPZ__`
**[checked]**. No pinned toolchain lacks a pilot, so the matrix needs no per-toolchain exclusion. The
device headers of 14.2 and 15.2 are identical; those of 16.1 differ (AVR-LibC 2.3.2). In all three the
general purpose register of the AVR128DA48 is `GPR_GPR0`, not `GPIOR0` as on the ATtiny1616 and the
classic devices: the display examples, which write to it, take either name.

### Not checked

- Other devices of these families on the pinned toolchains.
- The Device Family Packs, below.

### Device Family Packs

Not needed for the pilots with the local toolchain. For a part missing from a toolchain, Microchip's
[packs](https://packs.download.microchip.com/) are used with
`-mmcu=<part> -B <pack>/gcc/dev/<part> -isystem <pack>/include` **[assumed, not tried]**. Recommendation:
require built-in support for the pilots, and handle packs only when a wanted part needs one.

## Peripheral model differences

Register names, addresses and vector numbers marked [checked] come from the local `iotn1616.h` and
`ioavr128da48.h`; behaviour comes from documentation.

| Topic | Classic AVR (ETL today) | tinyAVR 1 / AVR DA |
|---|---|---|
| Port registers | `DDRx`, `PORTx`, `PINx` | `PORTx` structure: `DIR`, `OUT`, `IN`, `INTFLAGS`, plus `SET` / `CLR` / `TGL` variants of `DIR` and `OUT`, one `PINnCTRL` per pin **[checked]** |
| Bit-addressable access | the registers themselves | `VPORTx` (`DIR`, `OUT`, `IN`, `INTFLAGS`) at 0x0000 and up, 4 bytes per port **[checked]** |
| Toggle | write 1 to `PINx` | `OUTTGL`, or write 1 to `VPORTx.IN` **[doc: both pilots' data sheets, "Writing a '1' to bit n in this bit field will toggle the corresponding bit in PORTx.OUT", for `PORTx.IN` and `VPORTx.IN`]**. The device headers only name the registers |
| Pull-up, inversion, input sense | `PORTx` bit, `MCUCR`, `PCMSKn` | `PINnCTRL` (`PULLUPEN`, `INVEN`, `ISC`) **[checked: masks exist]**; `INVEN` inverts input and output **[doc: data sheets]** |
| Reading a set / clear / toggle register | | returns `OUT` (or `DIR`) **[doc: data sheets]**; ETL never reads them |
| Multi-pin configuration | none | AVR DA adds `PINCONFIG`, `PINCTRLUPD/SET/CLR`; ATtiny1616 has none **[checked]** |
| Pins | | ATtiny1616: ports A-C; AVR128DA48: ports A-F **[checked]**. Which bits are bonded out depends on the package, which the headers do not describe: PA0-7, PB0-5, PC0-3 on the 20-pin ATtiny1616 (PA0 is UPDI); PA0-7, PB0-5, PC0-7, PD0-7, PE0-3, PF0-6 on the AVR128DA48 (PF6 is an input only, UPDI has its own pin) **[doc: data sheets]** |
| Alternate pin locations | mostly fixed | `PORTMUX`: `CTRLA-D` on ATtiny1616, one `*ROUTEA` register per peripheral kind on DA **[checked]** |
| Event system | none | `EVSYS`: separate asynchronous and synchronous channels on ATtiny1616 (4 + 2); 10 uniform `CHANNELn` on DA **[checked]** |
| Custom logic | none | `CCL`: 2 LUTs on ATtiny1616, 6 on DA48 **[checked]** |
| Protected registers | timed sequences per register | `CPU.CCP` signature (`_PROTECTED_WRITE`, `out 0x34` then `sts`) **[checked]**; the write must follow within four instructions **[doc: [CCP](https://onlinedocs.microchip.com/oxy/GUID-F0E44D22-01FD-4672-8F9F-301992D3E816-en-US-7/GUID-E6AC4A0C-19C9-401B-9AFF-51D67A422E8C.html), generic page of the family]** |
| Vectors | | 31 on ATtiny1616, 58 on DA48, 4 bytes each; one vector per port (`PORTA_PORT` is 3 / 6) **[checked]** |
| Interrupt controller | I flag cleared on entry | `CPUINT`: priority levels, movable table; the I flag is **not** cleared on entry ("not cleared by hardware while entering an Interrupt Service Routine"), and `PORTx.INTFLAGS` is cleared by writing 1 to it **[doc: both data sheets]** |
| Timers | `Timer0/1/2` | `TCA` (single or split), `TCB`, `TCD` **[checked]** |
| Serial, analog | `USART0`, `SPI`, `ADC` | structures with different register maps; DA48 has `USART0-4`, `SPI0-1`, `TWI0-1` **[checked]** |
| Clock | fuse-selected | `CLKCTRL`, protected by CCP. After a reset: 20 MHz (factory `OSCCFG`) divided by 6 on the ATtiny1616, 4 MHz without prescaler on the AVR128DA48 **[doc: data sheets; the headers only confirm the 20 MHz fuse default and the "4 MHz (default)" comment]**. These are the `F_CPU` of the matrix; ETL does not configure `CLKCTRL` |
| Fuses | `low` / `high` / `extended` | named bytes (`WDTCFG`, `BODCFG`, `OSCCFG`, `SYSCFG0`, ...) **[checked]** |
| Memory | | ATtiny1616: 16 KiB flash, 2 KiB SRAM, 256 B EEPROM. DA48: 128 KiB, 16 KiB, 512 B. Flash is visible in data space from 0x8000 (16 KiB / 32 KiB window) **[checked]**; DA128 needs `FLMAP` or `ELPM` beyond it |

Consequences for existing code:

- `etl::Interrupt` binds vectors correctly **[checked, link only]**, but `IsrKind::NonBlocking` and
  the documentation of interrupt behaviour must be reviewed against `CPUINT`.
- A handler on a shared port vector must read and clear `INTFLAGS`; the `PinChangeIRQn` abstraction
  does not map directly.
- Code relying on RAM copies of constants (display font, bitmaps) could use mapped flash; this is a
  later optimisation.

## Design

### Dispatch and files

Implemented as proposed: today's scheme, selection by `__AVR_<device>__` only, without one
hand-written copy per device. The three device headers are written by
`tools/generate_avrxt_headers.py` from the hand-written `tools/avrxt_devices.json`; the CTest
`avrxt-generated-headers` and a CI step fail when regeneration would change them.

```
include/etl/architecture/
  gpio_AVRxt.h              hand-written: Port and Pin templates, PINnCTRL helpers
  ETLDevice_ATtiny1616.h    generated: sizes, clock, vector size
  gpio_ATtiny1616.h         generated: PortA.. and PinA0.. aliases
  ioports_ATtiny1616.h      generated: umbrella
```

`ETLDevice.h`, `gpio.h` and `ioports.h` get one branch per device. Peripherals not yet supported
stay empty, as `README.md` already specifies for unsupported functions.

### GPIO sketch

What was built differs from this sketch on four points:

- A port is given a `Registers` type (`port()` returns `PORTx`, `vport()` returns `VPORTx`) instead of
  two addresses. The generated header uses the avr-libc macros, so ETL adds no `reinterpret_cast`, and
  the host tests give the same templates a model of the registers.
- Every operation is `[[gnu::always_inline]]`: without it, `-Os` shared one out-of-line `set()` between
  its callers, and a call replaced the `sbi` **[checked]**.
- A pin without output driver (PF6 of the AVR128DA48) is an `AvrxtInputPin`, which has no `set`,
  `clear`, `toggle` or `setOutput`.
- The operations without classic equivalent are `enablePullUp` / `disablePullUp`, `enableInversion` /
  `disableInversion` and `setInputSense(InputSense)`. They read and write `PINnCTRL` (`lds`, `sts`):
  not atomic. On these devices the output value of an input pin does not control its pull-up, unlike
  `setInput(); set();` on a classic device.

```cpp
template <uint16_t PortAddress, uint16_t VPortAddress> struct AvrxtPort {
    static PORT_t &regs() { return *reinterpret_cast<PORT_t *>(PortAddress); }
    static VPORT_t &fast() { return *reinterpret_cast<VPORT_t *>(VPortAddress); }
    static void setBits(uint8_t mask) { regs().OUTSET = mask; }
    static void clearBits(uint8_t mask) { regs().OUTCLR = mask; }
    static void toggleBits(uint8_t mask) { regs().OUTTGL = mask; }
};

template <typename PortT, uint8_t Bit> struct AvrxtPin {
    using Port = PortT;
    static constexpr uint8_t bitmask() { return 1 << Bit; }
    static constexpr uint8_t bit() { return Bit; }
    static void set() { Port::fast().OUT |= bitmask(); }
    static void clear() { Port::fast().OUT &= ~bitmask(); }
    static void toggle() { Port::fast().IN = bitmask(); }
    static void setOutput() { Port::fast().DIR |= bitmask(); }
    static bool test() { return Port::fast().IN & bitmask(); }
};

using PortB = AvrxtPort<0x0420, 0x0004>;   // generated
using PinB3 = AvrxtPin<PortB, 3>;          // generated
```

**[checked]** at `-Os`, C++23 and C++26, same code on both pilots: `setOutput` / `set` / `clear`
give `sbi` / `sbi` / `cbi`, `toggle` gives `ldi` + `out`, `test` gives `sbis`, `setBits` and
`toggleBits` give `ldi` + `sts`. Only the generated code was inspected, not the behaviour.

Points which were to settle in the implementation (the first three are done as written, the others
remain proposals):

- The public names (`PinA0`, `PortA`, `Pin::Port`, `bitmask()`) stay those of classic devices, so
  user templates such as `RGBLed` are unchanged.
- `Port::changeBits(mask, value)` can be `OUTTGL = (OUT ^ value) & mask`: one write that cannot
  disturb pins outside the mask. `value` must be a subset of `mask`.
- New operations without classic equivalent (pull-up, inversion, input sense) should be separate
  methods, named so that they can also be provided on classic devices where possible.
- `PORTMUX`: a template parameter of the peripheral (`Uart<0, Route::Alternate>`), checked at
  compile time against a generated table of routes and pins, and written once by `start()`. No
  runtime pin manager.
- `EVSYS` and `CCL`: out of scope for the first delivery. Their types should later describe a
  connection (generator, channel, user) validated at compile time.
- `Device`: same members as today (`flashSize`, `sramSize`, `eepromSize`, `McuFrequency`,
  `delayTicks`). Done, with two differences: `flashSize` is a `uint32_t` on these devices (131072 does
  not fit the 16 bits of `size_t`), and `OffType` is `uint32_t` above 64 KiB of flash. Nothing in ETL
  uses `OffType` or `defaultBufferSize` today, so neither choice is exercised. `enableInterrupts` /
  `disableInterrupts` use the `sei` / `cli` builtins of GCC.

### Mock and host tests

The new headers access registers through `PORT_t`, so host tests need either a mock of these
structures or a register-access policy given to the templates. The existing `MockCore` already
models `_SET` / `_CLR` registers, but not `VPORT`, `TGL` or `PINnCTRL`. Recommendation: a small
mock of `PORT_t` / `VPORT_t` that applies the strobe semantics, used only by the AVRxt tests.

Done: `test/avrxt/mock_registers.h` models `DIR` and `OUT` with their set, clear and toggle
registers, the toggle through `IN`, `INTFLAGS`, `PINnCTRL` and its inversion, and logs every access.
It does not model interrupts, the pull-up, the disabled input buffer or the multi-pin configuration
of the AVR Dx.

## ETLStd runtime on avrxmega3 and avrxmega4

Both profiles build and link for both pilots with the three toolchains **[checked]**; none of the
following was run.

- **Critical sections** (`libstd/src/platform/critical.cpp`): `SREG` is at I/O address 0x3F on both
  pilots as on the classic devices **[checked: headers]**, and the same `in` / `cli` / `out` are
  generated. A critical section entered from an interrupt handler restores a set I flag, since these
  devices leave it set in a handler **[doc]**; the interrupt controller, not the I flag, keeps a
  handler of the same level from nesting **[doc, not verified]**.
- **`abort`, `_Exit`, `quick_exit`**: `cli` and a loop, nothing specific to a core. `exit` is that of
  avr-libc, built for each multilib; the runtime keeps its own `atexit` list, run from `.fini8`, which the profile
  programs of the pilots do not link: compiled for both cores, never linked nor run there.
- **Exception tables of the full profile**: the default linker scripts of these devices do not
  mention `.gcc_except_table` either **[checked, the three toolchains]**, and ETL's copy places it at
  the end of `.data` as on the classic devices: in RAM, copied from flash by the startup code. This
  does not depend on the flash being visible in data space, so nothing was changed. On these devices
  `.rodata` stays in flash (`__AVR_RODATA_IN_RAM__` is 0) and would hold the tables without their RAM
  copy: a possible saving, not done, since it cannot be tested without a simulator.
- **One exception script per multilib is not enough on avrxmega4**: the AVR128DA48 is linked with the
  emulation `avrxmega4_flmap`, whose default script differs from the `avrxmega4` one of a classic
  XMEGA of the same multilib (an ATxmega64A3 was compared) **[checked, the three toolchains]**. The
  script which ETLStd installs under `lib/ETLStd/avrxmega4` is the one of the device it was built for.
  ETL supports a single avrxmega4 device, so no supported configuration is affected; a second one must
  not reuse that package blindly. Within avrxmega3, the ATtiny1616, ATtiny3217, ATmega4809 and
  AVR32DA28 get the same script, the ATmega4809 with another `__RODATA_PM_OFFSET__` on the command
  line.
- The AVR128DA48 image keeps `.rodata` in the last 32 KiB block of the flash (load address 0x18000),
  which `__do_flmap_init` of avr-libc maps in data space **[checked: section headers and symbols]**.
- The free store and the exception heap margin use the symbols of avr-libc's `malloc`
  (`__malloc_margin`, `__heap_start`), present in both images **[checked: symbols]**.

## Generating headers from ATDF

ATDF files are the XML device descriptions shipped in the DFPs. The packs index states that current
`ATtiny_DFP` (3.4.278) and `AVR-Dx_DFP` (2.8.343), both dated 2026-04-11, added an Apache 2.0
`LICENSE.txt` **[doc: [packs index](https://packs.download.microchip.com/); the license files
themselves were not read, no pack was downloaded]**. Do not assume the same for older versions or
other packs.

| Option | For | Against |
|---|---|---|
| Hand-written headers | no tooling | does not scale; pin and route tables are error-prone |
| Generate from ATDF | structured; expected to describe signals, pinouts, routes and vectors **[assumed]** | pinned download, licence bookkeeping, parser to maintain |
| Generate from avr-libc headers | already installed | no package pinout or reliable routing |

Recommendation:

1. Phase 1: a short hand-written device table (ports, bonded pins, memory sizes) feeding a Python
   generator is enough for two devices.
2. Before adding a third device or `PORTMUX`: switch the input to ATDF. Commit the generated headers,
   pin pack version and SHA-256, do not vendor the packs, and have CI check that regeneration gives
   no diff.
3. Before step 2: read the `LICENSE.txt` and ATDF headers of the pinned versions, and decide what
   notice the generated files carry in this BSD-licensed repository.

## CI and emulation

### Compile and link (first step)

Done:

- `tools/avr_matrix.json` has a row for each pilot, with its `F_CPU` and `"family": "avrxt"`. The
  checker compares these rows with `tools/avrxt_devices.json`, and the README table states the support
  level of each device.
- `tools/check_avr_matrix.py` and `tools/test_avr_matrix.py` accept `AVR128DA48`-like names.
- `examples/avr/device_smoke.cpp`, the `test/headers` checks and `<etl/watchdog.h>` have per-family
  guards. In an AVR smoke build of a pilot, the programs which use Timer0, the USART or the ADC are not
  declared.
- Two devices add 12 profile jobs (2 profiles x 3 toolchains). The `timer0_vectors` field stays
  specific to classic devices (the checker refuses it on an `avrxt` row), so the pilots are not selected
  for the `avr-smoke` regression job; its loop over every device compiles them.
- `tools/check_avr_codegen.py --family avrxt` checks the object of `test/avr/codegen_avrxt.cpp`: a
  CTest of the AVR smoke build, a dependency of the profile smoke checks, and a step of the
  `avr-profiles` job.

### Emulation

| Tool | Status |
|---|---|
| simavr (CI today) | no support known (its follow-up issue 336 not read): see the [request](https://github.com/buserror/simavr/issues/463), closed as duplicate, without peripheral support reported **[doc]** |
| [QEMU](https://www.qemu.org/docs/master/system/target-avr.html) | lists `xmega2`-`xmega7` CPU cores, but only Arduino-like machines with classic ATmega: no tinyAVR / DA peripherals **[doc]** |
| [avrtest](https://github.com/sprintersb/atest) | simulates `avrxmega3` / `avrxmega4` cores, no timers, I/O ports or interrupts; GPL-2.0 **[doc]**. Enough for `libstd` and container programs |
| [yasimavr](https://github.com/clesav/yasimavr) | lists ATmega0 and tinyAVR 0/1/2, **ATtiny1616 included**; AVR Dx not listed **[doc]**. Candidate for GPIO and interrupt tests of the tiny pilot; its fidelity and maintenance are not evaluated |
| MPLAB X simulator (`mdb`) | scriptable [debugger](https://www.microchip.com/content/dam/mchp/documents/DEV/ProductDocuments/UserGuides/50002102G.pdf); coverage of the pilots not established; large proprietary install |

Recommendation: compile/link plus codegen checks first; then a time-boxed evaluation of yasimavr
(ATtiny1616) and avrtest (core-only programs). Do not promise runtime verification of AVR DA
peripherals: until a simulator is found, it relies on a hardware checklist (for instance on
Curiosity Nano boards) **[assumed]**.

## UPDI programming

[programming.md](programming.md) already covers UPDI: avrdude with `serialupdi` and its wiring,
pymcuprog, MPLAB IPE, fuses and lock bits in the ELF, user row. None of it is exercised by CI.
Done without hardware:

- fuse and lock examples for both pilots, with named fields, compiled for their device
  (`examples/avr/fuses_*.cpp`). Two traps found on the way: the lock key of the AVR128DA48 has four
  bytes and `LOCKBITS` declares one; the reserved fuse bits are written as 1 on the ATtiny1616 and as 0
  on the AVR128DA48 **[doc: data sheets]**;
- `etl_avr_add_programming_targets`: the images of both examples are extracted and compared, and the
  avrdude command line is checked up to `-p <mcu>`, with a stand-in for avrdude
  (`tools/test_avr_programming.py`);
- the UPDI pin of the ATtiny1616 is PA0, which `SYSCFG0.RSTPINCFG` can turn into a GPIO or the reset
  input; the data sheet describes a high-voltage pulse which gives UPDI back **[doc]**. The AVR128DA48
  has a dedicated UPDI pin **[doc]**.

Remaining:

- no UPDI part was flashed, and no avrdude was run: whether `-p attiny1616` / `-p avr128da48` are the
  names of the installed avrdude, and how it names the fuse memories, is **not checked**;
- the warning that flashing erases the chip: avrdude 8.0 documents no automatic chip erase
  for UPDI parts, pages being erased individually
  **[doc: [avrdude options](https://avrdudes.github.io/avrdude/8.0/avrdude_4.html)]**; noted in
  programming.md, not tried.

## Phased plan

Efforts are rough estimates for one person familiar with the repository.

| Phase | Content | Exit criterion | Effort |
|---|---|---|---|
| 0 (done) | `#error` instead of the Mock fallback on unmodeled AVR; check the pilots on the three pinned toolchains | CI evidence for both | 0.5-1 day |
| 1 (done) | `Device`, GPIO templates, generator, mock and host tests for ATtiny1616 and AVR128DA48 | smoke build and codegen checks pass | 4-6 days |
| 2 (done, without size budgets: they belong to the simulator tests) | CI matrix, ETLStd profiles, matrix script, README table, size budgets | `ci-ok` covers the pilots | 2-3 days |
| 3 (delay and the UPDI documentation are done; the rest is not started) | Port interrupts, delay, watchdog, UART; UPDI documentation | verified on both boards | 5-8 days |
| 4 | Emulation evaluation and target tests | decision recorded, tests where possible | 3-5 days |
| 5 | Timers, ADC, SPI, `PORTMUX`, ATDF generator | per peripheral | 3-4 weeks |
| later | `EVSYS`, `CCL`, other families (DB, DD, EA, ...) | on demand | not estimated |

| Risk | Mitigation |
|---|---|
| A pinned toolchain lacks a pilot | did not happen: the three have both |
| Behaviour unverified without hardware or simulator | state support level in README ("compiles" or "tested on hardware"); hardware checklist |
| Classic API does not fit (shared port vectors, `TCA`/`TCB`) | allow family-specific APIs; share only what has the same meaning |
| Interrupt semantics differ and cause subtle bugs | confirm `CPUINT` behaviour before porting `Interrupt`, UART and critical sections |
| Silicon errata | read the errata sheet of each pilot before phase 3 |
| Generator and licence overhead | delay ATDF until more than two devices |

## Open questions

Questions 2 to 4 were answered provisionally by the implementation, and remain the owner's to
confirm: the pilots are in the README table with their support level written next to them, and the
generated headers are committed with ETL's own notice (they derive from a hand-written table, not
from an ATDF file).

1. Are boards available for both pilots, with a UPDI programmer?
2. Is "compiles and links, codegen checked" an acceptable first support level?
3. Should the pilots appear in the README device table before any runtime test?
4. Are generated headers acceptable in the repository, and with which notice?
5. Is a CI dependency on yasimavr (GPL-3.0 / Apache-2.0 licences listed) acceptable?
6. Should classic and AVRxt GPIO later share one template implementation, or stay separate?
7. Is tinyAVR 2 (differences with series 1 not examined here) a better tiny pilot for the future?
   The decision for this study remains ATtiny1616.
8. `toggle()` writes `VPORTx.IN`, on the word of the data sheets. Should it use `OUTTGL` (one more
   word of code, a register whose name states its function) until a device or a simulator confirms it?
9. Should the exception tables of the full profile move to `.rodata` on the devices whose flash is
   mapped in data space, once a simulator can run the exception tests?
