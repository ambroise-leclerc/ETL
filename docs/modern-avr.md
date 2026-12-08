# Study: modern AVR families (tinyAVR 0/1/2, AVR Dx/Ex)

Scoping document for [#146](https://github.com/ambroise-leclerc/ETL/issues/146). ETL does **not**
support these devices yet; nothing here is implemented. Pilot devices: **ATtiny1616** (tinyAVR
1-series) and **AVR128DA48** (AVR DA).

Each statement is one of:

- **[checked]**: observed on 2026-12-04 by compiling or reading files locally;
- **[doc]**: taken from the cited documentation, not verified here;
- **[assumed]**: background knowledge or a proposal, to confirm before relying on it.

Nothing was run on hardware or on a simulator.

## Summary

- The distribution toolchain used for this study already compiles for both pilots, without Device
  Family Pack. The three toolchains pinned by CI were **not** checked.
- ETL's headers do not: unknown devices fall back to the **Mock** implementation.
- The new PORT model suits ETL: single-bit operations stay `sbi` / `cbi`, multi-bit set, clear and
  toggle become single writes.
- Compile support is cheap to add; runtime verification is the hard part, as no support for these
  devices is known in simavr (used by CI).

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

### Not checked

- The pinned archives of [`tools/avr_toolchains.json`](../tools/avr_toolchains.json) (modern-avr
  14.2, ZakKemble 15.2 and 16.1): none was downloaded.
- The ZakKemble [release notes](https://github.com/ZakKemble/avr-gcc-build/releases) give AVR-LibC
  2.2.1 for 15.2 and 2.3.2 for 16.1, and do not mention device packs **[doc]**. The AVR-LibC
  [manual](https://avrdudes.github.io/avr-libc/avr-libc-user-manual/index.html) (2.3.0 when read)
  lists both pilots **[doc]**. Support in those two archives is therefore likely **[assumed]**.
- [modern-avr/toolchain](https://github.com/modern-avr/toolchain): its README states neither its
  AVR-LibC version nor its device list.
- Building the ETLStd profiles: `cmake/avr-gcc-toolchain.cmake` rejects devices absent from
  `tools/avr_matrix.json` **[checked]**.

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
| Toggle | write 1 to `PINx` | `OUTTGL`, or write 1 to `VPORTx.IN` **[doc: [ATtiny1624/6/7 data sheet](https://ww1.microchip.com/downloads/en/DeviceDoc/ATtiny1624-26-27-DataSheet-DS40002234A.pdf); confirm in the pilots' data sheets]** |
| Pull-up, inversion, input sense | `PORTx` bit, `MCUCR`, `PCMSKn` | `PINnCTRL` (`PULLUPEN`, `INVEN`, `ISC`) **[checked: masks exist]** |
| Multi-pin configuration | none | AVR DA adds `PINCONFIG`, `PINCTRLUPD/SET/CLR`; ATtiny1616 has none **[checked]** |
| Pins | | ATtiny1616: ports A-C; AVR128DA48: ports A-F **[checked]**. Which bits are bonded out depends on the package, which the headers do not describe |
| Alternate pin locations | mostly fixed | `PORTMUX`: `CTRLA-D` on ATtiny1616, one `*ROUTEA` register per peripheral kind on DA **[checked]** |
| Event system | none | `EVSYS`: separate asynchronous and synchronous channels on ATtiny1616 (4 + 2); 10 uniform `CHANNELn` on DA **[checked]** |
| Custom logic | none | `CCL`: 2 LUTs on ATtiny1616, 6 on DA48 **[checked]** |
| Protected registers | timed sequences per register | `CPU.CCP` signature (`_PROTECTED_WRITE`, `out 0x34` then `sts`) **[checked]**; the write must follow within four instructions **[doc: [CCP](https://onlinedocs.microchip.com/oxy/GUID-F0E44D22-01FD-4672-8F9F-301992D3E816-en-US-7/GUID-E6AC4A0C-19C9-401B-9AFF-51D67A422E8C.html), generic page of the family]** |
| Vectors | | 31 on ATtiny1616, 58 on DA48, 4 bytes each; one vector per port (`PORTA_PORT` is 3 / 6) **[checked]** |
| Interrupt controller | I flag cleared on entry | `CPUINT`: priority levels, movable table; the I flag is **not** cleared on entry, and peripheral flags such as `PORTx.INTFLAGS` must be cleared by software **[assumed, confirm in data sheets]** |
| Timers | `Timer0/1/2` | `TCA` (single or split), `TCB`, `TCD` **[checked]** |
| Serial, analog | `USART0`, `SPI`, `ADC` | structures with different register maps; DA48 has `USART0-4`, `SPI0-1`, `TWI0-1` **[checked]** |
| Clock | fuse-selected | `CLKCTRL`, protected by CCP. Reset default is a prescaled internal oscillator, so `F_CPU` defaults must be chosen from the data sheets **[assumed: 20 MHz / 6 on ATtiny1616, 4 MHz on DA]** |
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

Keep today's scheme, selection by `__AVR_<device>__` only, but avoid one hand-written copy per
device:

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

Points to settle in the implementation:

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
  `delayTicks`). `OffType` and `defaultBufferSize` must be reviewed for 128 KiB / 16 KiB parts.

### Mock and host tests

The new headers access registers through `PORT_t`, so host tests need either a mock of these
structures or a register-access policy given to the templates. The existing `MockCore` already
models `_SET` / `_CLR` registers, but not `VPORT`, `TGL` or `PINnCTRL`. Recommendation: a small
mock of `PORT_t` / `VPORT_t` that applies the strobe semantics, used only by the AVRxt tests.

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

- `tools/avr_matrix.json` rows for both pilots, with `F_CPU`.
- `tools/check_avr_matrix.py` only recognises `ATmega` / `ATtiny` names, both for the dispatcher and
  for the README table **[checked]**: `AVR128DA48` needs the two regular expressions (and
  `tools/test_avr_matrix.py`) to be extended.
- `examples/avr/device_smoke.cpp` and the smoke targets may use classic peripherals; they need
  per-family guards **[assumed]**.
- Two devices add 12 profile jobs (2 profiles x 3 toolchains). Smoke jobs are chosen by the
  `timer0_vectors` field, which should stay specific to classic devices.
- A code generation check in the spirit of `tools/check_avr_codegen.py`, working on objects, needs no
  simulator.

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
Remaining work once the devices are supported:

- fuse and lock examples for both pilots, with `byte[]` / named fields checked by compilation;
- `etl_avr_add_programming_targets`: confirm that image extraction handles the UPDI fuse layout
  and that part names match `avrdude -p` **[assumed]**;
- revisit the warning that flashing erases the chip: avrdude 8.0 documents no automatic chip erase
  for UPDI parts, pages being erased individually
  **[doc: [avrdude options](https://avrdudes.github.io/avrdude/8.0/avrdude_4.html)]**;
- UPDI pin reconfiguration as RESET or GPIO through fuses, and the need for a high-voltage programmer
  to recover on some parts **[assumed, confirm per data sheet]**.

## Phased plan

Efforts are rough estimates for one person familiar with the repository.

| Phase | Content | Exit criterion | Effort |
|---|---|---|---|
| 0 | `#error` instead of the Mock fallback on unmodeled AVR; check the pilots on the three pinned toolchains | CI evidence for both | 0.5-1 day |
| 1 | `Device`, GPIO templates, generator, mock and host tests for ATtiny1616 and AVR128DA48 | smoke build and codegen checks pass | 4-6 days |
| 2 | CI matrix, ETLStd profiles, matrix script, README table, size budgets | `ci-ok` covers the pilots | 2-3 days |
| 3 | Port interrupts, delay, watchdog, UART; UPDI documentation | verified on both boards | 5-8 days |
| 4 | Emulation evaluation and target tests | decision recorded, tests where possible | 3-5 days |
| 5 | Timers, ADC, SPI, `PORTMUX`, ATDF generator | per peripheral | 3-4 weeks |
| later | `EVSYS`, `CCL`, other families (DB, DD, EA, ...) | on demand | not estimated |

| Risk | Mitigation |
|---|---|
| A pinned toolchain lacks a pilot | phase 0; DFP with `-B`, or change the pinned toolchain |
| Behaviour unverified without hardware or simulator | state support level in README ("compiles" or "tested on hardware"); hardware checklist |
| Classic API does not fit (shared port vectors, `TCA`/`TCB`) | allow family-specific APIs; share only what has the same meaning |
| Interrupt semantics differ and cause subtle bugs | confirm `CPUINT` behaviour before porting `Interrupt`, UART and critical sections |
| Silicon errata | read the errata sheet of each pilot before phase 3 |
| Generator and licence overhead | delay ATDF until more than two devices |

## Open questions

1. Are boards available for both pilots, with a UPDI programmer?
2. Is "compiles and links, codegen checked" an acceptable first support level?
3. Should the pilots appear in the README device table before any runtime test?
4. Are generated headers acceptable in the repository, and with which notice?
5. Is a CI dependency on yasimavr (GPL-3.0 / Apache-2.0 licences listed) acceptable?
6. Should classic and AVRxt GPIO later share one template implementation, or stay separate?
7. Is tinyAVR 2 (differences with series 1 not examined here) a better tiny pilot for the future?
   The decision for this study remains ATtiny1616.
