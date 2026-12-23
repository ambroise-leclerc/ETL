# Programming and producing AVR boards

`avrdude -U flash:w:...` is enough for a prototype. This page covers what a production line adds:
the programming interface of each device, command-line tools, one image carrying flash, EEPROM,
fuses and lock bits, per-board data, verification and on-chip debugging.

The commands below follow the documentation of each tool; they are not exercised against hardware
by ETL's CI. Check them on a spare board before using them in production, above all the ones that
write fuses or lock bits: a wrong value can leave a device unreachable by its programming interface.

## Interfaces

| Interface | Use | Devices |
|---|---|---|
| ISP (SPI) | programming | the classic devices ETL supports: ATmega32U4, ATmega48/88/168/328, ATmega644, ATtiny84 |
| debugWIRE | on-chip debugging (and programming of flash/EEPROM) on the RESET pin | ATmega48/88/168/328, ATtiny84 |
| JTAG | programming and on-chip debugging | ATmega32U4, ATmega644 |
| UPDI | programming and on-chip debugging on one pin | tinyAVR 0/1/2, AVR DA/DB/DD/DU/EA/EB. ETL describes two of them, ATtiny1616 and AVR128DA48, and only their GPIO ([modern-avr.md](modern-avr.md)) |

debugWIRE is enabled by the `DWEN` fuse, which takes the RESET pin away from ISP until debugWIRE is
disabled again. Never combine `DWEN` with lock bits or leave it set on a shipped board.

## Tools

### avrdude

[avrdude](https://github.com/avrdudes/avrdude) 8.x drives ISP, JTAG and UPDI programmers
([documentation](https://avrdudes.github.io/avrdude/)). `-c ?` lists the programmers, `-p ?` the parts.

```sh
# ISP, Atmel-ICE
avrdude -c atmelice_isp -p atmega328p -U flash:w:app.flash.hex:i
# UPDI with a plain USB-serial adapter
avrdude -c serialupdi -P /dev/ttyUSB0 -p attiny1616 -U flash:w:app.hex:i
```

SerialUPDI needs the adapter's TX and RX both connected to the UPDI pin, with a series resistor
(1 kΩ) on TX, and common GND and supply voltage.

- Verification after writing is automatic (`-V` disables it: do not, in production).
- `-n` goes through the `-U` operations without writing, to rehearse a script. It does not protect against
  the terminal commands: `-n -T erase` still erases the chip.
- Since 8.0 one `-U` can name several memories of a multi-memory file (ELF or Intel HEX), for
  instance `-U flash,eeprom:w:app.elf:e`.

### pymcuprog

[pymcuprog](https://github.com/microchip-pic-avr-tools/pymcuprog) is Microchip's command-line tool
and Python library, convenient to script a test bench. Its serial (`uart`) tool speaks UPDI only.

```sh
pymcuprog ping  -t uart -u /dev/ttyUSB0 -d attiny1616
pymcuprog write -t uart -u /dev/ttyUSB0 -d attiny1616 -f app.hex --erase --verify
pymcuprog write -t uart -u /dev/ttyUSB0 -d attiny1616 -m fuses -o 1 -l 0x00   # fuse 1
```

### MPLAB IPE and ipecmd

MPLAB IPE and its command line `ipecmd` are Microchip's production tools. Their options are
described in the readme shipped with the MPLAB X installation (`docs` directory of IPE); a typical
call selects the part (`-P`), the tool (`-TP`) and the file (`-F`), programs (`-M`) and verifies.
Take the exact values from that readme for the installed version.

### Probes and production programmers

Atmel-ICE, MPLAB PICkit 5 and MPLAB Snap program and debug from a PC. For volume production,
consider a stand-alone gang programmer, or pre-programmed parts ordered from the manufacturer or a
distributor.

## One production image: fuses and lock bits in the ELF

avr-libc places fuses and lock bits in dedicated ELF sections (`.fuse`, `.lock`), so that they are
versioned and reviewed with the firmware
([`<avr/fuse.h>`](https://www.nongnu.org/avr-libc/user-manual/group__avr__fuse.html),
[`<avr/lock.h>`](https://www.nongnu.org/avr-libc/user-manual/group__avr__lock.html)):

```cpp
#include <avr/io.h>   // includes <avr/fuse.h> and <avr/lock.h> definitions

FUSES = {
    .low = 0xFF,       // ATmega328P, external crystal of 8-16 MHz
    .high = 0xD1,      // factory value 0xD9, plus EESAVE: a chip erase keeps the EEPROM
    .extended = 0xFD,  // brown-out detection at 2.7 V
};
LOCKBITS = LB_MODE_3;  // no further reading or writing without a chip erase
```

The field names and values depend on the device: take them from its datasheet. Parts with UPDI have
one named field per fuse instead of `low` / `high` / `extended`, see [below](#updi-parts-named-fuses-and-lock-key).

Lock bits and fuses are linked at addresses outside the flash. A flash image must exclude them, and
each memory is extracted on its own:

```sh
avr-objcopy -O ihex -R .eeprom -R .fuse -R .lock -R .signature -R .user_signatures app.elf app.flash.hex
avr-objcopy -O ihex -j .fuse --change-section-lma .fuse=0 --no-change-warnings app.elf app.fuse.hex
```

The `<target>-production` target below does this for every memory. Write them in this order, the
lock bits last (after them, nothing can be read back to check):

```sh
avrdude -c atmelice_isp -p atmega328p -e -U flash:w:app.elf:e -U eeprom:w:app.elf:e
avrdude -c atmelice_isp -p atmega328p -U lfuse,hfuse,efuse:w:app.elf:e
avrdude -c atmelice_isp -p atmega328p -U lock:w:app.elf:e
```

Omit the memories the ELF does not define. Without the `EESAVE` fuse, a chip erase (`-e`) also
erases the EEPROM.

### UPDI parts: named fuses and lock key

On the tinyAVR 0/1/2 and AVR Dx, `FUSES` declares a structure with one member per fuse (`WDTCFG`,
`BODCFG`, `OSCCFG`, `SYSCFG0`, ...), and reserved bytes in between. Two complete examples are compiled
for their device by the AVR smoke build, with `-Wall -Werror`, in C++23 and C++26:
[fuses_attiny1616.cpp](../examples/avr/fuses_attiny1616.cpp) and
[fuses_avr128da48.cpp](../examples/avr/fuses_avr128da48.cpp). `tools/test_avr_programming.py` checks
the images which `<target>-production` extracts from them. **Neither was ever written to a device.**

```cpp
#include <avr/io.h>

FUSES = {                        // ATtiny1616
    .WDTCFG = FUSE_WDTCFG_DEFAULT,
    .BODCFG = FUSE_BODCFG_DEFAULT,
    .OSCCFG = FUSE_OSCCFG_DEFAULT,                     // 0x7E: 20 MHz oscillator
    .TCD0CFG = FUSE_TCD0CFG_DEFAULT,
    .SYSCFG0 = FUSE_SYSCFG0_DEFAULT | FUSE_EESAVE_bm,  // 0xF7: PA0 is UPDI, a chip erase keeps the EEPROM
    .SYSCFG1 = FUSE_SYSCFG1_DEFAULT,
    .APPEND = FUSE_APPEND_DEFAULT,
    .BOOTEND = FUSE_BOOTEND_DEFAULT,
};
LOCKBITS = LB_NOLOCK_gc;         // 0xC5; any other value locks the device
```

What the headers of the toolchains pinned at the time (AVR GCC 14.2, 15.2 and 16.1) and the data sheets (DS40002204A, DS40002183B) say:

- **Start from the `FUSE_<name>_DEFAULT` values** of the device header and change the fields you
  need. The two families disagree on the reserved bits of a fuse write: `1` on the ATtiny1616, `0` on
  the AVR128DA48. The defaults of the headers follow their data sheet (`0x7E` and `0xF6` against `0x00`
  and `0xC0` for `OSCCFG` and `SYSCFG0`).
- The members must be initialized in the order of the structure, which C++ requires of designated
  initializers; a reserved byte is left out and is zero in the image.
- The field values are enumerators of different types (`CRCSRC_NOCRC_gc | RSTPINCFG_UPDI_gc`): combining
  them with `|` is deprecated in C++20 and ill-formed in C++26. Convert them (`static_cast<uint8_t>`) or
  use the `FUSE_..._bm` masks, which are integers.
- **AVR128DA48: the lock is a key of four bytes** (`0x5CC5C55C` leaves the device unlocked), but
  `LOCKBITS` of `<avr/lock.h>` declares one byte. `LOCKBITS = LOCKBITS_DEFAULT;` compiles with a
  warning and puts `0x5C` alone in the `.lock` section. Declare the variable with its size:

  ```cpp
  extern const uint32_t __lock LOCKMEM;
  const uint32_t __lock = LOCKBITS_DEFAULT;
  ```
- **ATtiny1616: the UPDI pin is PA0**, and `SYSCFG0.RSTPINCFG` can make it a GPIO or the reset input.
  The device then no longer answers on UPDI: its data sheet describes a high-voltage pulse on that pin
  which gives UPDI back, and which a plain serial adapter cannot produce. Leave the field at `UPDI`
  unless the programmer at hand is known to do it. On the AVR128DA48 UPDI has a pin of its own; PF6 is
  the reset input or a general input.
- `EESAVE` keeps the EEPROM through a chip erase, **except on a locked device**, where the chip erase
  which unlocks it always erases the EEPROM. The user row survives a chip erase.

The `.fuse` image has one byte per fuse, at its offset in the structure, reserved bytes included:
write the fuses one by one from it rather than as a block (`pymcuprog write -m fuses -o <offset> -l
<value>` above). How avrdude names these memories and whether it takes them from an ELF file was not
checked here: read it in the documentation of the installed version (`avrdude -p <part> -v`).

## Traceability

- **Per-board data** (serial number, calibration): write it separately from the firmware, to the
  EEPROM or, on UPDI parts, to the user row (`userrow` memory), which a chip erase preserves.
  Generate one file per board on the host:

  ```sh
  avrdude -c atmelice_isp -p atmega328p -U eeprom:w:0x12,0x34,0x56,0x78:m
  ```

  This writes from EEPROM address 0; keep those addresses free of firmware data.
- **Device identity**: record the signature (and the factory serial number, on parts that have one)
  with `-U signature:r:-:h` (`-U sernum:r:-:h`).
- **Record** per board: firmware version (commit), image checksums, fuse values, tool version, date.
- **Verify** everything written (`-U <memory>:v:<file>`), then **lock** as the last step. A locked
  device can only be reprogrammed after a chip erase.

## Debugging

- [Bloom](https://bloom.oscillate.io/) is a GDB server for AVR on GNU/Linux: start it, then in
  `avr-gdb app.elf` use `target remote localhost:<port of the Bloom configuration>`.
- [AVaRICE](https://github.com/avrdudes/avarice) is the older GDB server for Atmel JTAG probes.
- MPLAB Data Visualizer plots data sent by the firmware, for instance over a UART.

Build with `-Og -g` to debug; ETL's abstractions rely on the optimizer, and unoptimized code is much
larger and slower.

## CMake targets

`cmake/AVRProgramming.cmake` adds targets to an AVR executable:

```cmake
include(path/to/ETL/cmake/AVRProgramming.cmake)
etl_avr_add_programming_targets(application)
```

| Target | Effect |
|---|---|
| `application-production` | `application.flash.hex`, `.eeprom.hex`, `.fuse.hex`, `.lock.hex` (a memory the ELF does not define gives a file with no data) |
| `application-flash` | writes the flash image ([may erase the EEPROM](#cmake-targets)) |
| `application-verify` | compares the device flash with the image |

None is part of the default build, and none writes fuses or lock bits.

The targets are configured the same way for a UPDI part (`-DETL_AVR_MCU=attiny1616
-DETL_AVR_PROGRAMMER=serialupdi -DETL_AVR_PORT=/dev/ttyUSB0`): the part name is passed to `avrdude -p`
as it is to `-mmcu=`, and the images are extracted from the same ELF sections. This is checked up to
the command line, with a stand-in for avrdude; no UPDI part was flashed. Check with `avrdude -p ?`
that the installed version knows the part under that name, or give the whole command in
`ETL_AVR_FLASH_COMMAND`. The flash image of an AVR128DA48 holds its constants in the last 32 KiB of
the flash, where the default linker script of the toolchain puts `.rodata`.

**Flashing can erase the EEPROM.** (On UPDI parts the avrdude 8.0 documentation describes no automatic
chip erase, pages being erased one by one; this was not tried here.) On ISP parts avrdude erases the whole chip before writing the
flash, EEPROM included unless the `EESAVE` fuse is programmed (it is not on a factory device). Before
updating a board that holds per-board data, program `EESAVE`, or save the EEPROM and write it back:

```sh
avrdude -c <programmer> -p <mcu> -U eeprom:r:board.eep:i
cmake --build build-avr --target application-flash
avrdude -c <programmer> -p <mcu> -U eeprom:w:board.eep:i
```

The backup only works on an unlocked board: with `LB_MODE_3` the EEPROM cannot be read nor `EESAVE`
programmed any more, and the chip erase needed to reprogram deletes the data unless `EESAVE` was
programmed before locking. Set `EESAVE` in the production fuses of any board holding data to keep, or
keep that data off the board too.

Do not work around it with `-D` (no erase): on these parts flash bits cannot be set again without
an erase, and the new image would be corrupted.

| Cache variable | Meaning |
|---|---|
| `ETL_AVR_MCU` | part, as given to the toolchain file |
| `ETL_AVR_PROGRAMMER` | avrdude programmer id (required to flash or verify) |
| `ETL_AVR_PORT` | avrdude port, optional |
| `ETL_AVR_AVRDUDE` | avrdude executable |
| `ETL_AVR_AVRDUDE_FLAGS` | additional avrdude arguments (`;`-list) |
| `ETL_AVR_FLASH_COMMAND`, `ETL_AVR_VERIFY_COMMAND` | another tool: full command as a `;`-list, with `@ELF@`, `@HEX@`, `@MCU@` |

In this repository the smoke program has them:

```sh
cmake -S . -B build-avr -DCMAKE_TOOLCHAIN_FILE=cmake/avr-gcc-toolchain.cmake -DETL_BUILD_HOST_TESTS=OFF \
  -DETL_BUILD_AVR_SMOKE=ON -DETL_AVR_PROGRAMMER=usbasp
cmake --build build-avr --target etl_avr_smoke-flash
```
