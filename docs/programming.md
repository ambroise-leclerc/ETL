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
| ISP (SPI) | programming | every device ETL supports today: ATmega32U4, ATmega48/88/168/328, ATmega644, ATtiny84 |
| debugWIRE | on-chip debugging (and programming of flash/EEPROM) on the RESET pin | ATmega48/88/168/328, ATtiny84 |
| JTAG | programming and on-chip debugging | ATmega32U4, ATmega644 |
| UPDI | programming and on-chip debugging on one pin | tinyAVR 0/1/2, AVR DA/DB/DD/DU/EA/EB (not supported by ETL yet, see [#146](https://github.com/ambroise-leclerc/ETL/issues/146)) |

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
a `byte[]` array of fuses instead of `low` / `high` / `extended`.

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

**Flashing can erase the EEPROM.** On ISP parts avrdude erases the whole chip before writing the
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
