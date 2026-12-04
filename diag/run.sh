#!/bin/sh
set -eu
gcc -O1 -I/usr/include/simavr diag/trace.c -o trace -lsimavr -lelf
for t in allocation_minimal allocation_full ownership_full exception_rtti_full; do
    elf=build-sim/etlstd_sim_$t.elf
    echo "===== $t"
    avr-size $elf
    avr-readelf -S -l -W $elf
    avr-nm -n -C $elf > syms.txt
    avr-objcopy -O ihex -R .eeprom -R .mmcu -R .fuse -R .lock -R .signature $elf image.hex
    avr-objcopy -I ihex -O binary image.hex image.bin
    grep -E ' (__data_|__bss_|__ctors|__dtors|__init|__do_|__stack|__heap|_etext|__trampolines)' syms.txt || true
    timeout 120 ./trace $elf syms.txt image.bin || echo "trace exit $?"
done
avr-objdump -d -C build-sim/etlstd_sim_exception_rtti_full.elf > dis.txt
echo '===== disassembly'; grep -E -B40 -A12 '^ +526:' dis.txt
for cleanup in 0 1; do
    for opt in -Os -O1; do
        echo "===== toolchain only, cleanup=$cleanup $opt"
        avr-gcc -mmcu=atmega328p -DF_CPU=16000000UL -I/usr/include/simavr -c test/avr/sim_mcu.c -o mcu.o \
            -DETL_SIM_MCU='"atmega328p"'
        avr-g++ -mmcu=atmega328p $opt -fexceptions -DCLEANUP=$cleanup diag/eh.cpp mcu.o -o eh.elf -lsupc++ \
            -Wl,--undefined=_mmcu -Wl,--section-start=.mmcu=0x910000 -Wl,-T,build-sim/etl_sim.ld || continue
        timeout 20 simavr -m atmega328p -f 16000000 eh.elf 2>&1 | head -20 || echo "simavr exit $?"
    done
done
