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
