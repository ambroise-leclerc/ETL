// Fixture of tools/test_avr_programming.py: fuses, lock bits and EEPROM data kept in the ELF
#include <avr/eeprom.h>
#include <avr/io.h>

#ifdef WITH_DATA
FUSES = {.low = 0x62, .high = 0xD9, .extended = 0xFF};
LOCKBITS = 0xFC;
EEMEM unsigned char serialNumber[4] = {0x01, 0x02, 0x03, 0x04};
#endif

int main() {}
