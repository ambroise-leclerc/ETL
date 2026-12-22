// Fuses and lock key of an AVR128DA48 kept in the ELF (docs/programming.md). Compiled by the AVR smoke build of
// this device, never written to a device by ETL: check the values against the data sheet before using them.
#include <avr/io.h>
#include <stdint.h>

// Every field starts from the factory value of the avr-libc header, whose reserved bits are 0 as the data sheet
// requires of a fuse write on this family. Only SYSCFG0 differs: EESAVE keeps the EEPROM through a chip erase of an
// unlocked device. UPDI has its own pin on this device: no fuse can take it away.
static_assert(FUSE_OSCCFG_DEFAULT == 0x00 && FUSE_SYSCFG0_DEFAULT == 0xC0);

FUSES = {
    .WDTCFG = FUSE_WDTCFG_DEFAULT,                    // watchdog not started by the fuses
    .BODCFG = FUSE_BODCFG_DEFAULT,                    // brown-out detection disabled
    .OSCCFG = FUSE_OSCCFG_DEFAULT,                    // high frequency oscillator, 4 MHz after reset
    .SYSCFG0 = FUSE_SYSCFG0_DEFAULT | FUSE_EESAVE_bm, // PF6 is an input, no CRC of the flash; EEPROM kept by a chip erase
    .SYSCFG1 = FUSE_SYSCFG1_DEFAULT,                  // no start-up delay
    .CODESIZE = FUSE_CODESIZE_DEFAULT,                // the whole flash is the application section
    .BOOTSIZE = FUSE_BOOTSIZE_DEFAULT,                //
};

// The lock is a key of four bytes. LOCKBITS of <avr/lock.h> declares one byte, and would keep 0x5C of it: the
// variable is declared here with its size. Any value but this one locks the device until a chip erase.
static_assert(LOCKBITS_SIZE == 4 && LOCKBITS_DEFAULT == 0x5CC5C55C);
extern const uint32_t __lock LOCKMEM;
const uint32_t __lock = LOCKBITS_DEFAULT;

int main() {}
