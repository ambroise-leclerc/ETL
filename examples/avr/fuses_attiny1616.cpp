// Fuses and lock bits of an ATtiny1616 kept in the ELF (docs/programming.md). Compiled by the AVR smoke build of
// this device, never written to a device by ETL: check the values against the data sheet before using them.
#include <avr/io.h>

// Every field starts from the factory value of the avr-libc header, whose reserved bits are 1 as the data sheet
// requires of a fuse write. Only SYSCFG0 differs: EESAVE keeps the EEPROM through a chip erase of an unlocked
// device. Its RSTPINCFG field is left alone: any value but UPDI takes the programming pin away.
static_assert(FUSE_OSCCFG_DEFAULT == 0x7E && (FUSE_OSCCFG_DEFAULT & FUSE_FREQSEL_gm) == FREQSEL_20MHZ_gc);
static_assert(FUSE_SYSCFG0_DEFAULT == 0xF6 && (FUSE_SYSCFG0_DEFAULT & FUSE_RSTPINCFG_gm) == RSTPINCFG_UPDI_gc);

FUSES = {
    .WDTCFG = FUSE_WDTCFG_DEFAULT,                    // watchdog not started by the fuses
    .BODCFG = FUSE_BODCFG_DEFAULT,                    // brown-out detection disabled
    .OSCCFG = FUSE_OSCCFG_DEFAULT,                    // 20 MHz oscillator: 3.33 MHz after reset, with the prescaler
    .TCD0CFG = FUSE_TCD0CFG_DEFAULT,                  //
    .SYSCFG0 = FUSE_SYSCFG0_DEFAULT | FUSE_EESAVE_bm, // PA0 is UPDI, no CRC of the flash; EEPROM kept by a chip erase
    .SYSCFG1 = FUSE_SYSCFG1_DEFAULT,                  // 64 ms start-up time
    .APPEND = FUSE_APPEND_DEFAULT,                    // the whole flash is the application section
    .BOOTEND = FUSE_BOOTEND_DEFAULT,                  //
};

// One byte: 0xC5 leaves the device unlocked, any other value locks it until a chip erase
LOCKBITS = LB_NOLOCK_gc;
static_assert(LOCKBITS_DEFAULT == LB_NOLOCK_gc && sizeof(__lock) == LOCKBITS_SIZE);

int main() {}
