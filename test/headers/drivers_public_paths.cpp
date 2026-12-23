// A host consumer of the etl target has no test/ directory, hence no Mock device: the drivers must still compile
#include <cstdint>

#include <etl/drivers/enc28j60.h>
#include <etl/drivers/hd44780.h>
#include <etl/drivers/tm1638.h>

struct Pin {
    static void set() {}
    static void set(bool) {}
    static void pulseHigh() {}
    static void pulseLow() {}
    static void clear() {}
    static void setOutput() {}
    static void setInput() {}
    static bool test() { return false; }
};

struct Bus {
    static uint8_t transfer(uint8_t) { return 0; }
    static void write(const uint8_t *, uint16_t) {}
    static void read(uint8_t *, uint16_t) {}
};

void instantiate() {
    etl::delayMicroseconds<1>();
    etl::TM1638<Pin, Pin, Pin>::readKey();
    static_cast<void>(etl::Enc28j60<Pin, Bus, etl::MacAddress{{2, 0, 0, 0, 0, 1}}>::start());
}
