// A host consumer of the etl target has no test/ directory, hence no Mock device: the drivers must still compile
#include <cstdint>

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

void instantiate() {
    etl::delayMicroseconds<1>();
    etl::TM1638<Pin, Pin, Pin>::readKey();
}
