#include <avr/interrupt.h>
#include <avr/io.h>
#include <avr/sleep.h>

static void put(const char* s) {
    while (*s) GPIOR0 = *s++;
    GPIOR0 = '\r';
}
volatile int guard_count;
struct Guard {
    ~Guard() { ++guard_count; put("destructor"); }
};
[[gnu::noinline]] void thrower() { put("throwing"); throw 42; }
[[gnu::noinline]] void through_cleanup() {
    Guard guard;
    thrower();
}

int main() {
    try {
#if CLEANUP
        through_cleanup();
#else
        thrower();
#endif
    } catch (int value) {
        put(value == 42 ? "caught 42" : "caught a wrong value");
    }
    put("end");
    cli();
    sleep_mode();
}
