#include <avr/io.h>
#include <cstdint>
#include <memory>
#include <new>

volatile unsigned char input;
unsigned char *volatile allocated;
volatile unsigned char result;

int main() {
#if FLASHEND > 0x0FFF
    std::unique_ptr<unsigned char> value(new unsigned char(input));
    allocated = value.get();
    result = *value;
    value.reset();
#else
    // The throwing operator new and the exception support it needs do not fit in 4 KiB of flash
    static unsigned char storage;
    allocated = ::new (&storage) unsigned char(input);
    result = *allocated;
#endif
    allocated = nullptr;
    return 0;
}
