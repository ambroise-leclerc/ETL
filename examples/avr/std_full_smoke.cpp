#include <avr/io.h>
#include <cstdint>
#include <memory>
#include <new>
#if FLASHEND > 0x1FFF
#include <vector>
#endif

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
#if FLASHEND > 0x1FFF
    std::vector<unsigned char> bytes{input, 2, 3};
    const unsigned char first = input;
    bytes.insert(bytes.begin() + 1, first);
    bytes.erase(bytes.begin());
    result = bytes.back();
    auto shared = std::make_shared<unsigned char>(first);
    const std::weak_ptr<unsigned char> weak = shared;
    auto array = std::make_shared<unsigned char[]>(4, *weak.lock());
    shared.reset();
    result = weak.expired() ? array[3] : 0;
#endif
    allocated = nullptr;
    return 0;
}
