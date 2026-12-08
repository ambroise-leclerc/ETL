/// @brief ETLStd operator new on the default platform hooks: ownership, exhaustion and reuse
#include "../../libstd_harness/harness.h"

#include <memory>
#include <new>

#include <avr/io.h>

struct Block {
    Block *previous;
    unsigned char payload[30];
};

TEST_CASE("allocation, exhaustion and reuse") {
    auto value = std::make_unique<int>(3);
    CHECK_EQ(*value, 3);
    auto bytes = std::make_unique<unsigned char[]>(16);
    CHECK_EQ(bytes[15], 0);
    value.reset();
    // An exhausted std::nothrow new throws and catches std::bad_alloc in the full profile, which needs a
    // toolchain whose exceptions work
#if !defined(__cpp_exceptions) || defined(ETL_SIM_EXCEPTIONS)
    unsigned char *volatile whole = new (std::nothrow) unsigned char[RAMEND - RAMSTART];
    CHECK(whole == nullptr);

    Block *last = nullptr;
    unsigned char count = 0;
    while (count < 255) {
        Block *const block = new (std::nothrow) Block;
        if (block == nullptr)
            break;
        block->previous = last;
        last = block;
        ++count;
    }
    CHECK(count > 0);
    CHECK(count < (RAMEND - RAMSTART) / sizeof(Block));
    while (last != nullptr) {
        Block *const previous = last->previous;
        delete last;
        last = previous;
    }
#endif
    Block *volatile again = new (std::nothrow) Block;
    CHECK(again != nullptr);
    delete again;
}
