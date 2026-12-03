/// @brief etl::FreeStore behind operator new: exhaustion is reported instead of overrunning the stack
#include "../libstd_harness/harness.h"

#include <etl.h>

#include <avr/io.h>

TEST_CASE("allocation and exhaustion") {
    int* volatile value = new int(3);
    CHECK_EQ(*value, 3);
    delete value;
    uint8_t* volatile whole = new (std::nothrow) uint8_t[RAMEND - RAMSTART];
    CHECK(whole == nullptr);
    uint8_t count = 0;
    while (count < 255 && ::operator new(32, std::nothrow) != nullptr) {
        ++count;
    }
    CHECK(count > 0);
    CHECK(count < (RAMEND - RAMSTART) / 32);
}
