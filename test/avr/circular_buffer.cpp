#include "../libstd_harness/harness.h"

#include <etl.h>
#include <etl/CircularBuffer.h>
#include <stdint.h>

TEST_CASE("CircularBuffer order and wrap") {
    etl::CircularBuffer<uint8_t, 4> buffer;
    CHECK(buffer.empty());
    for (uint8_t i = 1; i <= 3; ++i)
        buffer.push_back(i);
    CHECK_EQ(buffer.size(), 3);
    CHECK_EQ(buffer.front(), 1);
    CHECK_EQ(buffer.back(), 3);
    CHECK_EQ(buffer.pop_front(), 1);
    buffer.push_back(4);
    buffer.push_back(5);
    CHECK_EQ(buffer.size(), 4);
    for (uint8_t expected = 2; expected <= 5; ++expected)
        CHECK_EQ(buffer.pop_front(), expected);
    CHECK(buffer.empty());
}

TEST_CASE("CircularBuffer overwrite") {
    etl::CircularBuffer<uint16_t, 3> buffer;
    for (uint16_t i = 0; i < 10; ++i)
        buffer.emplace_back(static_cast<uint16_t>(1000 + i));
    CHECK_EQ(buffer.size(), 3);
    CHECK_EQ(buffer.front(), 1007);
    CHECK_EQ(buffer.back(), 1009);
}
