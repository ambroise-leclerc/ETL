/// @brief The default hooks
#include "../libstd_harness/harness.h"

#include <etlstd/platform.h>
#include <initializer_list>

TEST_CASE("default allocation honours alignments") {
    for (const size_t alignment : {size_t{1}, size_t{2}, size_t{16}, size_t{64}, size_t{256}}) {
        void* const block = etlstd_allocate(10, alignment);
        CHECK(block != nullptr);
        CHECK_EQ(reinterpret_cast<uintptr_t>(block) % alignment, 0u);
        __builtin_memset(block, 0, 10);
        etlstd_deallocate(block, alignment);
    }
}

TEST_CASE("default allocation failures") {
    CHECK(etlstd_allocate(4, 0) == nullptr);
    CHECK(etlstd_allocate(4, 3) == nullptr);
    CHECK(etlstd_allocate(SIZE_MAX - 8, 64) == nullptr);
    etlstd_deallocate(nullptr, 64);
}

TEST_CASE("no clock by default") {
    CHECK_EQ(etlstd_ticks_per_second(), 0u);
    CHECK_EQ(etlstd_ticks(), 0u);
    CHECK(!etlstd_sleep_ticks(1));
}
