/// @brief The adapter forwards exactly: operator new / delete to the free store, the clock to the device
#include "../libstd_harness/harness.h"

#include "backend.h"

#include <etlstd/platform.h>
#include <new>

using etlstd_adapter::Device;
using etlstd_adapter::Heap;

TEST_CASE("allocation forwards to the free store") {
    void* volatile block = ::operator new(12);
    CHECK_EQ(Heap::allocations, 1u);
    CHECK_EQ(Heap::lastSize, 12u);
    CHECK(block == Heap::storage);
    ::operator delete(block);
    CHECK_EQ(Heap::deallocations, 1u);
    CHECK(Heap::lastFreed == Heap::storage);
    etlstd_deallocate(nullptr, 1);
    CHECK_EQ(Heap::deallocations, 1u);
}

TEST_CASE("failures follow the profile policy") {
    CHECK(::operator new(4, std::align_val_t{256}, std::nothrow) == nullptr);
    Heap::full = true;
    CHECK(::operator new(4, std::nothrow) == nullptr);
    Heap::full = false;
    CHECK_EQ(Heap::allocations, 1u);
}

TEST_CASE("the clock forwards to the device") {
    Device::now = 41;
    CHECK_EQ(etlstd_ticks_per_second(), 500u);
    CHECK_EQ(etlstd_ticks(), 41u);
    CHECK(etlstd_sleep_ticks(3));
    CHECK_EQ(Device::slept, 3u);
    CHECK_EQ(etlstd_ticks(), 44u);
}
