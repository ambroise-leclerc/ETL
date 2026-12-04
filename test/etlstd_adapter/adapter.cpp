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

// NOLINTBEGIN(clang-analyzer-cplusplus.NewDeleteLeaks): these allocations fail
TEST_CASE("failures follow the profile policy") {
    CHECK(::operator new(4, std::align_val_t{256}, std::nothrow) == nullptr);
    Heap::full = true;
    CHECK(::operator new(4, std::nothrow) == nullptr);
    Heap::full = false;
    CHECK_EQ(Heap::allocations, 1u);
}
// NOLINTEND(clang-analyzer-cplusplus.NewDeleteLeaks)

extern "C" void* __wrap_malloc(size_t size) noexcept;
extern "C" void* __wrap_realloc(void* ptr, size_t size) noexcept;
extern "C" void __wrap_free(void* ptr) noexcept;

TEST_CASE("the C heap forwards to the free store") {
    const auto allocations = Heap::allocations;
    const auto deallocations = Heap::deallocations;
    void* const block = __wrap_malloc(8);
    CHECK(block == Heap::storage);
    CHECK(__wrap_realloc(nullptr, 6) == Heap::storage);
    __wrap_free(block);
    CHECK_EQ(Heap::allocations - allocations, 2u);
    CHECK_EQ(Heap::deallocations - deallocations, 1u);
    Heap::full = true;
    CHECK(__wrap_realloc(block, 32) == nullptr);  // the block is kept
    CHECK_EQ(Heap::deallocations - deallocations, 1u);
    CHECK(__wrap_realloc(block, 0) == nullptr);  // released, even with a full heap
    CHECK_EQ(Heap::deallocations - deallocations, 2u);
    Heap::full = false;
}

TEST_CASE("the clock forwards to the device") {
    Device::now = 41;
    CHECK_EQ(etlstd_ticks_per_second(), 500u);
    CHECK_EQ(etlstd_ticks(), 41u);
    CHECK(etlstd_sleep_ticks(3));
    CHECK_EQ(Device::slept, 3u);
    CHECK_EQ(etlstd_ticks(), 44u);
}
