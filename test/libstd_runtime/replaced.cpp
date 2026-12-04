/// @brief A program replacing the throwing operator new: the nothrow forms must go through it
#include "../libstd_harness/harness.h"

#include <new>
#include <stdlib.h>

namespace {
unsigned allocations = 0, deallocations = 0;
}

void* operator new(std::size_t size) {
    ++allocations;
    return ::malloc(size);
}
void operator delete(void* ptr) noexcept {
    ++deallocations;
    ::free(ptr);  // NOLINT(clang-analyzer-unix.MismatchedDeallocator): pairs with the replaced operator new
}
void operator delete(void* ptr, std::size_t) noexcept { ::operator delete(ptr); }

TEST_CASE("nothrow forms honour a replaced operator new") {
    int* volatile value = new (std::nothrow) int(1);
    int* volatile values = new (std::nothrow) int[2];
    CHECK_EQ(allocations, 2u);
    delete value;
    delete[] values;
    CHECK_EQ(deallocations, 2u);
}
