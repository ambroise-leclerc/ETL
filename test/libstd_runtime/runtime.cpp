/// @file test/libstd_runtime/runtime.cpp
/// @brief ETLStd runtime: allocation forms, failure policy, termination, definitions shared by three units
#include "../libstd_harness/harness.h"
#include <etlstd/platform.h>
#include "shared.h"

#include <exception>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

namespace {
unsigned allocations = 0, deallocations = 0;
size_t lastAlignment = 0;
bool exhausted = false;
unsigned handlerCalls = 0;

void releaseMemory() {
    ++handlerCalls;
    exhausted = false;
}

struct alignas(64) Aligned {
    char data[64];
};

[[noreturn]] void expectedTermination() { ::_Exit(etl_harness::failures == 0 ? 0 : 1); }
} // namespace

// Replaces the weak default hooks of the runtime
extern "C" void* etlstd_allocate(size_t size, size_t alignment) noexcept {
    if (exhausted) {
        return nullptr;
    }
    ++allocations;
    lastAlignment = alignment;
    return ::aligned_alloc(alignment, (size + alignment - 1) / alignment * alignment);
}

extern "C" void etlstd_deallocate(void* ptr, size_t alignment) noexcept {
    if (ptr != nullptr) {
        ++deallocations;
        lastAlignment = alignment;
    }
    ::free(ptr);
}

TEST_CASE("allocation forms reach the platform hooks") {
    const auto before = allocations;
    auto* sample = makeSample(3);
    int* values = makeArray(4);
    auto* aligned = new Aligned;
    CHECK_EQ(reinterpret_cast<uintptr_t>(aligned) % 64, 0u);
    CHECK_EQ(lastAlignment, 64u);
    auto* many = new Aligned[2];
    auto* quiet = new (std::nothrow) int(1);
    auto* quietArray = new (std::nothrow) int[2];
    CHECK_EQ(allocations - before, 6u);
    CHECK_EQ(sample->value, 3);

    const auto released = deallocations;
    releaseSample(sample);
    delete[] values;
    delete aligned;
    CHECK_EQ(lastAlignment, 64u);
    delete[] many;
    delete quiet;
    delete[] quietArray;
    delete static_cast<int*>(nullptr);
    CHECK_EQ(deallocations - released, 6u);
}

TEST_CASE("every deallocation form releases its block") {
    const auto released = deallocations;
    const std::align_val_t wide{64};
    ::operator delete(::operator new(8));
    ::operator delete(::operator new(8), size_t{8});
    ::operator delete(::operator new(8, std::nothrow), std::nothrow);
    ::operator delete(::operator new(64, wide), wide);
    ::operator delete(::operator new(64, wide), size_t{64}, wide);
    ::operator delete(::operator new(64, wide, std::nothrow), wide, std::nothrow);
    ::operator delete[](::operator new[](8));
    ::operator delete[](::operator new[](8), size_t{8});
    ::operator delete[](::operator new[](8, std::nothrow), std::nothrow);
    ::operator delete[](::operator new[](64, wide), wide);
    ::operator delete[](::operator new[](64, wide), size_t{64}, wide);
    ::operator delete[](::operator new[](64, wide, std::nothrow), wide, std::nothrow);
    CHECK_EQ(deallocations - released, 12u);
}

TEST_CASE("the new-handler is called until memory is available") {
    std::set_new_handler(releaseMemory);
    exhausted = true;
    int* value = new int(5);
    CHECK_EQ(handlerCalls, 1u);
    CHECK_EQ(*value, 5);
    delete value;
    std::set_new_handler(nullptr);
}

TEST_CASE("allocation failure") {
    exhausted = true;
    // NOLINTBEGIN(clang-analyzer-cplusplus.NewDeleteLeaks): these allocations fail
    // Direct calls: a compiler may elide the allocation of a new-expression, hence its failure
    CHECK(::operator new(2, std::nothrow) == nullptr);
    CHECK(::operator new[](6, std::nothrow) == nullptr);
    CHECK(::operator new(64, std::align_val_t{64}, std::nothrow) == nullptr);
    // NOLINTEND(clang-analyzer-cplusplus.NewDeleteLeaks)
#if defined(__EXCEPTIONS)
    bool thrown = false;
    try {
        int* volatile value = new int;
        delete value;
    } catch (const std::bad_alloc& error) {
        thrown = ::strcmp(error.what(), "bad_alloc") == 0;
    }
    CHECK(thrown);
#endif
    exhausted = false;
}

TEST_CASE("exception classes are defined by the runtime") {
    CHECK(::strcmp(errorMessage(), "third") == 0);
    const std::bad_array_new_length error;
    const std::exception& base = error;
    CHECK(::strcmp(base.what(), "bad_array_new_length") == 0);
}

// Runs last: ends the program through std::terminate
TEST_CASE("std::terminate calls the installed handler") {
    CHECK(std::get_terminate() == nullptr);
    CHECK(std::set_terminate(expectedTermination) == nullptr);
    CHECK(std::get_terminate() == expectedTermination);
#if defined(__EXCEPTIONS)
    std::terminate();
#else
    // Without exceptions, a failing throwing allocation terminates
    exhausted = true;
    int* volatile value = new int;
    delete value;
#endif
    CHECK(false);
    ::_Exit(1);
}
