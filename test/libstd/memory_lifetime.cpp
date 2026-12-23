// std::start_lifetime_as and std::start_lifetime_as_array ([obj.lifetime]). Run on the host and on the AVR target.
#include "../libstd_harness/harness.h"

#include <memory>
#include <type_traits>

#include <string.h>

namespace {

struct sample {
    unsigned short low;
    unsigned short high;
};
static_assert(sizeof(sample) == 2 * sizeof(unsigned short));

// One overload for each cv-qualification of the storage, with the object type qualified alike
static_assert(std::is_same_v<decltype(std::start_lifetime_as<sample>(static_cast<void *>(nullptr))), sample *>);
static_assert(std::is_same_v<decltype(std::start_lifetime_as<sample>(static_cast<const void *>(nullptr))), const sample *>);
static_assert(
    std::is_same_v<decltype(std::start_lifetime_as<sample>(static_cast<volatile void *>(nullptr))), volatile sample *>);
static_assert(std::is_same_v<decltype(std::start_lifetime_as<sample>(static_cast<const volatile void *>(nullptr))),
                             const volatile sample *>);
static_assert(std::is_same_v<decltype(std::start_lifetime_as_array<int>(static_cast<void *>(nullptr), 1)), int *>);
static_assert(std::is_same_v<decltype(std::start_lifetime_as_array<int>(static_cast<const void *>(nullptr), 1)), const int *>);
static_assert(
    std::is_same_v<decltype(std::start_lifetime_as_array<int>(static_cast<volatile void *>(nullptr), 1)), volatile int *>);
static_assert(std::is_same_v<decltype(std::start_lifetime_as_array<int>(static_cast<const volatile void *>(nullptr), 1)),
                             const volatile int *>);
static_assert(noexcept(std::start_lifetime_as<sample>(static_cast<void *>(nullptr))));
static_assert(noexcept(std::start_lifetime_as_array<int>(static_cast<const volatile void *>(nullptr), 1)));

// Not inlined: the optimizer sees neither the bytes which the caller wrote nor what it reads back
[[gnu::noinline]] unsigned short sumThroughAnObject(void *storage) {
    sample *const object = std::start_lifetime_as<sample>(storage);
    const unsigned short sum = static_cast<unsigned short>(object->low + object->high);
    object->low = 0x0102;
    object->high = 0x0304;
    return sum;
}

[[gnu::noinline]] unsigned short swapThroughAnArray(void *storage, std::size_t count) {
    unsigned short *const words = std::start_lifetime_as_array<unsigned short>(storage, count);
    const unsigned short first = words[0];
    words[0] = words[count - 1];
    words[count - 1] = first;
    return first;
}

} // namespace

TEST_CASE("an object starts its lifetime with the bytes which the storage holds") {
    alignas(sample) unsigned char storage[sizeof(sample)];
    const sample initial{7, 35};
    memcpy(storage, &initial, sizeof(initial));
    CHECK_EQ(sumThroughAnObject(storage), 42);

    // What the object wrote is the content of the storage
    sample written{};
    memcpy(&written, storage, sizeof(written));
    CHECK_EQ(written.low, 0x0102);
    CHECK_EQ(written.high, 0x0304);

    // The same storage then holds an array, with the same bytes
    CHECK_EQ(swapThroughAnArray(storage, 2), 0x0102);
    memcpy(&written, storage, sizeof(written));
    CHECK_EQ(written.low, 0x0304);
    CHECK_EQ(written.high, 0x0102);
}

TEST_CASE("the qualified forms give access to the same object") {
    alignas(sample) unsigned char storage[sizeof(sample)];
    const sample initial{3, 4};
    memcpy(storage, &initial, sizeof(initial));
    const void *constant = storage;
    volatile void *changing = storage;
    const volatile void *both = storage;
    CHECK_EQ(std::start_lifetime_as<sample>(constant)->high, 4);
    CHECK_EQ(std::start_lifetime_as<sample>(changing)->low, 3);
    CHECK_EQ(std::start_lifetime_as<sample>(both)->high, 4);
    CHECK_EQ(std::start_lifetime_as_array<unsigned short>(constant, 2)[1], 4);
    CHECK_EQ(std::start_lifetime_as_array<unsigned short>(changing, 2)[0], 3);
    CHECK_EQ(std::start_lifetime_as_array<unsigned short>(both, 2)[1], 4);
}

TEST_CASE("an array of no element starts no lifetime") {
    unsigned char storage[1] = {9};
    void *const address = storage;
    CHECK(std::start_lifetime_as_array<long>(address, 0) == address);
    CHECK(std::start_lifetime_as_array<long>(static_cast<const void *>(nullptr), 0) == nullptr);
    CHECK_EQ(storage[0], 9);
}
