// <new> ([new.syn], [support.dynamic])
#include "../libstd_harness/harness.h"

#include <new>

static_assert(__cpp_lib_destroying_delete == 201806L && __cpp_lib_launder == 201606L);
static_assert(__cpp_lib_hardware_interference_size == 201703L);

static_assert(__is_enum(std::align_val_t) && __is_same(__underlying_type(std::align_val_t), std::size_t));
static_assert(!__is_convertible(std::align_val_t, std::size_t));
static_assert(__is_base_of(std::exception, std::bad_alloc) && __is_base_of(std::bad_alloc, std::bad_array_new_length));
// NOLINTBEGIN(bugprone-throw-keyword-missing): the objects are only inspected
static_assert(noexcept(std::bad_alloc()) &&
              noexcept(std::bad_array_new_length().what()));
// NOLINTEND(bugprone-throw-keyword-missing)
static_assert(__is_nothrow_constructible(std::bad_alloc, const std::bad_alloc &));
static_assert(__is_nothrow_assignable(std::bad_array_new_length &, const std::bad_array_new_length &));
static_assert(__is_same(std::new_handler, void (*)()));
static_assert(noexcept(std::get_new_handler()) && noexcept(std::set_new_handler(nullptr)));

// The tag types have explicit default constructors
template <typename T> void take(T);
template <typename T>
concept implicitly_default = requires { take<T>({}); };
static_assert(!implicitly_default<std::nothrow_t> && !implicitly_default<std::destroying_delete_t>);

template <typename T>
concept launderable = requires(T *pointer) { std::launder(pointer); };
static_assert(launderable<int> && launderable<const int> && launderable<int[2]>);
static_assert(!launderable<void> && !launderable<const void> && !launderable<void()>);

static_assert(std::hardware_destructive_interference_size >= alignof(max_align_t));
static_assert(std::hardware_constructive_interference_size >= alignof(max_align_t));
alignas(std::hardware_destructive_interference_size) static char separated;

struct Value {
    int number;
};
constexpr int laundered() {
    Value value{4};
    return std::launder(&value)->number;
}
static_assert(laundered() == 4 && noexcept(std::launder(static_cast<int *>(nullptr))));

static int destroyed = 0;
struct SelfDestroying {
    int payload = 7;
    void operator delete(SelfDestroying *self, std::destroying_delete_t) {
        destroyed = self->payload;
        self->~SelfDestroying();
        ::operator delete(self);
    }
};

static void handler() {}

TEST_CASE("destroying delete receives the live object", "[libstd][support]") {
    delete new SelfDestroying;
    CHECK_EQ(destroyed, 7);
}

TEST_CASE("launder gives access to a new object in the same storage", "[libstd][support]") {
    alignas(Value) unsigned char storage[sizeof(Value)];
    ::new (static_cast<void *>(storage)) Value{3};
    CHECK_EQ(std::launder(reinterpret_cast<Value *>(storage))->number, 3);
    separated = 1;
    CHECK_EQ(separated, 1);
}

TEST_CASE("the new-handler is exchanged", "[libstd][support]") {
    const auto initial = std::set_new_handler(handler);
    CHECK(std::get_new_handler() == handler);
    CHECK(std::set_new_handler(initial) == handler);
    CHECK(std::get_new_handler() == initial);
}

TEST_CASE("bad_alloc and bad_array_new_length explain themselves", "[libstd][support]") {
    std::bad_alloc first;
    const std::bad_alloc copy(first);
    first = copy;
    const std::bad_array_new_length length;
    const std::exception &base = length;
    CHECK(copy.what()[0] != '\0');
    CHECK(base.what()[0] != '\0');
}
