// <exception> ([exception.syn], [propagation], [except.nested])
#include "../libstd_harness/harness.h"

#include <exception>

static_assert(__cpp_lib_uncaught_exceptions == 201411L);
static_assert(noexcept(std::exception()) && noexcept(std::exception().what())); // NOLINT(bugprone-throw-keyword-missing)
static_assert(!__is_constructible(std::exception, const char *));
static_assert(__is_base_of(std::exception, std::bad_exception));
static_assert(__is_nothrow_assignable(std::bad_exception &, const std::bad_exception &));
static_assert(__is_same(std::terminate_handler, void (*)()));
static_assert(noexcept(std::get_terminate()) && noexcept(std::set_terminate(nullptr)) && noexcept(std::terminate()));
static_assert(noexcept(std::uncaught_exceptions()) && noexcept(std::current_exception()));
static_assert(__is_nothrow_constructible(std::exception_ptr, decltype(nullptr)));
static_assert(__is_nothrow_constructible(std::exception_ptr, const std::exception_ptr &));
static_assert(!__is_convertible(std::exception_ptr, bool) && __is_constructible(bool, std::exception_ptr));
static_assert(noexcept(std::make_exception_ptr(1)));
static_assert(__has_virtual_destructor(std::nested_exception));

static void handler() {}

TEST_CASE("exception classes explain themselves", "[libstd][support]") {
    const std::exception base;
    const std::bad_exception bad;
    const std::exception &reference = bad;
    CHECK(base.what()[0] != '\0');
    CHECK(reference.what()[0] != '\0');
}

TEST_CASE("the terminate handler is exchanged", "[libstd][support]") {
    const auto initial = std::set_terminate(handler);
    CHECK(std::get_terminate() == handler);
    CHECK(std::set_terminate(initial) == handler);
}

TEST_CASE("a null exception_ptr", "[libstd][support]") {
    std::exception_ptr first;
    std::exception_ptr second(nullptr);
    CHECK(!first);
    CHECK(first == second);
    CHECK(first == nullptr);
    CHECK(!(nullptr != first));
    swap(first, second);
    first = second;
    CHECK(!std::current_exception());
    CHECK_EQ(std::uncaught_exceptions(), 0);
}

struct Plain {
    int value;
};
struct Polymorphic {
    virtual ~Polymorphic() = default;
};

TEST_CASE("rethrow_if_nested ignores what holds no exception", "[libstd][support]") {
    std::rethrow_if_nested(1);
    std::rethrow_if_nested(Plain{1});
    std::rethrow_if_nested(Polymorphic{});
}

#if defined(__cpp_exceptions)
struct Counted {
    static inline int alive = 0;
    int value;
    explicit Counted(int v) : value(v) { ++alive; }
    Counted(const Counted &other) : value(other.value) { ++alive; }
    ~Counted() { --alive; }
};

static int rethrown(const std::exception_ptr &pointer) {
    try {
        std::rethrow_exception(pointer);
    } catch (const Counted &error) { return error.value; } catch (int value) {
        return value;
    }
}

TEST_CASE("exception_ptr shares the ownership of the exception", "[libstd][support]") {
    {
        std::exception_ptr kept;
        try {
            throw Counted(5);
        } catch (...) { kept = std::current_exception(); }
        CHECK(static_cast<bool>(kept));
        CHECK_EQ(Counted::alive, 1);
        std::exception_ptr copy = kept;
        CHECK(copy == kept);
        std::exception_ptr other = std::make_exception_ptr(9);
        CHECK(other != kept);
        swap(other, copy);
        CHECK(other == kept);
        CHECK_EQ(rethrown(copy), 9);
        kept = nullptr;
        CHECK_EQ(rethrown(other), 5);
    }
    CHECK_EQ(Counted::alive, 0);
}

struct Probe {
    int *count;
    ~Probe() { *count = std::uncaught_exceptions(); }
};

TEST_CASE("uncaught_exceptions counts the exceptions in flight", "[libstd][support]") {
    int during = -1;
    try {
        const Probe probe{&during}; // NOLINT(clang-analyzer-deadcode.DeadStores): the destructor reads it
        throw 1;
    } catch (int) { CHECK_EQ(std::uncaught_exceptions(), 0); }
    CHECK_EQ(during, 1);
}

struct Outer {
    int value;
};
struct Sealed final {};

TEST_CASE("nested exceptions keep their cause", "[libstd][support]") {
    int outer = 0, inner = 0;
    try {
        try {
            throw 3;
        } catch (...) { std::throw_with_nested(Outer{4}); }
    } catch (const Outer &error) { outer = error.value; }
    CHECK_EQ(outer, 4);

    struct Failure : std::exception {};
    try {
        try {
            throw 3;
        } catch (...) { std::throw_with_nested(Failure()); }
    } catch (const std::exception &error) {
        try {
            std::rethrow_if_nested(error);
        } catch (int value) { inner = value; }
    }
    CHECK_EQ(inner, 3);

    CHECK_THROWS_AS(std::throw_with_nested(7), int);
    CHECK_THROWS_AS(std::throw_with_nested(Sealed()), Sealed);
    CHECK(!std::nested_exception().nested_ptr());
}
#endif
