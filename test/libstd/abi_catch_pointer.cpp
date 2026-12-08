/// @brief Exceptions of pointer types: conversions to base classes and qualifications. Run on the host and on the AVR
/// target, as abi_catch.cpp.
#include "../libstd_harness/harness.h"
#include "abi_catch_fixtures.h"

namespace {

struct Left {
    int left = 1;
};
struct Right {
    int right = 2;
};
struct Both : Left, Right {};
struct Top {
    int top = 3;
};
struct Virtual : virtual Top {};
struct Secret : private Left {};
} // namespace

TEST_CASE("pointers convert to their bases") {
    Both both;
    CHECK((taken<Right *>(&both, static_cast<Right *>(&both))));
    CHECK((taken<const Left *>(&both, static_cast<const Left *>(&both))));
    CHECK((taken<Right *>(static_cast<Both *>(nullptr), static_cast<Right *>(nullptr))));
    Virtual derived;
    CHECK((taken<Top *>(&derived, static_cast<Top *>(&derived))));
    CHECK((taken<void *>(&both, static_cast<void *>(&both))));
    Secret secret;
    CHECK((refused<Left *>(&secret)));
    CHECK((refused<Both *>(static_cast<Left *>(&both))));
}

TEST_CASE("qualification conversions") {
    static int value;
    static int *pointer = &value;
    const int *constant = &value;
    CHECK((taken<const int *>(&value, constant)));
    CHECK((taken<const volatile void *>(&value, static_cast<const volatile void *>(&value))));
    CHECK((refused<int *>(constant)));
    CHECK((refused<void *>(constant)));
    CHECK((taken<const int *const *>(&pointer, static_cast<const int *const *>(&pointer))));
    CHECK((refused<const int **>(&pointer)));
    CHECK((refused<long *>(&value)));
}
