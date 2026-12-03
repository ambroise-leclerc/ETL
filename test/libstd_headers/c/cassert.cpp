// <cassert> alone: self-contained, expected macros and namespace declarations.
#include <cassert>

#ifndef assert
#error "assert must be a macro"
#endif

int checked(int value) {
    assert(value > 0);
    return value;
}

// A second inclusion redefines assert according to NDEBUG
#define NDEBUG
#include <cassert>

constexpr int unchecked(int value) {
    assert(false);
    return value;
}
static_assert(unchecked(1) == 1);
