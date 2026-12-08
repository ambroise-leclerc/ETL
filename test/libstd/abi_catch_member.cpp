/// @brief Exceptions of function pointer, pointer to member, nullptr and fundamental types. Run on the host and on the
/// AVR target, as abi_catch.cpp.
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
struct Plain {
    int member = 4;
    void method() {}
};

void relaxed() {}
void strict() noexcept {}

} // namespace

TEST_CASE("function pointers") {
    CHECK((taken<void (*)()>(&strict, static_cast<void (*)()>(&strict))));
    CHECK((refused<void (*)() noexcept>(&relaxed)));
    CHECK((refused<void *>(&relaxed)));
}

TEST_CASE("pointers to members") {
    CHECK((taken<int Plain::*>(&Plain::member, &Plain::member)));
    CHECK((taken<const int Plain::*>(&Plain::member, static_cast<const int Plain::*>(&Plain::member))));
    CHECK((refused<long Plain::*>(&Plain::member)));
    CHECK((refused<int Both::*>(&Left::left)));
    CHECK((taken<void (Plain::*)()>(&Plain::method, &Plain::method)));
}

TEST_CASE("nullptr and fundamental types") {
    CHECK((taken<int *>(nullptr, static_cast<int *>(nullptr))));
    CHECK((taken<int Plain::*>(nullptr, static_cast<int Plain::*>(nullptr))));
    CHECK((taken<void (Plain::*)()>(nullptr, static_cast<void (Plain::*)()>(nullptr))));
    CHECK((refused<int>(nullptr)));
    CHECK((refused<long>(1)));
    CHECK((taken<char>('x', 'x')));
}
