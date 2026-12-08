/// @brief typeid, the virtual tables of abstract classes and local statics. Run on the host and on the AVR target, as
/// abi_dynamic_cast.cpp.
#include "../libstd_harness/harness.h"
#include "abi_fixtures.h"

#include <typeinfo>

namespace {

struct Shape {
    virtual ~Shape() = default;
};
struct Polygon : Shape {};
struct Triangle : Polygon {};
struct Top {
    virtual ~Top() = default;
};
struct West : virtual Top {};
struct East : virtual Top {};
struct Diamond : West, East {};

// Their virtual tables refer to the functions of the ABI for pure and deleted virtual functions
struct Runner {
    virtual int run() = 0;
    virtual void gone() = delete;
};
struct Sprinter : Runner {
    int run() override { return 9; }
};

enum class Color { red };
struct Plain {
    int member;
    void method() {}
};

} // namespace

TEST_CASE("typeid") {
    Triangle triangle;
    Shape *shape = opaque<Shape>(&triangle);
    CHECK(typeid(*shape) == typeid(Triangle));
    CHECK(typeid(*shape) != typeid(Polygon));
    CHECK(typeid(shape) == typeid(Shape *));
    CHECK(typeid(*shape).name()[0] != '\0');
    Diamond diamond;
    CHECK(typeid(*opaque<Top>(&diamond)) == typeid(Diamond));
    // Each kind of descriptor links, and differs from the others
    const std::type_info *const kinds[] = {
        &typeid(int),   &typeid(const char *), &typeid(int[2]),   &typeid(void(int)),         &typeid(Color),
        &typeid(Plain), &typeid(int Plain::*), &typeid(Plain **), &typeid(void (Plain::*)()), &typeid(decltype(nullptr))};
    for (const std::type_info *left : kinds) {
        for (const std::type_info *right : kinds) {
            CHECK((*opaque(left) == *opaque(right)) == (left == right));
        }
    }
}

TEST_CASE("pure and deleted virtual functions") {
    Sprinter sprinter;
    CHECK_EQ(opaque<Runner>(&sprinter)->run(), 9);
}

TEST_CASE("local static") {
    static unsigned char calls;
    struct Once {
        static int value() {
            static const int result = (++calls, *opaque(&calls) + 40);
            return result;
        }
    };
    CHECK_EQ(Once::value(), 41);
    CHECK_EQ(Once::value(), 41);
    CHECK_EQ(calls, 1);
}
