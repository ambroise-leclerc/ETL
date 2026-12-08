/// @brief dynamic_cast. The host runs it against its own C++ ABI, which checks the expectations; the AVR target runs it
/// against the ETLStd one.
#include "../libstd_harness/harness.h"
#include "abi_fixtures.h"

namespace {

struct Shape {
    int shape = 1;
    virtual ~Shape() = default;
};
struct Polygon : Shape {};
struct Triangle : Polygon {};
struct Circle : Shape {};

struct Left {
    int left = 2;
    virtual ~Left() = default;
};
struct Right {
    int right = 3;
    virtual ~Right() = default;
};
struct Both : Left, Right {};

struct Top {
    int top = 4;
    virtual ~Top() = default;
};
struct West : virtual Top {
    int west = 5;
};
struct East : virtual Top {
    int east = 6;
};
struct Diamond : West, East {
    int diamond = 7;
};

struct Part {
    int part = 8;
    virtual ~Part() = default;
};
struct First : Part {};
struct Second : Part {};
struct Twice : First, Second, Right {};

struct Observer;
static unsigned char seen_in_constructor;
struct Observer {
    virtual ~Observer() = default;
    Observer();
};
struct Observed : Observer {};
Observer::Observer() { seen_in_constructor = dynamic_cast<Observed *>(opaque<Observer>(this)) == nullptr ? 1 : 2; }

} // namespace

TEST_CASE("dynamic_cast along single inheritance") {
    Triangle triangle;
    Shape *shape = opaque<Shape>(&triangle);
    CHECK(dynamic_cast<Polygon *>(shape) == static_cast<Polygon *>(&triangle));
    CHECK(dynamic_cast<Triangle *>(shape) == &triangle);
    CHECK(dynamic_cast<Circle *>(shape) == nullptr);
    CHECK(dynamic_cast<Triangle &>(*shape).shape == 1);
    CHECK(dynamic_cast<Triangle *>(opaque<Shape>(nullptr)) == nullptr);
}

TEST_CASE("dynamic_cast with multiple inheritance") {
    Both both;
    Right *right = opaque<Right>(&both);
    CHECK(dynamic_cast<Both *>(right) == &both);
    CHECK(dynamic_cast<Left *>(right) == static_cast<Left *>(&both));
    CHECK(dynamic_cast<Right *>(opaque<Left>(&both)) == static_cast<Right *>(&both));
    CHECK(dynamic_cast<void *>(right) == static_cast<void *>(&both));
    Right alone;
    CHECK(dynamic_cast<Left *>(opaque<Right>(&alone)) == nullptr);
}

TEST_CASE("dynamic_cast with a virtual base") {
    Diamond diamond;
    Top *top = opaque<Top>(&diamond);
    CHECK(dynamic_cast<Diamond *>(top) == &diamond);
    CHECK(dynamic_cast<West *>(top) == static_cast<West *>(&diamond));
    CHECK(dynamic_cast<East *>(top) == static_cast<East *>(&diamond));
    CHECK(dynamic_cast<East *>(opaque<West>(&diamond)) == static_cast<East *>(&diamond));
    CHECK_EQ(dynamic_cast<East *>(top)->east, 6);
    West west;
    CHECK(dynamic_cast<East *>(opaque<Top>(&west)) == nullptr);
    CHECK(dynamic_cast<West *>(opaque<Top>(&west)) == &west);
}

TEST_CASE("dynamic_cast with a repeated base") {
    Twice twice;
    First *first = &twice;
    Second *second = &twice;
    Part *in_second = opaque<Part>(static_cast<Part *>(second));
    CHECK(dynamic_cast<Second *>(in_second) == second);
    CHECK(dynamic_cast<First *>(in_second) == first);
    CHECK(dynamic_cast<Twice *>(in_second) == &twice);
    // Part is an ambiguous base of Twice
    CHECK(dynamic_cast<Part *>(opaque<Right>(&twice)) == nullptr);
}

TEST_CASE("dynamic_cast during construction") {
    Observed observed;
    CHECK_EQ(seen_in_constructor, 1);
}
