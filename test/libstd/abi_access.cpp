/// @brief dynamic_cast through private, protected and public bases. Run on the host and on the AVR target, as
/// abi_dynamic_cast.cpp.
#include "../libstd_harness/harness.h"
#include "abi_fixtures.h"

namespace {

struct Shape {
    virtual ~Shape() = default;
};
struct Left {
    virtual ~Left() = default;
};
struct Right {
    virtual ~Right() = default;
};
struct Top {
    virtual ~Top() = default;
};

struct Hidden : private Left, public Right {
    Left *left() { return this; }
};
struct Guarded : protected Shape {
    Shape *shape_base() { return this; }
};

// A virtual base reached by a private path and by a public one
struct Closed : private virtual Top {};
struct Open : public virtual Top {};
struct Mixed : Closed, Open {};

// The public path from Detached to Top goes through Open, whatever the order of the bases
struct Detached : protected virtual Top {};
struct Holder : protected virtual Top, public virtual Detached {};
struct OpenFirst : Open, public virtual Holder {};
struct OpenLast : public virtual Holder, public Open {};

} // namespace

TEST_CASE("dynamic_cast respects access") {
    Hidden hidden;
    CHECK(dynamic_cast<Left *>(opaque<Right>(&hidden)) == nullptr);
    CHECK(dynamic_cast<Hidden *>(opaque(hidden.left())) == nullptr);
    CHECK(dynamic_cast<Right *>(opaque(hidden.left())) == nullptr);
    Guarded guarded;
    CHECK(dynamic_cast<Guarded *>(opaque(guarded.shape_base())) == nullptr);
    Mixed mixed;
    Top *top = static_cast<Open *>(&mixed);
    CHECK(dynamic_cast<Mixed *>(opaque(top)) == &mixed);
    CHECK(dynamic_cast<Open *>(opaque(top)) == static_cast<Open *>(&mixed));
}

TEST_CASE("dynamic_cast does not depend on the order of the bases") {
    OpenLast last;
    Top *top = static_cast<Open *>(&last);
    CHECK(dynamic_cast<Detached *>(opaque(top)) == static_cast<Detached *>(&last));
#ifdef ETL_HARNESS_SIM
    // libstdc++ answers nullptr to the same conversion with this order, against [expr.dynamic.cast]
    OpenFirst first;
    top = static_cast<Open *>(&first);
    CHECK(dynamic_cast<Detached *>(opaque(top)) == static_cast<Detached *>(&first));
#endif
}
