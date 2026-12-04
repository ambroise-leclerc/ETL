// Intentional failures: CTest checks the exit status and the diagnostics (file, line and BDD path).
#include "bdd.h"

namespace {

struct Expected {};

const auto failing = bdd::scenario("intentional failures", [] {
    bdd::given("a false assertion", [] { bdd::then("it is reported", [] { bdd::require(1 + 1 == 3, "1 + 1 == 3"); }); });
    bdd::given("a missing exception",
               [] { bdd::when("nothing is thrown", [] { bdd::require_throws<Expected>([] {}, "no throw"); }); });
    bdd::given("an unexpected exception", [] { throw 42; });
});

const auto after = bdd::scenario("execution continues after failures", [] { bdd::require(etl_harness::failures == 3); });

} // namespace
