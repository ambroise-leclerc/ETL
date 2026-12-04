// Regression tests of the BDD runner: every leaf path starts from a new state, and code around the sections
// runs on each path.
#include "bdd.h"

namespace {

int runs = 0;
int leaves[4] = {};
int trailing = 0;

const auto isolation = bdd::scenario("sibling branches do not share mutations", "[harness]", [] {
    ++runs;
    int value = 1;

    bdd::given("a value", [&] {
        value += 10;
        bdd::when("the first branch changes it", [&] {
            value += 100;
            bdd::then("it sees its own changes", [&] {
                ++leaves[0];
                bdd::require(value == 111);
            });
        });
        bdd::when("the second branch reads it", [&] {
            bdd::then("the first branch left nothing", [&] {
                ++leaves[1];
                bdd::require(value == 11);
                value = 0;
            });
            bdd::then("neither did the previous leaf", [&] {
                ++leaves[2];
                bdd::require(value == 11);
            });
        });
        ++trailing;
    });
    bdd::given("another context", [&] {
        ++leaves[3];
        bdd::require_false(value != 1);
    });
});

const auto paths = bdd::scenario("every leaf path ran once, from the start of the scenario", "[harness]", [] {
    bdd::require(runs == 4, "runs == 4");
    bdd::require(leaves[0] == 1 && leaves[1] == 1 && leaves[2] == 1 && leaves[3] == 1, "each leaf ran once");
    bdd::require(trailing == 3, "code after the sections runs on each path");
});

struct Expected {};

const auto exceptions = bdd::scenario("an expected exception", "[harness]", [] {
    bdd::when("it is thrown",
              [] { bdd::then("the requirement holds", [] { bdd::require_throws<Expected>([] { throw Expected{}; }); }); });
});

} // namespace
