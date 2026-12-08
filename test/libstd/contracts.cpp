// <contracts> ([support.contracts]). The violations are checked where the compiler implements P2900, with the
// observe semantic, so that the program goes on after the handler.
#include "../libstd_harness/harness.h"

#include <contracts>
#include <type_traits>

using namespace std::contracts;

static_assert(static_cast<int>(assertion_kind::pre) == 1 && static_cast<int>(assertion_kind::assert) == 3);
static_assert(static_cast<int>(evaluation_semantic::ignore) == 1 && static_cast<int>(evaluation_semantic::quick_enforce) == 4);
static_assert(static_cast<int>(detection_mode::predicate_false) == 1);
static_assert(!std::is_copy_constructible_v<contract_violation> && !std::is_copy_assignable_v<contract_violation>);
static_assert(!std::is_default_constructible_v<contract_violation>);

#if defined(__cpp_lib_contracts)
// Also compiled for AVR: a precondition with the default semantic, which references the handler of the runtime
int etl_contract_probe(const int x) pre(x > 0) { return x; }
#endif

#if defined(ETL_TEST_CONTRACT_VIOLATIONS)
static_assert(__cpp_lib_contracts == 202502L);

namespace {

struct record {
    int count;
    assertion_kind kind;
    evaluation_semantic semantic;
    detection_mode mode;
    detection_mode gcc_mode;
    bool terminating;
    unsigned long line;
    const char *comment;
    const char *file;
} last;

int checked(const int x) pre(x > 0) post(result : result < 10) {
    contract_assert(x != 3);
    return x;
}
constexpr unsigned long checked_line = __LINE__ - 4;

bool equal(const char *a, const char *b) {
    while (*a && *a == *b)
        ++a, ++b;
    return *a == *b;
}

} // namespace

// The replacement of the handler of the runtime
void handle_contract_violation(const contract_violation &v) {
    last = {last.count + 1,     v.kind(),
            v.semantic(),       v.detection_mode(),
            v.is_terminating(), v.location().line(),
            v.comment(),        v.location().file_name()};
}

TEST_CASE("contract violations reach the handler") {
    CHECK_EQ(checked(5), 5);
    CHECK_EQ(last.count, 0);

    CHECK_EQ(checked(0), 0);
    CHECK_EQ(last.count, 1);
    CHECK(last.kind == assertion_kind::pre);
    CHECK(last.semantic == evaluation_semantic::observe);
    CHECK(last.mode == detection_mode::predicate_false);
    CHECK(last.gcc_mode == last.mode);
    CHECK(!last.terminating);
    CHECK_EQ(last.line, checked_line);
    CHECK(equal(last.comment, "x > 0"));
    CHECK(*last.file != '\0');

    checked(12);
    CHECK_EQ(last.count, 2);
    CHECK(last.kind == assertion_kind::post);

    checked(3);
    CHECK_EQ(last.count, 3);
    CHECK(last.kind == assertion_kind::assert);
    CHECK_EQ(last.line, checked_line + 1);
}
#else
TEST_CASE("contract types") {
    CHECK(sizeof(assertion_kind) == 2);
#if defined(__cpp_lib_contracts)
    CHECK_EQ(etl_contract_probe(1), 1); // links with the default handler
#endif
}
#endif
