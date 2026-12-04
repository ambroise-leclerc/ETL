// <source_location> ([support.srcloc])
#include "../libstd_harness/harness.h"

#include <source_location>

using std::source_location;

static_assert(__cpp_lib_source_location == 201907L);
static_assert(__is_nothrow_constructible(source_location));
static_assert(__is_nothrow_constructible(source_location, source_location &&));
static_assert(__is_nothrow_assignable(source_location &, source_location &&));
static_assert(noexcept(source_location::current()) && noexcept(source_location().line()));
static_assert(__is_same(decltype(source_location().line()), uint_least32_t));
static_assert(__is_same(decltype(source_location().column()), uint_least32_t));

constexpr bool equal(const char *a, const char *b) { return __builtin_strcmp(a, b) == 0; }

static_assert(source_location().line() == 0 && source_location().column() == 0);
static_assert(equal(source_location().file_name(), "") && equal(source_location().function_name(), ""));

constexpr source_location caller(source_location location = source_location::current()) { return location; }

// The line only: gcov cannot report code attributed to a file which does not exist
#line 100
constexpr source_location here() { return caller(); }
static_assert(here().line() == 100 && here().column() > 0);
static_assert(equal(here().file_name(), __FILE__));
constexpr bool contains(const char *text, const char *part) {
    const auto length = __builtin_strlen(part);
    for (; *text != '\0'; ++text) {
        if (__builtin_strncmp(text, part, length) == 0) {
            return true;
        }
    }
    return false;
}
static_assert(contains(here().function_name(), "here"));

TEST_CASE("a default argument locates the caller", "[libstd][support]") {
    const unsigned line = __LINE__ + 1;
    const source_location location = caller();
    CHECK_EQ(location.line(), line);
    CHECK(equal(location.file_name(), __FILE__));
}
