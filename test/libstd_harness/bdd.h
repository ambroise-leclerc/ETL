// BDD scenarios on top of the test core of harness.h, in plain C++23: no macro, no C++ library header.
//
//   const auto name = bdd::scenario("title", "[tag]", [] {      // the tags are optional
//       Fifo fifo;                                              // a new state for every leaf path
//       bdd::given("an empty fifo", [&] {
//           bdd::when("a byte is pushed", [&] {
//               fifo.push(1);
//               bdd::then("it is not empty", [&] { bdd::require(!fifo.empty()); });
//           });
//       });
//   });
//
//   require(condition [, label])            abandons the path when the condition is false
//   require_false(condition [, label])
//   require_throws<Exception>(lambda [, label])   needs exceptions
//
// A scenario is executed once per leaf path, as sections are entered one at a time (see harness.h).
// Failures report the file, the line and the BDD path; the label stands for the expression text.
// With -fno-exceptions a failed requirement is recorded and the path continues.
#pragma once

#include "harness.h"

namespace bdd {

/// A scenario registered during static initialization. Declare it as a namespace-scope constant.
struct Scenario {
    etl_harness::TestCase test;

    Scenario(const char *title, const char *tags, void (*function)(), const char *file, int line)
        : test{title, file, line, function, nullptr, tags} {
        etl_harness::Registrar registrar{test};
    }
    Scenario(const Scenario &) = delete;
    Scenario &operator=(const Scenario &) = delete;
};

[[nodiscard]] inline Scenario scenario(const char *title, const char *tags, void (*function)(),
                                       const char *file = __builtin_FILE(), int line = __builtin_LINE()) {
    return Scenario{title, tags, function, file, line};
}

[[nodiscard]] inline Scenario scenario(const char *title, void (*function)(), const char *file = __builtin_FILE(),
                                       int line = __builtin_LINE()) {
    return Scenario{title, "", function, file, line};
}

namespace detail {
template <typename Body> void section(const char *kind, const char *name, Body &body, const char *file, int line) {
    if (etl_harness::enterSection(kind, name, file, line)) {
        etl_harness::SectionExit exit;
        body();
        exit.completed = true;
    }
}

inline void verify(bool ok, const char *kind, const char *label, const char *file, int line) {
    ++etl_harness::checks;
    if (!ok) {
        etl_harness::fail(file, line, kind, label);
#if defined(__cpp_exceptions)
        throw etl_harness::RequireFailed{};
#endif
    }
}
} // namespace detail

template <typename Body>
void given(const char *name, Body &&body, const char *file = __builtin_FILE(), int line = __builtin_LINE()) {
    detail::section("GIVEN", name, body, file, line);
}

template <typename Body>
void when(const char *name, Body &&body, const char *file = __builtin_FILE(), int line = __builtin_LINE()) {
    detail::section("WHEN", name, body, file, line);
}

template <typename Body>
void and_when(const char *name, Body &&body, const char *file = __builtin_FILE(), int line = __builtin_LINE()) {
    detail::section("AND_WHEN", name, body, file, line);
}

template <typename Body>
void then(const char *name, Body &&body, const char *file = __builtin_FILE(), int line = __builtin_LINE()) {
    detail::section("THEN", name, body, file, line);
}

template <typename Condition>
void require(const Condition &condition, const char *label = "", const char *file = __builtin_FILE(),
             int line = __builtin_LINE()) {
    detail::verify(static_cast<bool>(condition), "require", label, file, line);
}

template <typename Condition>
void require_false(const Condition &condition, const char *label = "", const char *file = __builtin_FILE(),
                   int line = __builtin_LINE()) {
    detail::verify(!static_cast<bool>(condition), "require_false", label, file, line);
}

#if defined(__cpp_exceptions)
template <typename Exception, typename Action>
void require_throws(Action &&action, const char *label = "", const char *file = __builtin_FILE(), int line = __builtin_LINE()) {
    bool thrown = false;
    try {
        action();
        // NOLINTNEXTLINE(bugprone-empty-catch): any other exception leaves thrown false
    } catch (const Exception &) { thrown = true; } catch (...) {
    }
    detail::verify(thrown, "require_throws", label, file, line);
}
#endif

} // namespace bdd
