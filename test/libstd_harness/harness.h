// Minimal standalone test harness for the libstd suites.
//
// It uses only C headers and compiler language features, so it can be compiled next to the canonical
// ETLStd headers (-ffreestanding -nostdinc++) without the host C++ standard library, as well as next to it.
// The host mode is the one test core of the repository: the BDD scenarios of bdd.h (scenario / given / when /
// then / require) register in the same list and use the same counters and diagnostics.
//
//   TEST_CASE("title")      registers the function body that follows (extra arguments are ignored)
//   CHECK(expr)             records a failure with file and line when expr is false
//   CHECK_EQ(a, b)          same for a == b, printing both values when they are convertible to long long
//   CHECK_THROWS_AS(e, T)   expects the evaluation of e to throw an exception of type T
//
// main() lives in main.cpp and returns non-zero if any check failed. Command line of the host executables:
//   [--list-tests] [filter...]   filter: '[tag]', '~[tag]' (excluded), a title, or a title prefix ending with '*'
//
// With ETL_HARNESS_SIM the suites run on a simulated AVR (test/avr/).
// With ETL_HARNESS_COMPILE_ONLY (AVR builds) test bodies are only compiled: static assertions are checked,
// no check is executed.
#pragma once

#ifdef ETL_HARNESS_COMPILE_ONLY

#define ETL_HARNESS_CONCAT_(a, b) a##b
#define ETL_HARNESS_CONCAT(a, b) ETL_HARNESS_CONCAT_(a, b)
#define TEST_CASE(title, ...) [[maybe_unused]] static void ETL_HARNESS_CONCAT(etl_test_, __LINE__)()
#define CHECK(expression) static_cast<void>(expression)
#define CHECK_EQ(left, right) static_cast<void>((left) == (right))
#define CHECK_THROWS_AS(expression, exceptionType) static_cast<void>(expression)

#elif defined(ETL_HARNESS_SIM)

// Simulated AVR target (simavr): output goes to the simulator console register declared in
// test/avr/sim_mcu.c. Failures report their line only, to spare SRAM.
#include <avr/interrupt.h>
#include <avr/io.h>
#include <avr/sleep.h>

namespace etl_harness {

inline void put(const char *text) {
    while (*text)
        GPIOR0 = *text++;
}
inline void endLine() { GPIOR0 = '\r'; }
inline void put(unsigned long value) {
    char digits[11];
    char *first = digits + sizeof(digits) - 1;
    *first = '\0';
    do {
        *--first = static_cast<char>('0' + value % 10);
        value /= 10;
    } while (value != 0);
    put(first);
}

struct TestCase {
    const char *title;
    void (*function)();
    TestCase *next;
};

inline TestCase *firstTest = nullptr;
inline TestCase *lastTest = nullptr;
inline unsigned checks = 0;
inline unsigned failures = 0;

struct Registrar {
    Registrar(TestCase &test) {
        if (lastTest)
            lastTest->next = &test;
        else
            firstTest = &test;
        lastTest = &test;
    }
};

inline void check(bool ok, unsigned line) {
    ++checks;
    if (!ok) {
        ++failures;
        put("failed check, line ");
        put(line);
        endLine();
    }
}

/// Runs the test cases, then stops the simulator: sleeping with interrupts disabled ends simavr.
[[noreturn]] inline void run() {
    unsigned tests = 0;
    for (TestCase *test = firstTest; test; test = test->next) {
        const unsigned failuresBefore = failures;
        test->function();
        cli();
        ++tests;
        put(failures == failuresBefore ? "[ok] " : "[FAILED] ");
        put(test->title);
        endLine();
    }
    put(tests);
    put(" test cases, ");
    put(checks);
    put(" checks, ");
    put(failures);
    put(" failed");
    endLine();
    put(failures == 0 && tests != 0 ? "PASS" : "FAIL");
    endLine();
    cli();
    set_sleep_mode(SLEEP_MODE_PWR_DOWN);
    sleep_enable();
    for (;;)
        sleep_cpu();
}

} // namespace etl_harness

#define ETL_HARNESS_CONCAT_(a, b) a##b
#define ETL_HARNESS_CONCAT(a, b) ETL_HARNESS_CONCAT_(a, b)

#define TEST_CASE(title, ...)                                                                                   \
    static void ETL_HARNESS_CONCAT(etl_test_, __LINE__)();                                                      \
    static etl_harness::TestCase ETL_HARNESS_CONCAT(etl_test_case_, __LINE__){title, ETL_HARNESS_CONCAT(etl_test_, __LINE__), nullptr}; \
    static etl_harness::Registrar ETL_HARNESS_CONCAT(etl_registrar_, __LINE__){ETL_HARNESS_CONCAT(etl_test_case_, __LINE__)}; \
    static void ETL_HARNESS_CONCAT(etl_test_, __LINE__)()

#define CHECK(expression) etl_harness::check(static_cast<bool>(expression), __LINE__)
#define CHECK_EQ(left, right) etl_harness::check((left) == (right), __LINE__)
#if defined(__cpp_exceptions)
#define CHECK_THROWS_AS(expression, exceptionType)                                                              \
    do {                                                                                                        \
        bool etl_harness_thrown = false;                                                                        \
        try {                                                                                                   \
            static_cast<void>(expression);                                                                      \
        } catch (const exceptionType &) { etl_harness_thrown = true; } catch (...) {                            \
        }                                                                                                       \
        etl_harness::check(etl_harness_thrown, __LINE__);                                                       \
    } while (false)
#endif

#else

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace etl_harness {

struct TestCase {
    const char *title;
    const char *file;
    int line;
    void (*function)();
    TestCase *next;
    const char *tags = "";
};

inline TestCase *firstTest = nullptr;
inline TestCase *lastTest = nullptr;
inline int checks = 0;
inline int failures = 0;

struct Registrar {
    Registrar(TestCase &test) {
        if (lastTest)
            lastTest->next = &test;
        else
            firstTest = &test;
        lastTest = &test;
    }
};

// BDD sections. A test function runs once per leaf path: each run enters, below every section, the first
// child section which still has paths to run, and skips its siblings. Every path thus starts from a new
// state: the code of the enclosing sections is executed again.
struct Section {
    const char *kind;
    const char *name;
    const char *file;
    int line;
    Section *parent;
    Section *firstChild;
    Section *next;
    bool done;
    bool childEntered; ///< in the current run
};

inline Section rootSection{};
inline Section *currentSection = &rootSection;
inline Section *failedSection = nullptr; ///< innermost section left by an exception during the current run
inline const TestCase *currentTest = nullptr;
inline bool progressed = false; ///< a section was completed during the current run

/// Thrown by bdd::require to abandon the current path.
struct RequireFailed {};

inline bool childrenDone(const Section &section) {
    for (const Section *child = section.firstChild; child; child = child->next)
        if (!child->done)
            return false;
    return true;
}

/// Returns true when the section has to be executed in the current run.
inline bool enterSection(const char *kind, const char *name, const char *file, int line) {
    Section **link = &currentSection->firstChild;
    while (*link && !((*link)->line == line && strcmp((*link)->name, name) == 0 && strcmp((*link)->file, file) == 0))
        link = &(*link)->next;
    if (!*link) {
        *link = static_cast<Section *>(malloc(sizeof(Section)));
        if (!*link)
            abort();
        **link = Section{kind, name, file, line, currentSection, nullptr, nullptr, false, false};
    }
    Section *section = *link;
    if (section->done || currentSection->childEntered)
        return false;
    currentSection->childEntered = true;
    section->childEntered = false;
    currentSection = section;
    return true;
}

/// Leaves the current section, even when its body is left by an exception.
struct SectionExit {
    bool completed = false;
    ~SectionExit() {
        Section *section = currentSection;
        if (completed) {
            section->done = childrenDone(*section);
        } else if (!failedSection) {
            failedSection = section;
            section->done = true;
        }
        progressed = progressed || section->done;
        currentSection = section->parent;
    }
};

inline void freeSections(Section *section) {
    while (section) {
        Section *next = section->next;
        freeSections(section->firstChild);
        free(section);
        section = next;
    }
}

inline void printSections(const Section *section) {
    if (!section || section == &rootSection)
        return;
    printSections(section->parent);
    fprintf(stderr, "    %s: %s\n", section->kind, section->name);
}

/// Prints the BDD path of a failure: the test title, then the sections down to the given one.
inline void printPath(const Section *section) {
    if (!currentTest)
        return;
    fprintf(stderr, "    SCENARIO: %s\n", currentTest->title);
    printSections(section);
}

template <typename T> void print(const char *label, const T &value) {
    if constexpr (requires { static_cast<long long>(value); })
        fprintf(stderr, "    %s = %lld\n", label, static_cast<long long>(value));
}

inline void fail(const char *file, int line, const char *message, const char *expression) {
    ++failures;
    fprintf(stderr, "%s:%d: %s(%s) failed\n", file, line, message, expression);
    printPath(currentSection);
}

/// Executes every leaf path of a test and returns their number.
inline int runPaths(TestCase &test) {
    currentTest = &test;
    rootSection = Section{};
    int paths = 0;
    do {
        currentSection = &rootSection;
        failedSection = nullptr;
        progressed = false;
        rootSection.childEntered = false;
        bool completed = false;
#if defined(__cpp_exceptions)
        try {
            test.function();
            completed = true;
        } catch (const RequireFailed &) { // NOLINT(bugprone-empty-catch): already reported by require
        } catch (...) {
            ++failures;
            fprintf(stderr, "%s:%d: unexpected exception in TEST_CASE(%s) failed\n", test.file, test.line, test.title);
            printPath(failedSection);
        }
#else
        test.function();
        completed = true;
#endif
        // A failure outside of any section ends the test; one inside a section leaves its siblings to run.
        rootSection.done = completed ? childrenDone(rootSection) : !failedSection;
        ++paths;
    } while (!rootSection.done && progressed);
    if (!rootSection.done)
        fail(test.file, test.line, "sections never executed in", test.title);
    freeSections(rootSection.firstChild);
    rootSection = Section{};
    currentSection = &rootSection;
    currentTest = nullptr;
    return paths;
}

inline bool matches(const TestCase &test, const char *filter) {
    if (filter[0] == '[')
        return strstr(test.tags, filter) != nullptr;
    const size_t length = strlen(filter);
    if (length != 0 && filter[length - 1] == '*')
        return strncmp(test.title, filter, length - 1) == 0;
    return strcmp(test.title, filter) == 0;
}

/// A test runs when it matches none of the '~' filters and, if there are others, one of them.
inline bool selected(const TestCase &test, int count, char **filters) {
    bool hasInclusion = false;
    bool included = false;
    for (int i = 0; i < count; ++i) {
        const char *filter = filters[i];
        if (filter[0] == '~') {
            if (matches(test, filter + 1))
                return false;
        } else if (filter[0] != '-') {
            hasInclusion = true;
            included = included || matches(test, filter);
        }
    }
    return included || !hasInclusion;
}

inline int run(int argc = 0, char **argv = nullptr) {
    bool list = false;
    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--list-tests") == 0) {
            list = true;
        } else if (argv[i][0] == '-') {
            fprintf(stderr, "unknown option %s\nusage: %s [--list-tests] [[tag] | ~[tag] | title | prefix*]...\n", argv[i],
                    argv[0]);
            return 2;
        }
    }
    const int filterCount = argc > 1 ? argc - 1 : 0;
    char **filters = argc > 1 ? argv + 1 : nullptr;

    int tests = 0;
    int paths = 0;
    for (TestCase *test = firstTest; test; test = test->next) {
        if (!selected(*test, filterCount, filters))
            continue;
        ++tests;
        if (list) {
            printf("%s%s%s\n", test->title, *test->tags ? "  " : "", test->tags);
            continue;
        }
        const int failuresBefore = failures;
        const int checksBefore = checks;
        const int testPaths = runPaths(*test);
        paths += testPaths;
        fprintf(stderr, "[%s] %s (%d paths, %d checks)\n", failures == failuresBefore ? "ok" : "FAILED", test->title,
                testPaths, checks - checksBefore);
    }
    if (filterCount > (list ? 1 : 0) && tests == 0) {
        fprintf(stderr, "no test matches the filters\n");
        return 2;
    }
    if (list)
        printf("%d test cases\n", tests);
    else
        fprintf(stderr, "%d test cases, %d paths, %d checks, %d failed\n", tests, paths, checks, failures);
    return failures == 0 ? 0 : 1;
}

} // namespace etl_harness

#define ETL_HARNESS_CONCAT_(a, b) a##b
#define ETL_HARNESS_CONCAT(a, b) ETL_HARNESS_CONCAT_(a, b)

#define TEST_CASE(title, ...)                                                                                   \
    static void ETL_HARNESS_CONCAT(etl_test_, __LINE__)();                                                      \
    static etl_harness::TestCase ETL_HARNESS_CONCAT(etl_test_case_, __LINE__){title, __FILE__, __LINE__, ETL_HARNESS_CONCAT(etl_test_, __LINE__), nullptr}; \
    static etl_harness::Registrar ETL_HARNESS_CONCAT(etl_registrar_, __LINE__){ETL_HARNESS_CONCAT(etl_test_case_, __LINE__)}; \
    static void ETL_HARNESS_CONCAT(etl_test_, __LINE__)()

#define CHECK(expression)                                                                                       \
    do {                                                                                                        \
        ++etl_harness::checks;                                                                                  \
        if (!(expression))                                                                                      \
            etl_harness::fail(__FILE__, __LINE__, "CHECK", #expression);                                        \
    } while (false)

#define CHECK_EQ(left, right)                                                                                   \
    do {                                                                                                        \
        ++etl_harness::checks;                                                                                  \
        const auto &etlLeft = (left);                                                                           \
        const auto &etlRight = (right);                                                                         \
        if (!(etlLeft == etlRight)) {                                                                           \
            etl_harness::fail(__FILE__, __LINE__, "CHECK_EQ", #left ", " #right);                               \
            etl_harness::print("left ", etlLeft);                                                               \
            etl_harness::print("right", etlRight);                                                              \
        }                                                                                                       \
    } while (false)

#define CHECK_THROWS_AS(expression, exceptionType)                                                              \
    do {                                                                                                        \
        ++etl_harness::checks;                                                                                  \
        bool etlThrown = false;                                                                                 \
        try {                                                                                                   \
            (void)(expression);                                                                                 \
        } catch (const exceptionType &) {                                                                       \
            etlThrown = true;                                                                                   \
        } catch (...) {                                                                                         \
        }                                                                                                       \
        if (!etlThrown)                                                                                         \
            etl_harness::fail(__FILE__, __LINE__, "CHECK_THROWS_AS", #expression ", " #exceptionType);          \
    } while (false)

#endif // ETL_HARNESS_COMPILE_ONLY / ETL_HARNESS_SIM
