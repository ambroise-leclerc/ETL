// <stdexcept> ([std.exceptions]). Run on the host and on the AVR target.
#include "../libstd_harness/harness.h"

#include <new>
#include <stdexcept>
#include <string>
#include <type_traits>

#include <stdlib.h>
#include <string.h>

// Counts the blocks which the program holds: the messages are the only allocations of this file
static int blocks = 0;
void *operator new(std::size_t size) {
    void *const block = malloc(size != 0 ? size : 1);
    if (block == nullptr)
        std::terminate();
    ++blocks;
    return block;
}
void operator delete(void *block) noexcept {
    if (block != nullptr)
        --blocks;
    free(block);
}
void operator delete(void *block, std::size_t) noexcept { operator delete(block); }

namespace {

// [std.exceptions]: two constructors each, both explicit, and no default constructor
template <typename E, typename Base> constexpr bool conforming() {
    return std::is_base_of_v<Base, E> && std::is_base_of_v<std::exception, E> &&
           std::is_constructible_v<E, const char *> && std::is_constructible_v<E, const std::string &> &&
           !std::is_convertible_v<const char *, E> && !std::is_convertible_v<const std::string &, E> &&
           !std::is_default_constructible_v<E> && std::is_nothrow_copy_constructible_v<E> &&
           std::is_nothrow_copy_assignable_v<E> && std::has_virtual_destructor_v<E> &&
           noexcept(std::declval<const E &>().what());
}
static_assert(conforming<std::logic_error, std::exception>() && conforming<std::runtime_error, std::exception>());
static_assert(conforming<std::domain_error, std::logic_error>() && conforming<std::invalid_argument, std::logic_error>());
static_assert(conforming<std::length_error, std::logic_error>() && conforming<std::out_of_range, std::logic_error>());
static_assert(conforming<std::range_error, std::runtime_error>() && conforming<std::overflow_error, std::runtime_error>());
static_assert(conforming<std::underflow_error, std::runtime_error>());
static_assert(!std::is_base_of_v<std::logic_error, std::runtime_error> && !std::is_base_of_v<std::runtime_error, std::logic_error>);

bool says(const std::exception &error, const char *expected) { return strcmp(error.what(), expected) == 0; }

template <typename E> bool describes() {
    const E fromCharacters("characters");
    const std::string text("a string");
    const E fromString(text);
    return says(fromCharacters, "characters") && says(fromString, "a string");
}

} // namespace

TEST_CASE("each class reports the message it was given") {
    CHECK(describes<std::logic_error>());
    CHECK(describes<std::domain_error>());
    CHECK(describes<std::invalid_argument>());
    CHECK(describes<std::length_error>());
    CHECK(describes<std::out_of_range>());
    CHECK(describes<std::runtime_error>());
    CHECK(describes<std::range_error>());
    CHECK(describes<std::overflow_error>());
    CHECK(describes<std::underflow_error>());
    CHECK_EQ(blocks, 0);
}

TEST_CASE("the message is a copy, which outlives its source") {
    char buffer[8] = "first";
    const std::logic_error error(buffer);
    strcpy(buffer, "second");
    CHECK(says(error, "first"));

    const std::runtime_error *kept = nullptr;
    {
        const std::string text("gone");
        kept = new std::runtime_error(text);
    }
    CHECK(says(*kept, "gone"));
    delete kept;
}

TEST_CASE("the copies of an exception share its message") {
    {
        const std::out_of_range *original = new std::out_of_range("range");
        const int before = blocks;
        std::out_of_range copy(*original);
        CHECK_EQ(blocks, before); // no allocation: copying cannot throw
        CHECK(copy.what() == original->what());
        delete original;
        CHECK(says(copy, "range"));

        std::out_of_range other("other");
        other = copy;
        CHECK(says(other, "range"));
        const std::out_of_range &same = other;
        other = same;
        CHECK(says(other, "range"));
        // The base part is assigned alone through a reference to the base
        std::logic_error base("base");
        std::logic_error &part = other;
        part = base;
        CHECK(says(other, "base"));
    }
    CHECK_EQ(blocks, 0);
}

TEST_CASE("the exceptions of the library allocate nothing") {
    static const char text[] = "literal";
    const std::length_error error{std::__etl::literal_message{text}};
    CHECK(error.what() == text);
    const std::length_error copy(error); // NOLINT(performance-unnecessary-copy-initialization): the copy is the test
    CHECK(copy.what() == text);
    CHECK_EQ(blocks, 0);
    static_assert(noexcept(std::length_error(std::__etl::literal_message{text})));
}
