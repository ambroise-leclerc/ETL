// Iterators of each category over int, for the <iterator> suites
#pragma once

#include <cstddef>
#include <iterator>

namespace fixtures {

// Single pass, move only, with a sentinel of another type
struct input {
    using value_type = int;
    using difference_type = std::ptrdiff_t;
    int *p = nullptr;
    constexpr input() = default;
    constexpr explicit input(int *q) : p(q) {}
    input(input &&) = default;
    input &operator=(input &&) = default;
    constexpr int &operator*() const { return *p; }
    constexpr input &operator++() {
        ++p;
        return *this;
    }
    constexpr void operator++(int) { ++p; }
};
struct end_at {
    const int *p = nullptr;
    friend constexpr bool operator==(const input &i, const end_at &s) { return i.p == s.p; }
};

// Copyable single pass iterator, as before C++20
struct legacy_input {
    using iterator_category = std::input_iterator_tag;
    using value_type = int;
    using difference_type = std::ptrdiff_t;
    using pointer = int *;
    using reference = int &;
    int *p = nullptr;
    constexpr int &operator*() const { return *p; }
    constexpr legacy_input &operator++() {
        ++p;
        return *this;
    }
    constexpr legacy_input operator++(int) {
        auto old = *this;
        ++p;
        return old;
    }
    friend constexpr bool operator==(legacy_input, legacy_input) = default;
};

struct multipass {
    using value_type = int;
    using difference_type = std::ptrdiff_t;
    using iterator_concept = std::forward_iterator_tag;
    using iterator_category = std::forward_iterator_tag;
    int *p = nullptr;
    constexpr int &operator*() const { return *p; }
    constexpr multipass &operator++() {
        ++p;
        return *this;
    }
    constexpr multipass operator++(int) {
        auto old = *this;
        ++p;
        return old;
    }
    friend constexpr bool operator==(multipass, multipass) = default;
};

struct bidirectional {
    using value_type = int;
    using difference_type = std::ptrdiff_t;
    using iterator_category = std::bidirectional_iterator_tag;
    int *p = nullptr;
    constexpr int &operator*() const { return *p; }
    constexpr bidirectional &operator++() {
        ++p;
        return *this;
    }
    constexpr bidirectional operator++(int) {
        auto old = *this;
        ++p;
        return old;
    }
    constexpr bidirectional &operator--() {
        --p;
        return *this;
    }
    constexpr bidirectional operator--(int) {
        auto old = *this;
        --p;
        return old;
    }
    friend constexpr bool operator==(bidirectional, bidirectional) = default;
};

// A proxy reference: values, not references, with its own iter_move and iter_swap found by ADL
struct proxy {
    using value_type = int;
    using difference_type = std::ptrdiff_t;
    int *p = nullptr;
    int *moves = nullptr;
    constexpr int operator*() const { return *p; }
    constexpr proxy &operator++() {
        ++p;
        return *this;
    }
    constexpr proxy operator++(int) {
        auto old = *this;
        ++p;
        return old;
    }
    friend constexpr bool operator==(const proxy &a, const proxy &b) { return a.p == b.p; }
    friend constexpr int iter_move(const proxy &i) noexcept {
        if (i.moves)
            ++*i.moves;
        return *i.p;
    }
    friend constexpr void iter_swap(const proxy &a, const proxy &b) noexcept {
        const int t = *a.p;
        *a.p = *b.p;
        *b.p = t;
    }
};

} // namespace fixtures
