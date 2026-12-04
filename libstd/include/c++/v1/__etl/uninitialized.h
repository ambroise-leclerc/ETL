/// @file __etl/uninitialized.h
/// @brief Algorithms on uninitialized storage ([specialized.algorithms]).
//
// Embedded Template Library
// Copyright (c) 2014-2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include "construct.h"
#include "iterator_traits.h"

namespace std {

namespace __etl {
// Advances first itself: copying the bounds of a forward iterator may throw, and this runs while unwinding
template <typename ForwardIt> void destroy_built(ForwardIt &first, const ForwardIt &last) {
    for (; first != last; ++first)
        std::destroy_at(__builtin_addressof(*first));
}

// Builds the value an algorithm returns, once [first, last) is complete: if that throws, the range is destroyed too
template <typename ForwardIt, typename Make> auto hand_over(ForwardIt &first, const ForwardIt &last, Make make) {
#if defined(__cpp_exceptions)
    try {
        return make();
    } catch (...) {
        destroy_built(first, last);
        throw;
    }
#else
    static_cast<void>(first);
    static_cast<void>(last);
    return make();
#endif
}

// Destroys the objects already built unless the whole range was: the rollback of a throwing construction
template <typename ForwardIt> struct constructed_range {
    ForwardIt first;
    ForwardIt &current;
    bool complete = false;
    ~constructed_range() {
        if (!complete)
            destroy_built(first, current);
    }
};

template <typename ForwardIt> using iterated = typename iterator_traits<ForwardIt>::value_type;

/// advance steps the input, if any, once the new element is part of the range to destroy on failure
template <typename ForwardIt, typename Done, typename Construct, typename Advance>
ForwardIt construct_while(ForwardIt first, Done done, Construct construct, Advance advance) {
    ForwardIt current = first;
    constructed_range<ForwardIt> built{first, current};
    while (!done(current)) {
        construct(voidify(*current));
        ++current;
        advance();
    }
    built.complete = true;
    // A copy, so that a failure leaves current, the end of the range to destroy, unchanged
    return __etl::hand_over(first, current, [&current] { return ForwardIt(current); });
}

template <typename ForwardIt, typename Size, typename Construct, typename Advance = void (*)()>
ForwardIt construct_count(ForwardIt first, Size n, Construct construct, Advance advance = [] {}) {
    return construct_while(
        first, [&n](const ForwardIt &) { return !(n > 0); },
        [&](void *storage) {
            construct(storage);
            --n;
        },
        advance);
}
} // namespace __etl

template <typename ForwardIt> void uninitialized_default_construct(ForwardIt first, ForwardIt last) {
    __etl::construct_while(
        first, [&](const ForwardIt &it) { return !(it != last); },
        [](void *storage) { ::new (storage) __etl::iterated<ForwardIt>; }, [] {});
}
template <typename ForwardIt, typename Size> ForwardIt uninitialized_default_construct_n(ForwardIt first, Size n) {
    return __etl::construct_count(first, n, [](void *storage) { ::new (storage) __etl::iterated<ForwardIt>; });
}
template <typename ForwardIt> void uninitialized_value_construct(ForwardIt first, ForwardIt last) {
    __etl::construct_while(
        first, [&](const ForwardIt &it) { return !(it != last); },
        [](void *storage) { ::new (storage) __etl::iterated<ForwardIt>(); }, [] {});
}
template <typename ForwardIt, typename Size> ForwardIt uninitialized_value_construct_n(ForwardIt first, Size n) {
    return __etl::construct_count(first, n, [](void *storage) { ::new (storage) __etl::iterated<ForwardIt>(); });
}

template <typename InputIt, typename ForwardIt> ForwardIt uninitialized_copy(InputIt first, InputIt last, ForwardIt result) {
    return __etl::construct_while(
        result, [&](const ForwardIt &) { return !(first != last); },
        [&](void *storage) { ::new (storage) __etl::iterated<ForwardIt>(*first); }, [&] { ++first; });
}
template <typename InputIt, typename Size, typename ForwardIt>
ForwardIt uninitialized_copy_n(InputIt first, Size n, ForwardIt result) {
    return __etl::construct_count(
        result, n, [&](void *storage) { ::new (storage) __etl::iterated<ForwardIt>(*first); }, [&] { ++first; });
}
template <typename InputIt, typename ForwardIt> ForwardIt uninitialized_move(InputIt first, InputIt last, ForwardIt result) {
    return __etl::construct_while(
        result, [&](const ForwardIt &) { return !(first != last); },
        [&](void *storage) { ::new (storage) __etl::iterated<ForwardIt>(std::move(*first)); }, [&] { ++first; });
}
template <typename InputIt, typename Size, typename ForwardIt>
pair<InputIt, ForwardIt> uninitialized_move_n(InputIt first, Size n, ForwardIt result) {
    ForwardIt end = __etl::construct_count(
        result, n, [&](void *storage) { ::new (storage) __etl::iterated<ForwardIt>(std::move(*first)); }, [&] { ++first; });
    return __etl::hand_over(result, end, [&] { return pair<InputIt, ForwardIt>(first, end); });
}

template <typename ForwardIt, typename T> void uninitialized_fill(ForwardIt first, ForwardIt last, const T &value) {
    __etl::construct_while(
        first, [&](const ForwardIt &it) { return !(it != last); },
        [&](void *storage) { ::new (storage) __etl::iterated<ForwardIt>(value); }, [] {});
}
template <typename ForwardIt, typename Size, typename T>
ForwardIt uninitialized_fill_n(ForwardIt first, Size n, const T &value) {
    return __etl::construct_count(first, n, [&](void *storage) { ::new (storage) __etl::iterated<ForwardIt>(value); });
}

} // namespace std
