/// @file __etl/wrap_iterator.h
/// @brief Contiguous iterator of basic_string and vector.
//
// Embedded Template Library
// Copyright (c) 2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include "../compare"
#include "iterator_concepts.h"

namespace std::__etl {

// A class type, so that the literal 0 of s.erase(0) or s.insert(0, "x") is never taken for an iterator
template <typename Element, typename Container> class wrap_iterator {
    Element *pointer_ = nullptr;

public:
    using iterator_concept = contiguous_iterator_tag;
    using iterator_category = random_access_iterator_tag;
    using value_type = remove_cv_t<Element>;
    using element_type = Element;
    using difference_type = ptrdiff_t;
    using pointer = Element *;
    using reference = Element &;

    constexpr wrap_iterator() noexcept = default;
    constexpr explicit wrap_iterator(Element *p) noexcept : pointer_(p) {}
    template <typename Other>
        requires(!is_same_v<Other, Element> && is_convertible_v<Other (*)[], Element (*)[]>)
    constexpr wrap_iterator(const wrap_iterator<Other, Container> &other) noexcept : pointer_(other.operator->()) {}

    constexpr reference operator*() const noexcept { return *pointer_; }
    constexpr pointer operator->() const noexcept { return pointer_; }
    constexpr reference operator[](difference_type n) const noexcept { return pointer_[n]; }

    constexpr wrap_iterator &operator++() noexcept {
        ++pointer_;
        return *this;
    }
    constexpr wrap_iterator operator++(int) noexcept { return wrap_iterator(pointer_++); }
    constexpr wrap_iterator &operator--() noexcept {
        --pointer_;
        return *this;
    }
    constexpr wrap_iterator operator--(int) noexcept { return wrap_iterator(pointer_--); }
    constexpr wrap_iterator &operator+=(difference_type n) noexcept {
        pointer_ += n;
        return *this;
    }
    constexpr wrap_iterator &operator-=(difference_type n) noexcept {
        pointer_ -= n;
        return *this;
    }
    friend constexpr wrap_iterator operator+(wrap_iterator i, difference_type n) noexcept { return i += n; }
    friend constexpr wrap_iterator operator+(difference_type n, wrap_iterator i) noexcept { return i += n; }
    friend constexpr wrap_iterator operator-(wrap_iterator i, difference_type n) noexcept { return i -= n; }
};

template <typename A, typename B, typename C>
constexpr auto operator-(const wrap_iterator<A, C> &x, const wrap_iterator<B, C> &y) noexcept
    -> decltype(x.operator->() - y.operator->()) {
    return x.operator->() - y.operator->();
}
template <typename A, typename B, typename C>
constexpr bool operator==(const wrap_iterator<A, C> &x, const wrap_iterator<B, C> &y) noexcept {
    return x.operator->() == y.operator->();
}
template <typename A, typename B, typename C>
constexpr strong_ordering operator<=>(const wrap_iterator<A, C> &x, const wrap_iterator<B, C> &y) noexcept {
    return x.operator->() <=> y.operator->();
}

} // namespace std::__etl
