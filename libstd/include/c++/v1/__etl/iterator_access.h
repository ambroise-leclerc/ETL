#pragma once

// Range access ([iterator.range])

#include "../cstddef"
#include "../type_traits"
#include "initializer_list.h"
#include "iterator_reverse.h"

namespace std {

template <typename C> constexpr auto begin(C &c) -> decltype(c.begin()) { return c.begin(); }
template <typename C> constexpr auto begin(const C &c) -> decltype(c.begin()) { return c.begin(); }
template <typename C> constexpr auto end(C &c) -> decltype(c.end()) { return c.end(); }
template <typename C> constexpr auto end(const C &c) -> decltype(c.end()) { return c.end(); }
template <typename T, size_t N> constexpr T *begin(T (&array)[N]) noexcept { return array; }
template <typename T, size_t N> constexpr T *end(T (&array)[N]) noexcept { return array + N; }

template <typename C> constexpr auto cbegin(const C &c) noexcept(noexcept(std::begin(c))) -> decltype(std::begin(c)) {
    return std::begin(c);
}
template <typename C> constexpr auto cend(const C &c) noexcept(noexcept(std::end(c))) -> decltype(std::end(c)) {
    return std::end(c);
}

template <typename C> constexpr auto rbegin(C &c) -> decltype(c.rbegin()) { return c.rbegin(); }
template <typename C> constexpr auto rbegin(const C &c) -> decltype(c.rbegin()) { return c.rbegin(); }
template <typename C> constexpr auto rend(C &c) -> decltype(c.rend()) { return c.rend(); }
template <typename C> constexpr auto rend(const C &c) -> decltype(c.rend()) { return c.rend(); }
template <typename T, size_t N> constexpr reverse_iterator<T *> rbegin(T (&array)[N]) {
    return reverse_iterator<T *>(array + N);
}
template <typename T, size_t N> constexpr reverse_iterator<T *> rend(T (&array)[N]) { return reverse_iterator<T *>(array); }
template <typename E> constexpr reverse_iterator<const E *> rbegin(initializer_list<E> il) {
    return reverse_iterator<const E *>(il.end());
}
template <typename E> constexpr reverse_iterator<const E *> rend(initializer_list<E> il) {
    return reverse_iterator<const E *>(il.begin());
}

template <typename C> constexpr auto crbegin(const C &c) -> decltype(std::rbegin(c)) { return std::rbegin(c); }
template <typename C> constexpr auto crend(const C &c) -> decltype(std::rend(c)) { return std::rend(c); }

template <typename C> constexpr auto size(const C &c) -> decltype(c.size()) { return c.size(); }
template <typename T, size_t N> constexpr size_t size(const T (&)[N]) noexcept { return N; }

template <typename C> constexpr auto ssize(const C &c) -> common_type_t<ptrdiff_t, make_signed_t<decltype(c.size())>> {
    return static_cast<common_type_t<ptrdiff_t, make_signed_t<decltype(c.size())>>>(c.size());
}
template <typename T, ptrdiff_t N> constexpr ptrdiff_t ssize(const T (&)[N]) noexcept { return N; }

template <typename C> [[nodiscard]] constexpr auto empty(const C &c) -> decltype(c.empty()) { return c.empty(); }
template <typename T, size_t N> [[nodiscard]] constexpr bool empty(const T (&)[N]) noexcept { return false; }
template <typename E> [[nodiscard]] constexpr bool empty(initializer_list<E> il) noexcept { return il.size() == 0; }

template <typename C> constexpr auto data(C &c) -> decltype(c.data()) { return c.data(); }
template <typename C> constexpr auto data(const C &c) -> decltype(c.data()) { return c.data(); }
template <typename T, size_t N> constexpr T *data(T (&array)[N]) noexcept { return array; }
template <typename E> constexpr const E *data(initializer_list<E> il) noexcept { return il.begin(); }

} // namespace std
