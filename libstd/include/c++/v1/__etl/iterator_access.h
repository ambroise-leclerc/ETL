// std::size and std::data [iterator.access]
#pragma once
#include "../cstddef"
#include "initializer_list.h"

namespace std {

template<typename C> constexpr auto size(const C& c) -> decltype(c.size()) { return c.size(); }
template<typename T, size_t N> constexpr size_t size(const T (&)[N]) noexcept { return N; }

template<typename C> constexpr auto data(C& c) -> decltype(c.data()) { return c.data(); }
template<typename C> constexpr auto data(const C& c) -> decltype(c.data()) { return c.data(); }
template<typename T, size_t N> constexpr T* data(T (&array)[N]) noexcept { return array; }
template<typename E> constexpr const E* data(initializer_list<E> il) noexcept { return il.begin(); }

} // namespace std
