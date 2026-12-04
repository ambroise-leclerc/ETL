/// @file __etl/from_range.h
/// @brief from_range_t ([ranges.utility.conv]) and the container-compatible-range concept ([container.intro.reqmts]).
//
// Embedded Template Library
// Copyright (c) 2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include "ranges_access.h"

namespace std {

struct from_range_t {
    explicit from_range_t() = default;
};
inline constexpr from_range_t from_range{};

namespace __etl {
template <typename R, typename T>
concept container_compatible_range = ranges::input_range<R> && convertible_to<ranges::range_reference_t<R>, T>;
} // namespace __etl

} // namespace std
