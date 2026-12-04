/// @file __etl/container.h
/// @brief Concepts shared by the allocating containers and their deduction guides.
//
// Embedded Template Library
// Copyright (c) 2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include "../cstddef"
#include "iterator_concepts.h"
#include "iterator_traits.h"

namespace std::__etl {
template <typename It>
concept legacy_input_iterator = requires { typename iterator_traits<It>::iterator_category; } &&
                                derived_from<typename iterator_traits<It>::iterator_category, input_iterator_tag>;
// What a deduction guide accepts as an allocator
template <typename A>
concept allocator_like = requires(A &a) {
    typename A::value_type;
    a.allocate(size_t{1});
};
} // namespace std::__etl
