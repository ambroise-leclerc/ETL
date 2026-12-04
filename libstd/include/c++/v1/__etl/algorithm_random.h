/// @file __etl/algorithm_random.h
/// @brief Uniform indices from a uniform random bit generator, for shuffle and sample.
//
// Embedded Template Library
// Copyright (c) 2014-2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include "../concepts"
#include "../type_traits"
#include "move.h"

namespace std::__etl {

// [rand.req.urbg], whose standard name belongs to <random>
template <typename G>
concept uniform_bit_generator = invocable<G &> && unsigned_integral<invoke_result_t<G &>> && requires {
    { G::min() } -> same_as<invoke_result_t<G &>>;
    { G::max() } -> same_as<invoke_result_t<G &>>;
    requires bool_constant<(G::min() < G::max())>::value;
};

// An unbiased value in [0, largest]: bits are gathered from the generator, out of range values drawn again
template <typename U, typename G> U uniform_up_to(G &g, U largest) {
    using Generator = remove_reference_t<G>;
    using R = remove_cvref_t<invoke_result_t<G &>>;
    constexpr R range = static_cast<R>(Generator::max() - Generator::min());
    // The number of bits one draw gives uniformly
    constexpr int bits = [] {
        int width = 0;
        for (R r = range; r != 0; r = static_cast<R>(r >> 1))
            ++width;
        const bool full = (range & static_cast<R>(range + 1)) == 0;
        return full ? width : width - 1;
    }();
    int needed = 0;
    for (U v = largest; v != 0; v = static_cast<U>(v >> 1))
        ++needed;
    for (;;) {
        U value = 0;
        for (int have = 0; have < needed;) {
            const R draw = static_cast<R>(g() - Generator::min());
            if constexpr (bits < static_cast<int>(sizeof(R)) * __CHAR_BIT__) {
                if (draw >> bits)
                    continue;
            }
            const int take = needed - have < bits ? needed - have : bits;
            R chunk = draw;
            if (take < static_cast<int>(sizeof(R)) * __CHAR_BIT__)
                chunk = static_cast<R>(chunk & static_cast<R>((static_cast<R>(1) << take) - 1));
            value = static_cast<U>(value | static_cast<U>(static_cast<U>(chunk) << have));
            have += take;
        }
        if (value <= largest)
            return value;
    }
}

// An unbiased value in [0, bound), bound > 0
template <typename U, typename G> U uniform_below(G &g, U bound) {
    return std::__etl::uniform_up_to<U>(g, static_cast<U>(bound - 1));
}

} // namespace std::__etl
