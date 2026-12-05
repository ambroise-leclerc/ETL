/// @file random.h
/// @brief Pseudo-random generators for small targets. Not part of the C++ standard library.
//
// Embedded Template Library
// Copyright (c) 2014-2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include <stdint.h>

namespace etl {

/// Marsaglia's xorshift32: cheap enough for 8-bit targets, not for cryptography. It meets the uniform random bit
/// generator requirements, so it works with std::uniform_int_distribution and std::shuffle, but not the
/// requirements of a standard random number engine. A zero seed is replaced by 1.
class xorshift32_engine {
public:
    using result_type = uint32_t;

    explicit constexpr xorshift32_engine(result_type seed = 1U) : state_(seed ? seed : 1U) {}

    constexpr void seed(result_type value) { state_ = value ? value : 1U; }

    constexpr result_type operator()() {
        state_ ^= state_ << 13;
        state_ ^= state_ >> 17;
        state_ ^= state_ << 5;
        return state_;
    }

    static constexpr result_type min() { return 1U; }
    static constexpr result_type max() { return UINT32_MAX; }

private:
    result_type state_;
};

} // namespace etl
