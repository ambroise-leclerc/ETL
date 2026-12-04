/// @file __etl/algorithm_results.h
/// @brief Result types of the ranges algorithms ([algorithms.results]).
//
// Embedded Template Library
// Copyright (c) 2014-2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include "../concepts"
#include "move.h"

namespace std::ranges {

template <typename I, typename F> struct in_fun_result {
    [[no_unique_address]] I in;
    [[no_unique_address]] F fun;

    template <typename I2, typename F2>
        requires convertible_to<const I &, I2> && convertible_to<const F &, F2>
    constexpr operator in_fun_result<I2, F2>() const & {
        return {in, fun};
    }

    template <typename I2, typename F2>
        requires convertible_to<I, I2> && convertible_to<F, F2>
    constexpr operator in_fun_result<I2, F2>() && {
        return {std::move(in), std::move(fun)};
    }
};

template <typename I1, typename I2> struct in_in_result {
    [[no_unique_address]] I1 in1;
    [[no_unique_address]] I2 in2;

    template <typename I12, typename I22>
        requires convertible_to<const I1 &, I12> && convertible_to<const I2 &, I22>
    constexpr operator in_in_result<I12, I22>() const & {
        return {in1, in2};
    }

    template <typename I12, typename I22>
        requires convertible_to<I1, I12> && convertible_to<I2, I22>
    constexpr operator in_in_result<I12, I22>() && {
        return {std::move(in1), std::move(in2)};
    }
};

template <typename I, typename O> struct in_out_result {
    [[no_unique_address]] I in;
    [[no_unique_address]] O out;

    template <typename I2, typename O2>
        requires convertible_to<const I &, I2> && convertible_to<const O &, O2>
    constexpr operator in_out_result<I2, O2>() const & {
        return {in, out};
    }

    template <typename I2, typename O2>
        requires convertible_to<I, I2> && convertible_to<O, O2>
    constexpr operator in_out_result<I2, O2>() && {
        return {std::move(in), std::move(out)};
    }
};

template <typename I1, typename I2, typename O> struct in_in_out_result {
    [[no_unique_address]] I1 in1;
    [[no_unique_address]] I2 in2;
    [[no_unique_address]] O out;

    template <typename I12, typename I22, typename O2>
        requires convertible_to<const I1 &, I12> && convertible_to<const I2 &, I22> && convertible_to<const O &, O2>
    constexpr operator in_in_out_result<I12, I22, O2>() const & {
        return {in1, in2, out};
    }

    template <typename I12, typename I22, typename O2>
        requires convertible_to<I1, I12> && convertible_to<I2, I22> && convertible_to<O, O2>
    constexpr operator in_in_out_result<I12, I22, O2>() && {
        return {std::move(in1), std::move(in2), std::move(out)};
    }
};

template <typename I, typename O1, typename O2> struct in_out_out_result {
    [[no_unique_address]] I in;
    [[no_unique_address]] O1 out1;
    [[no_unique_address]] O2 out2;

    template <typename I2, typename O12, typename O22>
        requires convertible_to<const I &, I2> && convertible_to<const O1 &, O12> && convertible_to<const O2 &, O22>
    constexpr operator in_out_out_result<I2, O12, O22>() const & {
        return {in, out1, out2};
    }

    template <typename I2, typename O12, typename O22>
        requires convertible_to<I, I2> && convertible_to<O1, O12> && convertible_to<O2, O22>
    constexpr operator in_out_out_result<I2, O12, O22>() && {
        return {std::move(in), std::move(out1), std::move(out2)};
    }
};

template <typename T> struct min_max_result {
    [[no_unique_address]] T min;
    [[no_unique_address]] T max;

    template <typename T2>
        requires convertible_to<const T &, T2>
    constexpr operator min_max_result<T2>() const & {
        return {min, max};
    }

    template <typename T2>
        requires convertible_to<T, T2>
    constexpr operator min_max_result<T2>() && {
        return {std::move(min), std::move(max)};
    }
};

template <typename I> struct in_found_result {
    [[no_unique_address]] I in;
    [[no_unique_address]] bool found;

    template <typename I2>
        requires convertible_to<const I &, I2>
    constexpr operator in_found_result<I2>() const & {
        return {in, found};
    }

    template <typename I2>
        requires convertible_to<I, I2>
    constexpr operator in_found_result<I2>() && {
        return {std::move(in), std::move(found)};
    }
};

template <typename I, typename T> struct in_value_result {
    [[no_unique_address]] I in;
    [[no_unique_address]] T value;

    template <typename I2, typename T2>
        requires convertible_to<const I &, I2> && convertible_to<const T &, T2>
    constexpr operator in_value_result<I2, T2>() const & {
        return {in, value};
    }

    template <typename I2, typename T2>
        requires convertible_to<I, I2> && convertible_to<T, T2>
    constexpr operator in_value_result<I2, T2>() && {
        return {std::move(in), std::move(value)};
    }
};

template <typename O, typename T> struct out_value_result {
    [[no_unique_address]] O out;
    [[no_unique_address]] T value;

    template <typename O2, typename T2>
        requires convertible_to<const O &, O2> && convertible_to<const T &, T2>
    constexpr operator out_value_result<O2, T2>() const & {
        return {out, value};
    }

    template <typename O2, typename T2>
        requires convertible_to<O, O2> && convertible_to<T, T2>
    constexpr operator out_value_result<O2, T2>() && {
        return {std::move(out), std::move(value)};
    }
};

} // namespace std::ranges
