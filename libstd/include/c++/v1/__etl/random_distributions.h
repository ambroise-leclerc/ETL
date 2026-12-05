/// @file random_distributions.h
/// @data 19/04/2014 23:23:53
/// @author Ambroise Leclerc
/// @brief Random number generation facilities.
//
// Copyright (c) 2014, Ambroise Leclerc
//   All rights reserved.
//
//   Redistribution and use in source and binary forms, with or without
//   modification, are permitted provided that the following conditions are met:
//
//   * Redistributions of source code must retain the above copyright
//     notice, this list of conditions and the following disclaimer.
//   * Redistributions in binary form must reproduce the above copyright
//     notice, this list of conditions and the following disclaimer in
//     the documentation and/or other materials provided with the
//     distribution.
//   * Neither the name of the copyright holders nor the names of
//     contributors may be used to endorse or promote products derived
//     from this software without specific prior written permission.
//
//  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS 'AS IS'
//  AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
//  IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
//  ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
//  LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
//  CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
//  SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
//  INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
//  CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
//  ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
//  POSSIBILITY OF SUCH DAMAGE.
#pragma once
#include "../limits"
#include "../type_traits"
#include "algorithm_random.h"

namespace std {

/// Uniform integers in [a, b], by rejection sampling: no value of the range is favoured.
/// The generator has to meet the uniform random bit generator requirements.
template <typename IntType = int> class uniform_int_distribution {
    static_assert(is_integral_v<IntType> && !is_same_v<remove_cv_t<IntType>, bool>,
                  "uniform_int_distribution needs an integer type");

public:
    using result_type = IntType;

    class param_type {
    public:
        using distribution_type = uniform_int_distribution;

        param_type() : param_type(0) {}
        explicit param_type(IntType a, IntType b = numeric_limits<IntType>::max()) : a_(a), b_(b) {}
        result_type a() const { return a_; }
        result_type b() const { return b_; }
        friend bool operator==(const param_type &x, const param_type &y) { return x.a_ == y.a_ && x.b_ == y.b_; }

    private:
        IntType a_, b_;
    };

    uniform_int_distribution() : uniform_int_distribution(0) {}
    explicit uniform_int_distribution(IntType a, IntType b = numeric_limits<IntType>::max()) : param_(a, b) {}
    explicit uniform_int_distribution(const param_type &parm) : param_(parm) {}
    void reset() {}

    template <typename URBG> result_type operator()(URBG &g) { return (*this)(g, param_); }

    template <typename URBG> result_type operator()(URBG &g, const param_type &parm) {
        using UInt = make_unsigned_t<IntType>;
        // Unsigned arithmetic wraps: signed bounds and the whole range of the type need no special case
        const UInt largest = static_cast<UInt>(static_cast<UInt>(parm.b()) - static_cast<UInt>(parm.a()));
        const UInt drawn = std::__etl::uniform_up_to<UInt>(g, largest);
        return static_cast<result_type>(static_cast<UInt>(static_cast<UInt>(parm.a()) + drawn));
    }

    result_type a() const { return param_.a(); }
    result_type b() const { return param_.b(); }

    param_type param() const { return param_; }
    void param(const param_type &parm) { param_ = parm; }

    result_type min() const { return a(); }
    result_type max() const { return b(); }

    friend bool operator==(const uniform_int_distribution &x, const uniform_int_distribution &y) {
        return x.param_ == y.param_;
    }

private:
    param_type param_;
};

} // namespace std
