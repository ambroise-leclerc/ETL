/// @file functional.h
/// @date 14/03/2014 17:02:55
/// @author Ambroise Leclerc
/// @brief Function objects.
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

#include "../type_traits"
#include "../utility"
#include "invoke.h"

namespace std {

template <typename T> class reference_wrapper;

namespace __etl {

template <typename T> struct is_reference_wrapper : false_type {};

template <typename T> struct is_reference_wrapper<reference_wrapper<T>> : true_type {};

template <typename T> inline constexpr bool is_reference_wrapper_v = is_reference_wrapper<T>::value;

template <typename, typename = void> struct result_of {};

template <typename F, typename... Args>
struct result_of<F(Args...), decltype(void(__etl::invoke(std::declval<F>(), std::declval<Args>()...)))> {
    using type = decltype(__etl::invoke(std::declval<F>(), std::declval<Args>()...));
};

} // namespace __etl

template <typename F, typename... ArgTypes>
constexpr auto invoke(F &&f,
                      ArgTypes &&...args) noexcept(noexcept(__etl::invoke(forward<F>(f), forward<ArgTypes>(args)...)))
    -> decltype(__etl::invoke(forward<F>(f), forward<ArgTypes>(args)...)) {
    return __etl::invoke(forward<F>(f), forward<ArgTypes>(args)...);
}

template <typename F> struct result_of {};

template <typename F, typename... ArgTypes> struct result_of<F(ArgTypes...)> : __etl::result_of<F(ArgTypes...)> {};

} // namespace std
