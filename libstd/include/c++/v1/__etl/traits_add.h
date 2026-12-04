/// @file traits_add.h
/// @data 13/03/2014 22:50:53
/// @author Ambroise Leclerc
/// @brief Type traits operations.
//
// Embedded Template Library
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

#include "traits_operations.h"
#include "traits_primary_types.h"
#include "traits_references.h"

namespace std {

namespace __etl {
template <typename T, typename = void> struct add_references {
    using lvalue = T;
    using rvalue = T;
};
// The referenceable types: neither void nor a cv or ref qualified function type
template <typename T> struct add_references<T, decltype(void(sizeof(T & (*)())))> {
    using lvalue = T &;
    using rvalue = T &&;
};
template <typename T, typename = void> struct add_pointer {
    using type = T;
};
template <typename T> struct add_pointer<T, decltype(void(sizeof(typename remove_reference<T>::type *)))> {
    using type = typename remove_reference<T>::type *;
};
} // namespace __etl

template <typename T> struct add_lvalue_reference {
    using type = typename __etl::add_references<T>::lvalue;
};
template <typename T> struct add_rvalue_reference {
    using type = typename __etl::add_references<T>::rvalue;
};
template <typename T> using add_lvalue_reference_t = typename add_lvalue_reference<T>::type;
template <typename T> using add_rvalue_reference_t = typename add_rvalue_reference<T>::type;

template <typename T> struct add_pointer : __etl::add_pointer<T> {};
template <typename T> using add_pointer_t = typename add_pointer<T>::type;

template <typename T> struct add_const {
    using type = const T;
};
template <typename T> struct add_volatile {
    using type = volatile T;
};
template <typename T> struct add_cv {
    using type = const volatile T;
};
template <typename T> using add_const_t = typename add_const<T>::type;
template <typename T> using add_volatile_t = typename add_volatile<T>::type;
template <typename T> using add_cv_t = typename add_cv<T>::type;

namespace __etl {
template <typename U, bool = is_array<U>::value, bool = is_function<U>::value> struct decay_impl {
    using type = typename remove_cv<U>::type;
};
template <typename U> struct decay_impl<U, true, false> {
    using type = typename remove_extent<U>::type *;
};
template <typename U> struct decay_impl<U, false, true> {
    using type = typename std::add_pointer<U>::type;
};
} // namespace __etl

template <typename T> struct decay : __etl::decay_impl<typename remove_reference<T>::type> {};
template <typename T> using decay_t = typename decay<T>::type;

} // namespace std
