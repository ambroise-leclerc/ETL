/// @file __etl/common_reference.h
/// @author Ambroise Leclerc
/// @brief common_type, common_reference and basic_common_reference ([meta.trans.other]).
//
// Embedded Template Library
// Copyright (c) 2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include "move.h"
#include "traits_add.h"
#include "traits_operations.h"
#include "traits_primary_types.h"
#include "traits_references.h"

namespace std {

template <typename... T> struct common_type;
template <typename... T> struct common_reference;
template <typename T, typename U, template <typename> class TQual, template <typename> class UQual>
struct basic_common_reference {};

template <typename... T> using common_type_t = typename common_type<T...>::type;
template <typename... T> using common_reference_t = typename common_reference<T...>::type;

namespace __etl {

template <typename T> void accept(T) noexcept;

/// The value of std::is_convertible_v
template <typename From, typename To>
concept implicitly_convertible =
    (__is_same(const volatile From, const volatile void) && __is_same(const volatile To, const volatile void)) ||
    (!is_array<To>::value && !is_function<To>::value && requires { __etl::accept<To>(std::declval<From>()); });

template <typename T> using decayed = typename std::decay<T>::type;
template <typename T> using unqualified = typename std::remove_cv<typename std::remove_reference<T>::type>::type;

template <typename From, typename To> struct copy_cv_impl {
    using type = To;
};
template <typename From, typename To> struct copy_cv_impl<const From, To> {
    using type = const To;
};
template <typename From, typename To> struct copy_cv_impl<volatile From, To> {
    using type = volatile To;
};
template <typename From, typename To> struct copy_cv_impl<const volatile From, To> {
    using type = const volatile To;
};
template <typename From, typename To> using copy_cv = typename copy_cv_impl<From, To>::type;

/// XREF(A): applies the cv and reference qualifiers of A
template <typename A> struct qualifiers {
    template <typename U> using apply = copy_cv<A, U>;
};
template <typename A> struct qualifiers<A &> {
    template <typename U> using apply = copy_cv<A, U> &;
};
template <typename A> struct qualifiers<A &&> {
    template <typename U> using apply = copy_cv<A, U> &&;
};

/// COND_RES
template <typename X, typename Y>
using conditional_result = decltype(false ? std::declval<X (&)()>()() : std::declval<Y (&)()>()());

/// COMMON_REF of two reference types
template <typename A, typename B> struct common_ref {};
template <typename A, typename B> using common_ref_t = typename common_ref<A, B>::type;

template <typename X, typename Y> using lvalue_candidate = conditional_result<copy_cv<X, Y> &, copy_cv<Y, X> &>;

template <typename X, typename Y>
    requires requires { typename lvalue_candidate<X, Y>; } && is_reference<lvalue_candidate<X, Y>>::value
struct common_ref<X &, Y &> {
    using type = lvalue_candidate<X, Y>;
};

template <typename X, typename Y> using rvalue_candidate = typename std::remove_reference<common_ref_t<X &, Y &>>::type &&;

template <typename X, typename Y>
    requires requires { typename rvalue_candidate<X, Y>; } && implicitly_convertible<X &&, rvalue_candidate<X, Y>> &&
             implicitly_convertible<Y &&, rvalue_candidate<X, Y>>
struct common_ref<X &&, Y &&> {
    using type = rvalue_candidate<X, Y>;
};

template <typename X, typename Y>
    requires requires { typename common_ref_t<const X &, Y &>; } && implicitly_convertible<X &&, common_ref_t<const X &, Y &>>
struct common_ref<X &&, Y &> {
    using type = common_ref_t<const X &, Y &>;
};

template <typename X, typename Y>
    requires requires { typename common_ref_t<const Y &, X &>; } && implicitly_convertible<Y &&, common_ref_t<const Y &, X &>>
struct common_ref<X &, Y &&> {
    using type = common_ref_t<const Y &, X &>;
};

// common_type of two types
template <typename D1, typename D2> struct common_type_fallback {};
template <typename D1, typename D2>
    requires requires { typename conditional_result<const D1 &, const D2 &>; }
struct common_type_fallback<D1, D2> {
    using type = decayed<conditional_result<const D1 &, const D2 &>>;
};

template <typename D1, typename D2> struct common_type_of_decayed : common_type_fallback<D1, D2> {};
template <typename D1, typename D2>
    requires requires { typename decayed<decltype(false ? std::declval<D1>() : std::declval<D2>())>; }
struct common_type_of_decayed<D1, D2> {
    using type = decayed<decltype(false ? std::declval<D1>() : std::declval<D2>())>;
};

template <typename... T> struct common_type_impl {};
template <typename T> struct common_type_impl<T> : std::common_type<T, T> {};
template <typename T1, typename T2> struct common_type_impl<T1, T2> : common_type_of_decayed<T1, T2> {};
template <typename T1, typename T2>
    requires(!__is_same(T1, decayed<T1>) || !__is_same(T2, decayed<T2>))
struct common_type_impl<T1, T2> : std::common_type<decayed<T1>, decayed<T2>> {};
template <typename T1, typename T2, typename T3, typename... R>
    requires requires { typename std::common_type<T1, T2>::type; }
struct common_type_impl<T1, T2, T3, R...> : std::common_type<typename std::common_type<T1, T2>::type, T3, R...> {};

// common_reference of two types: the first applicable rule
template <typename T1, typename T2>
using basic_reference_t = typename basic_common_reference<unqualified<T1>, unqualified<T2>, qualifiers<T1>::template apply,
                                                          qualifiers<T2>::template apply>::type;

/// A pointer to the referred type of From converts to a pointer to the one of To: no conversion function or temporary
template <typename From, typename To>
concept pointer_compatible =
    implicitly_convertible<typename std::remove_reference<From>::type *, typename std::remove_reference<To>::type *>;

// The rules are tried one at a time: a later one is not even substituted when an earlier one applies, as its
// substitution may recurse (common_type of a type which has a constrained common_type specialization).
template <typename T1, typename T2> struct reference_by_common_type : std::common_type<T1, T2> {};

template <typename T1, typename T2> struct reference_by_conditional : reference_by_common_type<T1, T2> {};
template <typename T1, typename T2>
    requires requires { typename conditional_result<T1, T2>; }
struct reference_by_conditional<T1, T2> {
    using type = conditional_result<T1, T2>;
};

template <typename T1, typename T2> struct reference_by_basic : reference_by_conditional<T1, T2> {};
template <typename T1, typename T2>
    requires requires { typename basic_reference_t<T1, T2>; }
struct reference_by_basic<T1, T2> {
    using type = basic_reference_t<T1, T2>;
};

template <typename T1, typename T2> struct reference_of_two : reference_by_basic<T1, T2> {};
template <typename T1, typename T2>
    requires is_reference<T1>::value && is_reference<T2>::value && requires { typename common_ref_t<T1, T2>; } &&
             pointer_compatible<T1, common_ref_t<T1, T2>> && pointer_compatible<T2, common_ref_t<T1, T2>>
struct reference_of_two<T1, T2> {
    using type = common_ref_t<T1, T2>;
};

template <typename... T> struct common_reference_impl {};
template <typename T> struct common_reference_impl<T> {
    using type = T;
};
template <typename T1, typename T2> struct common_reference_impl<T1, T2> : reference_of_two<T1, T2> {};
template <typename T1, typename T2, typename T3, typename... R>
    requires requires { typename std::common_reference<T1, T2>::type; }
struct common_reference_impl<T1, T2, T3, R...> : std::common_reference<typename std::common_reference<T1, T2>::type, T3, R...> {
};

} // namespace __etl

template <typename... T> struct common_type : __etl::common_type_impl<T...> {};
template <typename... T> struct common_reference : __etl::common_reference_impl<T...> {};

} // namespace std
