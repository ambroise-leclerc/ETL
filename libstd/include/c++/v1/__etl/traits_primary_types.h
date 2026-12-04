#pragma once
#include "../cstddef"
#include "../cstdint"
#include "traits_operations.h"
#include "traits_references.h"

namespace std {

namespace __etl {
template <typename T> inline constexpr bool integral_type = false;
template <> inline constexpr bool integral_type<bool> = true;
template <> inline constexpr bool integral_type<char> = true;
template <> inline constexpr bool integral_type<signed char> = true;
template <> inline constexpr bool integral_type<unsigned char> = true;
template <> inline constexpr bool integral_type<wchar_t> = true;
template <> inline constexpr bool integral_type<char8_t> = true;
template <> inline constexpr bool integral_type<char16_t> = true;
template <> inline constexpr bool integral_type<char32_t> = true;
template <> inline constexpr bool integral_type<short> = true;
template <> inline constexpr bool integral_type<unsigned short> = true;
template <> inline constexpr bool integral_type<int> = true;
template <> inline constexpr bool integral_type<unsigned int> = true;
template <> inline constexpr bool integral_type<long> = true;
template <> inline constexpr bool integral_type<unsigned long> = true;
template <> inline constexpr bool integral_type<long long> = true;
template <> inline constexpr bool integral_type<unsigned long long> = true;

template <typename T> inline constexpr bool floating_type = false;
template <> inline constexpr bool floating_type<float> = true;
template <> inline constexpr bool floating_type<double> = true;
template <> inline constexpr bool floating_type<long double> = true;
// The extended floating-point types, which are distinct from the standard ones
#if defined(__STDCPP_FLOAT16_T__)
template <> inline constexpr bool floating_type<decltype(0.0f16)> = true;
#endif
#if defined(__STDCPP_FLOAT32_T__)
template <> inline constexpr bool floating_type<decltype(0.0f32)> = true;
#endif
#if defined(__STDCPP_FLOAT64_T__)
template <> inline constexpr bool floating_type<decltype(0.0f64)> = true;
#endif
#if defined(__STDCPP_FLOAT128_T__)
template <> inline constexpr bool floating_type<decltype(0.0f128)> = true;
#endif
#if defined(__STDCPP_BFLOAT16_T__)
template <> inline constexpr bool floating_type<decltype(0.0bf16)> = true;
#endif

template <typename T> inline constexpr bool pointer_type = false;
template <typename T> inline constexpr bool pointer_type<T *> = true;
} // namespace __etl

template <typename T> struct is_void : bool_constant<is_same<void, typename remove_cv<T>::type>::value> {};
template <typename T> inline constexpr bool is_void_v = is_void<T>::value;
template <typename T> struct is_null_pointer : bool_constant<is_same<decltype(nullptr), typename remove_cv<T>::type>::value> {};
template <typename T> inline constexpr bool is_null_pointer_v = is_null_pointer<T>::value;
template <typename T> struct is_integral : bool_constant<__etl::integral_type<typename remove_cv<T>::type>> {};
template <typename T> inline constexpr bool is_integral_v = is_integral<T>::value;
template <typename T> struct is_floating_point : bool_constant<__etl::floating_type<typename remove_cv<T>::type>> {};
template <typename T> inline constexpr bool is_floating_point_v = is_floating_point<T>::value;

template <typename T> struct is_array : false_type {};
template <typename T> struct is_array<T[]> : true_type {};
template <typename T, size_t N> struct is_array<T[N]> : true_type {};
template <typename T> inline constexpr bool is_array_v = is_array<T>::value;

template <typename T> struct is_const : false_type {};
template <typename T> struct is_const<const T> : true_type {};
template <typename T> inline constexpr bool is_const_v = is_const<T>::value;
template <typename T> struct is_volatile : false_type {};
template <typename T> struct is_volatile<volatile T> : true_type {};
template <typename T> inline constexpr bool is_volatile_v = is_volatile<T>::value;

template <typename T> struct is_enum : bool_constant<__is_enum(T)> {};
template <typename T> inline constexpr bool is_enum_v = is_enum<T>::value;
template <typename T> struct is_union : bool_constant<__is_union(T)> {};
template <typename T> inline constexpr bool is_union_v = is_union<T>::value;
template <typename T> struct is_class : bool_constant<__is_class(T)> {};
template <typename T> inline constexpr bool is_class_v = is_class<T>::value;
// Only function and reference types ignore a const qualifier
template <typename T> struct is_function : bool_constant<!is_const<const T>::value && !is_reference<T>::value> {};
template <typename T> inline constexpr bool is_function_v = is_function<T>::value;
template <typename T> struct is_pointer : bool_constant<__etl::pointer_type<typename remove_cv<T>::type>> {};
template <typename T> inline constexpr bool is_pointer_v = is_pointer<T>::value;

namespace __etl {
template <typename T> struct member_pointer_traits {
    static constexpr bool object = false;
    static constexpr bool function = false;
};
template <typename T, typename C> struct member_pointer_traits<T C::*> {
    static constexpr bool object = !std::is_function<T>::value;
    static constexpr bool function = std::is_function<T>::value;
};
} // namespace __etl

template <typename T>
struct is_member_object_pointer : bool_constant<__etl::member_pointer_traits<typename remove_cv<T>::type>::object> {};
template <typename T> inline constexpr bool is_member_object_pointer_v = is_member_object_pointer<T>::value;
template <typename T>
struct is_member_function_pointer : bool_constant<__etl::member_pointer_traits<typename remove_cv<T>::type>::function> {};
template <typename T> inline constexpr bool is_member_function_pointer_v = is_member_function_pointer<T>::value;
template <typename T>
struct is_member_pointer : bool_constant<is_member_object_pointer<T>::value || is_member_function_pointer<T>::value> {};
template <typename T> inline constexpr bool is_member_pointer_v = is_member_pointer<T>::value;
template <typename T> struct is_arithmetic : bool_constant<is_integral<T>::value || is_floating_point<T>::value> {};
template <typename T> inline constexpr bool is_arithmetic_v = is_arithmetic<T>::value;
template <typename T>
struct is_fundamental : bool_constant<is_arithmetic<T>::value || is_void<T>::value || is_null_pointer<T>::value> {};
template <typename T> inline constexpr bool is_fundamental_v = is_fundamental<T>::value;
template <typename T>
struct is_scalar : bool_constant<is_arithmetic<T>::value || is_enum<T>::value || is_pointer<T>::value ||
                                 is_member_pointer<T>::value || is_null_pointer<T>::value> {};
template <typename T> inline constexpr bool is_scalar_v = is_scalar<T>::value;
template <typename T>
struct is_object : bool_constant<!is_function<T>::value && !is_reference<T>::value && !is_void<T>::value> {};
template <typename T> inline constexpr bool is_object_v = is_object<T>::value;
template <typename T> struct is_compound : bool_constant<!is_fundamental<T>::value> {};
template <typename T> inline constexpr bool is_compound_v = is_compound<T>::value;

} // namespace std
