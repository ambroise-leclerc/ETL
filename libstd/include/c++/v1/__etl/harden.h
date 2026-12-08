/// @file __etl/harden.h
/// @brief Hardened preconditions of the C++26 library ([structure.specifications]), selected by ETLSTD_HARDENED.
//
// Embedded Template Library
// Copyright (c) 2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

// Define to 1 for the whole program: translation units which disagree break the one definition rule
#ifndef ETLSTD_HARDENED
#define ETLSTD_HARDENED 0
#endif

// A violation is a contract violation with the quick-enforce semantic: the program is terminated at once, without
// a handler nor a message, and the check does not depend on the contract support of the compiler. In a constant
// expression, a violation is a compilation error. Without hardening, the predicate is not evaluated
#if ETLSTD_HARDENED
#define __ETL_HARDEN(...) (static_cast<bool>(__VA_ARGS__) ? void() : __builtin_trap())
#else
#define __ETL_HARDEN(...) static_cast<void>(0)
#endif

#if ETLSTD_HARDENED && __cplusplus > 202302L
#define __cpp_lib_hardened_array 202502L
#define __cpp_lib_hardened_basic_string 202502L
#define __cpp_lib_hardened_basic_string_view 202502L
#define __cpp_lib_hardened_bitset 202502L
#define __cpp_lib_hardened_common_iterator 202506L
#define __cpp_lib_hardened_counted_iterator 202506L
#define __cpp_lib_hardened_inplace_vector 202502L
#define __cpp_lib_hardened_optional 202502L
#define __cpp_lib_hardened_shared_ptr_array 202506L
#define __cpp_lib_hardened_span 202502L
#define __cpp_lib_hardened_vector 202502L
#define __cpp_lib_hardened_view_interface 202506L
#endif
