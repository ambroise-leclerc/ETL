/// @file __etl/throw.h
/// @brief Failures of the checked library functions: an exception, or std::terminate without exceptions.
//
// Embedded Template Library
// Copyright (c) 2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include "../exception"
#include "../stdexcept"

#if defined(__cpp_exceptions)
#define __ETL_THROW(TYPE, MESSAGE) throw ::std::TYPE(::std::__etl::literal_message{MESSAGE})
#else
#define __ETL_THROW(TYPE, MESSAGE) ((void)(MESSAGE), ::std::terminate())
#endif

namespace std::__etl {
[[noreturn]] inline void throw_out_of_range(const char *message) { __ETL_THROW(out_of_range, message); }
[[noreturn]] inline void throw_length_error(const char *message) { __ETL_THROW(length_error, message); }
[[noreturn]] inline void throw_invalid_argument(const char *message) { __ETL_THROW(invalid_argument, message); }
[[noreturn]] inline void throw_overflow_error(const char *message) { __ETL_THROW(overflow_error, message); }
} // namespace std::__etl

#undef __ETL_THROW
