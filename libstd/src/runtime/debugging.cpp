/// @file libstd/src/runtime/debugging.cpp
/// @brief The default std::is_debugger_present ([debugging.utility])
//
// Embedded Template Library
// Copyright (c) 2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
// Every definition of the runtime is weak: a program may replace it.

#include <debugging>

#if __cplusplus > 202302L
namespace std {

[[gnu::weak]] bool is_debugger_present() noexcept { return false; }

} // namespace std
#endif
