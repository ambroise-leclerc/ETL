/// @file libstd/src/runtime/debugging.cpp
/// @brief The default std::is_debugger_present ([debugging.utility])
//
// Embedded Template Library
// Copyright (c) 2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
// Every definition of the runtime is weak: a program may replace it.

// Defined in every language mode: a runtime built in C++23 serves programs compiled in C++26, where <debugging>
// declares the function
namespace std {

bool is_debugger_present() noexcept; // <debugging> declares it only in C++26

[[gnu::weak]] bool is_debugger_present() noexcept { return false; }

} // namespace std
