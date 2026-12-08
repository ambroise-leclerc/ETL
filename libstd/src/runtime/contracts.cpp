/// @file libstd/src/runtime/contracts.cpp
/// @brief The contract-violation handler and its default behaviour ([support.contracts])
//
// Embedded Template Library
// Copyright (c) 2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
// Every definition of the runtime is weak: a program may replace it.

#include <contracts>

namespace std {
namespace contracts {

[[gnu::weak]] void invoke_default_contract_violation_handler(const contract_violation &) noexcept {}

} // namespace contracts
} // namespace std

// Called by the compiler for the observe and enforce semantics; with enforce, it calls std::terminate afterwards
[[gnu::weak]] void handle_contract_violation(const std::contracts::contract_violation &violation) {
    std::contracts::invoke_default_contract_violation_handler(violation);
}
