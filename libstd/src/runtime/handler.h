/// @file libstd/src/runtime/handler.h
/// @brief Accesses to the handler pointers, which interrupts and threads may change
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
// Every definition of the runtime is weak: a program may replace it, and libsupc++ takes precedence over it
// when the full profile pulls in one of its objects defining the same symbol.

#pragma once

#include <etlstd/platform.h>

namespace {

// A pointer takes two instructions on AVR, where an interrupt could see half of it. __atomic would need libatomic.
template <typename Handler> inline Handler exchangeHandler(Handler &current, Handler next) {
#if defined(__AVR__)
    const auto state = etlstd_critical_enter();
    const Handler previous = current;
    current = next;
    etlstd_critical_leave(state);
    return previous;
#else
    return __atomic_exchange_n(&current, next, __ATOMIC_ACQ_REL);
#endif
}

template <typename Handler> inline Handler loadHandler(Handler &current) {
#if defined(__AVR__)
    const auto state = etlstd_critical_enter();
    const Handler value = current;
    etlstd_critical_leave(state);
    return value;
#else
    return __atomic_load_n(&current, __ATOMIC_ACQUIRE);
#endif
}

} // namespace
