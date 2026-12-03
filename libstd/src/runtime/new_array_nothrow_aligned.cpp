/// @file libstd/src/runtime/new_array_nothrow_aligned.cpp
/// @brief non-throwing operator new[]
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

#include "allocate.h"
#include "defaults.h"

// With exceptions, this calls the throwing form. Without them, the default throwing form cannot report a
// failure, so the heap is used directly; a replaced throwing form is still called, and handles its failures.
[[gnu::weak]] void* operator new[](std::size_t size, std::align_val_t alignment, const std::nothrow_t&) noexcept {
#if defined(__EXCEPTIONS) && !defined(ETLSTD_NO_THROWING_NEW)
    try {
        return ::operator new[](size, alignment);
    } catch (...) {
        return nullptr;
    }
#else
    using Scalar = void* (*)(std::size_t, std::align_val_t);
    if (isDefault(static_cast<Scalar>(&::operator new[]), static_cast<Scalar>(&__etl_default_new_array_aligned)) &&
        isDefault(static_cast<Scalar>(&::operator new), static_cast<Scalar>(&__etl_default_new_aligned))) {
        return allocateOrNull(size, static_cast<std::size_t>(alignment));
    }
    return ::operator new[](size, alignment);  // replaced: keep allocation and deallocation paired
#endif
}
