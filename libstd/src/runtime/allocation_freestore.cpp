/// @file libstd/src/runtime/allocation_freestore.cpp
/// @brief Allocation hooks of the header-only etl library, on etl::FreeStore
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

#include "allocation.h"

// freestore.h expects the C headers to come first
#include <stdint.h>
#include <stdlib.h>

#include <etl/debug_policies.h>
#include <etl/freestore.h>

extern "C" [[gnu::weak]] void* __etl_platform_allocate(size_t size, size_t alignment) noexcept {
    // The free store does not over-align
    if (alignment > alignof(max_align_t)) {
        return nullptr;
    }
    // Same bound as avr-libc malloc(): __malloc_heap_end, else __malloc_margin bytes below the stack
    char top;
    const char* const limit = __malloc_heap_end != nullptr ? __malloc_heap_end : &top - __malloc_margin;
    return etl::FreeStore::CanAllocate(size, limit) ? etl::FreeStore::Allocate(size) : nullptr;
}

extern "C" [[gnu::weak]] void __etl_platform_deallocate(void* ptr, size_t) noexcept {
    if (ptr != nullptr) {
        etl::FreeStore::Deallocate(ptr);
    }
}
