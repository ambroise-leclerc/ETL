/// @file libstd/src/runtime/allocation_malloc.cpp
/// @brief Default allocation hooks, on the C library heap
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

#include <stdint.h>
#include <stdlib.h>

// malloc() is aligned for every fundamental type. Beyond that, the block returned by malloc() is
// stored just before the aligned address handed out.
extern "C" [[gnu::weak]] void* __etl_platform_allocate(size_t size, size_t alignment) noexcept {
    if (alignment <= alignof(max_align_t)) {
        return ::malloc(size);
    }
    const size_t extra = alignment - 1 + sizeof(void*);
    if (size > SIZE_MAX - extra) {
        return nullptr;
    }
    void* const block = ::malloc(size + extra);
    if (block == nullptr) {
        return nullptr;
    }
    const auto address = (reinterpret_cast<uintptr_t>(block) + extra) & ~static_cast<uintptr_t>(alignment - 1);
    auto* const aligned = reinterpret_cast<void*>(address);
    __builtin_memcpy(static_cast<char*>(aligned) - sizeof(void*), &block, sizeof(void*));
    return aligned;
}

extern "C" [[gnu::weak]] void __etl_platform_deallocate(void* ptr, size_t alignment) noexcept {
    if (ptr != nullptr && alignment > alignof(max_align_t)) {
        __builtin_memcpy(&ptr, static_cast<char*>(ptr) - sizeof(void*), sizeof(void*));
    }
    ::free(ptr);
}
