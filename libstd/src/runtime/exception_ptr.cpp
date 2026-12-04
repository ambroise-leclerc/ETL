/// @file libstd/src/runtime/exception_ptr.cpp
/// @brief Exception propagation of a program without exceptions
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

#include <exception>

// Only without exceptions: otherwise these symbols are those of libsupc++, which a definition of this archive,
// searched first, would hide. No exception is ever in flight, so every exception_ptr is null.
#if !defined(__EXCEPTIONS)
namespace std {

[[gnu::weak]] int uncaught_exceptions() noexcept { return 0; }

namespace __exception_ptr {
[[gnu::weak]] void exception_ptr::_M_addref() noexcept {}
[[gnu::weak]] void exception_ptr::_M_release() noexcept {}
} // namespace __exception_ptr

[[gnu::weak]] exception_ptr current_exception() noexcept { return exception_ptr(); }
[[gnu::weak]] void rethrow_exception(exception_ptr) { terminate(); }

} // namespace std
#endif
