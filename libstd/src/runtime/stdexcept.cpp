/// @file libstd/src/runtime/stdexcept.cpp
/// @brief Key functions of the <stdexcept> classes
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
// Every definition of the runtime is weak: a program may replace it.

#include <stdexcept>

#include <atomic>
#include <new>
#include <stddef.h>
#include <string>
#include <string.h>

namespace {

/// The copy of a message, with the number of exceptions which share it. Exceptions are copied and destroyed by
/// several threads on a host, and by interrupt handlers on AVR: the count is atomic.
struct SharedMessage {
    std::atomic<unsigned> count;
    char text[1];
};

} // namespace

namespace std {

namespace __etl {

[[gnu::weak]] exception_message::exception_message(const char* text) {
    if (text == nullptr) {
        text = "";
    }
    const size_t length = strlen(text);
    auto* const shared = ::new (::operator new(sizeof(SharedMessage) + length)) SharedMessage; // text[1] holds the terminator
    shared->count.store(1, std::memory_order_relaxed);
    memcpy(shared->text, text, length + 1);
    shared_ = shared;
    text_ = shared->text;
}

[[gnu::weak]] exception_message::exception_message(const exception_message& other) noexcept
    : text_(other.text_), shared_(other.shared_) {
    if (shared_ != nullptr) {
        static_cast<SharedMessage*>(shared_)->count.fetch_add(1, std::memory_order_relaxed);
    }
}

[[gnu::weak]] exception_message& exception_message::operator=(const exception_message& other) noexcept {
    exception_message copy(other);
    const char* const text = text_;
    void* const shared = shared_;
    text_ = copy.text_;
    shared_ = copy.shared_;
    copy.text_ = text;
    copy.shared_ = shared;
    return *this;
}

[[gnu::weak]] exception_message::~exception_message() {
    if (shared_ != nullptr && static_cast<SharedMessage*>(shared_)->count.fetch_sub(1, std::memory_order_acq_rel) == 1) {
        ::operator delete(shared_);
    }
}

} // namespace __etl

// The constructors from a string copy its characters
[[gnu::weak]] logic_error::logic_error(const string& what_arg) : logic_error(what_arg.c_str()) {}
[[gnu::weak]] domain_error::domain_error(const string& what_arg) : domain_error(what_arg.c_str()) {}
[[gnu::weak]] invalid_argument::invalid_argument(const string& what_arg) : invalid_argument(what_arg.c_str()) {}
[[gnu::weak]] length_error::length_error(const string& what_arg) : length_error(what_arg.c_str()) {}
[[gnu::weak]] out_of_range::out_of_range(const string& what_arg) : out_of_range(what_arg.c_str()) {}
[[gnu::weak]] runtime_error::runtime_error(const string& what_arg) : runtime_error(what_arg.c_str()) {}
[[gnu::weak]] range_error::range_error(const string& what_arg) : range_error(what_arg.c_str()) {}
[[gnu::weak]] overflow_error::overflow_error(const string& what_arg) : overflow_error(what_arg.c_str()) {}
[[gnu::weak]] underflow_error::underflow_error(const string& what_arg) : underflow_error(what_arg.c_str()) {}

[[gnu::weak]] logic_error::~logic_error() noexcept = default;
[[gnu::weak]] const char* logic_error::what() const noexcept { return message_.text(); }
[[gnu::weak]] domain_error::~domain_error() noexcept = default;
[[gnu::weak]] invalid_argument::~invalid_argument() noexcept = default;
[[gnu::weak]] length_error::~length_error() noexcept = default;
[[gnu::weak]] out_of_range::~out_of_range() noexcept = default;
[[gnu::weak]] runtime_error::~runtime_error() noexcept = default;
[[gnu::weak]] const char* runtime_error::what() const noexcept { return message_.text(); }
[[gnu::weak]] range_error::~range_error() noexcept = default;
[[gnu::weak]] overflow_error::~overflow_error() noexcept = default;
[[gnu::weak]] underflow_error::~underflow_error() noexcept = default;

} // namespace std
