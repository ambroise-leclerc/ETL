/// @file text_stream.h
/// @author Ambroise Leclerc
/// @brief Minimal text output: stream insertion over a character sink
//
// Copyright (c) 2026, Ambroise Leclerc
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
#pragma once

#include <charconv>
#include <string_view>
#include <type_traits>

// This is not std::ostream: it has no state, locale, buffer nor error flags, so it lives in namespace etl and
// no standard header is provided for it.

namespace etl {

/// Anything which accepts characters one by one
template <typename S>
concept TextSink = requires(S &sink, char c) { sink.put(c); };

/// Integer printed in another base than 10, built by etl::hex and etl::bin. Negative values show their
/// two's complement representation.
template <typename U, int base> struct Based {
    U value;
};

template <typename T> constexpr auto hex(T value) {
    using U = std::make_unsigned_t<T>;
    return Based<U, 16>{static_cast<U>(value)};
}

template <typename T> constexpr auto bin(T value) {
    using U = std::make_unsigned_t<T>;
    return Based<U, 2>{static_cast<U>(value)};
}

namespace detail {
// The integer types which are printed as numbers, as by std::ostream: not bool nor the character types
template <typename T>
concept PrintedAsNumber = std::is_same_v<T, short> || std::is_same_v<T, unsigned short> || std::is_same_v<T, int> ||
                          std::is_same_v<T, unsigned int> || std::is_same_v<T, long> || std::is_same_v<T, unsigned long> ||
                          std::is_same_v<T, long long> || std::is_same_v<T, unsigned long long>;
} // namespace detail

/// Formats values into a sink, without heap, virtual call nor stream state. The conversions are those of
/// std::ostream with its default flags: char types are characters, bool is 0 or 1.
/// Other types are printed by providing operator<<(TextStream<Sink> &, const Type &).
template <TextSink Sink> class TextStream {
public:
    constexpr TextStream() = default;
    constexpr explicit TextStream(Sink sink) : output(sink) {}

    constexpr Sink &sink() { return output; }

    constexpr TextStream &operator<<(char c) {
        output.put(c);
        return *this;
    }
    constexpr TextStream &operator<<(signed char c) { return *this << static_cast<char>(c); }
    constexpr TextStream &operator<<(unsigned char c) { return *this << static_cast<char>(c); }
    constexpr TextStream &operator<<(bool value) { return *this << (value ? '1' : '0'); }

    /// text must not be null
    constexpr TextStream &operator<<(const char *text) {
        while (*text != '\0')
            output.put(*text++);
        return *this;
    }

    constexpr TextStream &operator<<(std::string_view text) {
        for (std::string_view::size_type pos = 0; pos < text.size(); ++pos)
            output.put(text[pos]);
        return *this;
    }

    template <detail::PrintedAsNumber T> constexpr TextStream &operator<<(T value) { return number<10>(value); }

    template <typename U, int base> constexpr TextStream &operator<<(Based<U, base> based) {
        return number<base>(+based.value);
    }

    // Not supported, rather than silently converted to bool or to an integer
    template <typename T>
        requires(!std::is_same_v<std::remove_const_t<T>, char>)
    TextStream &operator<<(T *) = delete;
    TextStream &operator<<(decltype(nullptr)) = delete;
    TextStream &operator<<(float) = delete;
    TextStream &operator<<(double) = delete;
    TextStream &operator<<(long double) = delete;
    TextStream &operator<<(wchar_t) = delete;
    TextStream &operator<<(char8_t) = delete;
    TextStream &operator<<(char16_t) = delete;
    TextStream &operator<<(char32_t) = delete;

private:
    template <int base, typename T> constexpr TextStream &number(T value) {
        // base 2 needs a character per bit; 3 per byte, and the sign, are enough for base 10 and 16
        char digits[base == 2 ? sizeof(T) * 8 : sizeof(T) * 3 + 1];
        const char *const end = std::to_chars(digits, digits + sizeof(digits), value, base).ptr;
        for (const char *digit = digits; digit != end; ++digit)
            output.put(*digit);
        return *this;
    }

    [[no_unique_address]] Sink output{};
};

/// Sink writing to a hardware USART driver such as etl::Uart0, for diagnostics. The driver must have been
/// started; etl::Uart0::write also needs interrupts enabled, to drain its queue.
template <typename Uart> struct UartSink {
    static void put(char c) { Uart::write(c); }
};

} // namespace etl
