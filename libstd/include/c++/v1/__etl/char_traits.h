/// @file char_traits.h
/// @data 17/04/2014 16:31:53
/// @author Ambroise Leclerc
/// @brief Abstracts basic character and string operations for a given character type.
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
#pragma once

#include "../compare"
#include "../cstddef"
#include "../cstdint"
#include "fpos.h"

namespace std {

// Only the specializations required by [char.traits.specializations] are defined
template <typename CharT> struct char_traits;

namespace __etl {
template <typename CharT, typename IntType, typename Unsigned> struct char_traits_base {
    using char_type = CharT;
    using int_type = IntType;
    using off_type = streamoff;
    using pos_type = fpos<mbstate_t>; // streampos, wstreampos, u8streampos, u16streampos and u32streampos
    using state_type = mbstate_t;
    using comparison_category = strong_ordering;

    static constexpr void assign(char_type &r, const char_type &a) noexcept { r = a; }
    static constexpr bool eq(char_type a, char_type b) noexcept { return a == b; }
    static constexpr bool lt(char_type a, char_type b) noexcept { return static_cast<Unsigned>(a) < static_cast<Unsigned>(b); }

    static constexpr int compare(const char_type *s1, const char_type *s2, size_t n) {
        for (size_t i = 0; i < n; ++i) {
            if (!eq(s1[i], s2[i]))
                return lt(s1[i], s2[i]) ? -1 : 1;
        }
        return 0;
    }
    static constexpr size_t length(const char_type *s) {
        size_t count = 0;
        while (!eq(s[count], char_type()))
            ++count;
        return count;
    }
    static constexpr const char_type *find(const char_type *s, size_t n, const char_type &a) {
        for (size_t i = 0; i < n; ++i) {
            if (eq(s[i], a))
                return s + i;
        }
        return nullptr;
    }
    static constexpr char_type *move(char_type *s1, const char_type *s2, size_t n) {
        if consteval {
            // Through a temporary: overlap cannot be detected by comparing addresses, which is not a constant expression
            // for unrelated objects such as a literal (Clang 18)
            char_type *buffer = new char_type[n];
            for (size_t i = 0; i < n; ++i)
                buffer[i] = s2[i];
            for (size_t i = 0; i < n; ++i)
                s1[i] = buffer[i];
            delete[] buffer;
        } else {
            if (n != 0)
                __builtin_memmove(s1, s2, n * sizeof(char_type));
        }
        return s1;
    }
    static constexpr char_type *copy(char_type *s1, const char_type *s2, size_t n) {
        if consteval {
            for (size_t i = 0; i < n; ++i)
                s1[i] = s2[i];
        } else {
            if (n != 0)
                __builtin_memcpy(s1, s2, n * sizeof(char_type));
        }
        return s1;
    }
    static constexpr char_type *assign(char_type *s, size_t n, char_type a) {
        for (size_t i = 0; i < n; ++i)
            s[i] = a;
        return s;
    }

    static constexpr int_type eof() noexcept { return static_cast<int_type>(-1); }
    static constexpr int_type not_eof(int_type c) noexcept { return c == eof() ? int_type(0) : c; }
    static constexpr char_type to_char_type(int_type c) noexcept { return static_cast<char_type>(c); }
    static constexpr int_type to_int_type(char_type c) noexcept { return static_cast<int_type>(static_cast<Unsigned>(c)); }
    static constexpr bool eq_int_type(int_type a, int_type b) noexcept { return a == b; }
};
} // namespace __etl

template <> struct char_traits<char> : __etl::char_traits_base<char, int, unsigned char> {};
template <> struct char_traits<wchar_t> : __etl::char_traits_base<wchar_t, __WINT_TYPE__, wchar_t> {};
template <> struct char_traits<char8_t> : __etl::char_traits_base<char8_t, unsigned int, char8_t> {};
// Every value of int_type is a code unit: eof() is 0xFFFF, which encodes a noncharacter, and to_int_type() maps that
// one code unit to the replacement character so that no character compares equal to eof(), as libstdc++ does
template <> struct char_traits<char16_t> : __etl::char_traits_base<char16_t, uint_least16_t, char16_t> {
    static constexpr int_type to_int_type(char_type c) noexcept {
        return c == to_char_type(eof()) ? int_type(0xFFFD) : static_cast<int_type>(c);
    }
};
template <> struct char_traits<char32_t> : __etl::char_traits_base<char32_t, uint_least32_t, char32_t> {};

} // namespace std
