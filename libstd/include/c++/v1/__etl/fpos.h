/// @file __etl/fpos.h
/// @author Ambroise Leclerc
/// @brief std::streamoff, std::fpos and std::mbstate_t ([stream.types], [fpos], [cwchar.syn]): the types which the
/// members off_type, pos_type and state_type of std::char_traits name
//
// Embedded Template Library
// Copyright (c) 2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
//
// There is no hosted I/O in this library: <ios>, <iosfwd> and <cwchar> are not provided. These declarations come with
// <string_view> and <string>, so that char_traits is complete.
#pragma once

#include "../type_traits"

#if __has_include(<wchar.h>)
#include <wchar.h>
#endif

namespace std {

#if __has_include(<wchar.h>)
using ::mbstate_t;
#else
/// avr-libc has no multibyte conversion, hence no conversion state to keep: an object of this type holds nothing
struct mbstate_t {
    unsigned char __unused;
};
#endif

using streamoff = long long;

template <typename StateT> class fpos {
public:
    constexpr fpos(streamoff offset = streamoff()) : offset_(offset) {}

    constexpr operator streamoff() const { return offset_; }

    constexpr StateT state() const { return state_; }
    constexpr void state(StateT value) { state_ = value; }

    // Templates, so that an offset of any integer type is an exact match: with a streamoff parameter, p + 1 would be
    // ambiguous with the built-in addition of the offset which p converts to
    template <typename Integer>
        requires is_integral_v<Integer>
    constexpr fpos &operator+=(Integer offset) {
        offset_ += static_cast<streamoff>(offset);
        return *this;
    }
    template <typename Integer>
        requires is_integral_v<Integer>
    constexpr fpos &operator-=(Integer offset) {
        offset_ -= static_cast<streamoff>(offset);
        return *this;
    }
    template <typename Integer>
        requires is_integral_v<Integer>
    constexpr fpos operator+(Integer offset) const {
        fpos result(*this);
        result += offset;
        return result;
    }
    template <typename Integer>
        requires is_integral_v<Integer>
    constexpr fpos operator-(Integer offset) const {
        fpos result(*this);
        result -= offset;
        return result;
    }
    constexpr streamoff operator-(const fpos &other) const { return offset_ - other.offset_; }

    friend constexpr bool operator==(const fpos &left, const fpos &right) { return left.offset_ == right.offset_; }

private:
    streamoff offset_;
    StateT state_ = StateT();
};

using streampos = fpos<mbstate_t>;
using wstreampos = fpos<mbstate_t>;
using u8streampos = fpos<mbstate_t>;
using u16streampos = fpos<mbstate_t>;
using u32streampos = fpos<mbstate_t>;

} // namespace std
