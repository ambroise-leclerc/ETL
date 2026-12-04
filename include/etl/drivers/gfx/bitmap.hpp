/// @file bitmap.hpp
/// @author Ambroise Leclerc
/// @brief Platform independent color and bitmap types
//
// Copyright (c) 2017, Ambroise Leclerc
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

#include <array>
#include <cstddef>
#include <cstdint>

namespace etl::gfx {

class RGB24 {
public:
    using DataType = uint8_t;

    constexpr RGB24() = default;
    constexpr RGB24(uint8_t red, uint8_t green, uint8_t blue) : redValue(red), greenValue(green), blueValue(blue) {}

    constexpr uint8_t red() const { return redValue; }
    constexpr uint8_t green() const { return greenValue; }
    constexpr uint8_t blue() const { return blueValue; }
    constexpr void set(uint8_t red, uint8_t green, uint8_t blue) {
        redValue = red;
        greenValue = green;
        blueValue = blue;
    }

    uint8_t redValue{}, greenValue{}, blueValue{};
};

/// 5 bits per channel (0RRRRRGGGGGBBBBB). The channel accessors return the 5 bits in the high part of a byte.
class RGB15 {
public:
    constexpr RGB15() = default;
    constexpr RGB15(uint8_t red, uint8_t green, uint8_t blue)
        : value(static_cast<uint16_t>((red & 0xF8U) << 7 | (green & 0xF8U) << 2 | blue >> 3)) {}
    constexpr RGB15(uint16_t value) : value(value) {}

    constexpr uint8_t red() const { return static_cast<uint8_t>((value & 0x7C00U) >> 7); }
    constexpr uint8_t green() const { return static_cast<uint8_t>((value & 0x03E0U) >> 2); }
    constexpr uint8_t blue() const { return static_cast<uint8_t>((value & 0x001FU) << 3); }

    uint16_t value{};
};

template <uint16_t w, uint16_t h, typename RgbColor> class RGBBitmap {
public:
    static constexpr uint16_t width() { return w; }
    static constexpr uint16_t height() { return h; }

    std::array<RgbColor, size_t{w} * h> buffer;
};

/// 1 bit per pixel bitmap, stored row by row from the top-left pixel.
template <uint16_t w, uint16_t h> class Bitmask {
public:
    constexpr Bitmask() = default;

    /// @param pattern one character per pixel, row by row: '*' sets the pixel, any other character clears it.
    constexpr Bitmask(const char (&pattern)[size_t{w} * h + 1]) {
        for (size_t pos = 0; pos < size(); ++pos)
            set(pos, pattern[pos] == '*');
    }

    static constexpr uint16_t width() { return w; }
    static constexpr uint16_t height() { return h; }
    static constexpr size_t size() { return size_t{w} * h; }

    constexpr bool test(size_t pos) const { return (bits[pos / 8] >> (pos % 8) & 1U) != 0; }
    constexpr void set(size_t pos, bool value = true) {
        const auto mask = static_cast<uint8_t>(1U << (pos % 8));
        bits[pos / 8] = static_cast<uint8_t>(value ? bits[pos / 8] | mask : bits[pos / 8] & ~mask);
    }

private:
    uint8_t bits[(size_t{w} * h + 7) / 8]{};
};

} // namespace etl::gfx
