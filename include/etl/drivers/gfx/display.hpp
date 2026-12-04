/// @file display.hpp
/// @author Ambroise Leclerc
/// @brief Portable display driver contract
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

#include <cstddef>
#include <cstdint>

#include <etl/drivers/gfx/bitmap.hpp>

namespace etl::gfx {

namespace detail {
template <uint16_t> struct Extent {};
} // namespace detail

/// What generic drawing code can expect from a display. The origin is the top-left pixel, x goes right and y down.
template <typename D>
concept Display = requires(D &display, uint16_t position, uint8_t channel, RGB24 color, const Bitmask<8, 1> &bitmask) {
    typename detail::Extent<D::width()>;
    typename detail::Extent<D::height()>;
    display.selectWindow(position, position, position, position);
    display.setPixel(position, position, channel, channel, channel);
    display.setPixel(position, position, color);
    display.fill(position, position, position, position, channel, channel, channel);
    display.fill(position, position, position, position, color);
    display.fill(position, position, color, bitmask);
};

/// CRTP base implementing the Display contract, without any storage nor virtual call. All drawing is clipped to the
/// screen. Derived provides these public members, which only receive coordinates inside the screen:
///   - void writePixel(x, y, r, g, b)                  required
///   - void writeRect(x, y, width, height, r, g, b)    optional, for faster fills; rectangles are not empty
///   - void writeWindow(x, y, width, height)           optional, e.g. the address window of a panel controller
/// A Derived which declares its own setPixel or fill, or inherits one from another base, must add using declarations.
template <typename Derived, uint16_t w, uint16_t h> class DisplayBase {
public:
    static constexpr uint16_t width() { return w; }
    static constexpr uint16_t height() { return h; }

    /// Selects the area of interest of the device. It does not offset nor restrict the drawing functions.
    void selectWindow(uint16_t x, uint16_t y, uint16_t width, uint16_t height) {
        if constexpr (requires(Derived &display) { display.writeWindow(x, y, width, height); }) {
            const uint16_t columns = clip(x, width, w);
            const uint16_t lines = clip(y, height, h);
            if (columns != 0 && lines != 0)
                derived().writeWindow(x, y, columns, lines);
        }
    }

    void setPixel(uint16_t x, uint16_t y, uint8_t r, uint8_t g, uint8_t b) {
        if (x < w && y < h)
            derived().writePixel(x, y, r, g, b);
    }

    template <typename RgbColor> void setPixel(uint16_t x, uint16_t y, RgbColor color) {
        setPixel(x, y, color.red(), color.green(), color.blue());
    }

    /// Fills the pixels of [x, x + width[ x [y, y + height[
    void fill(uint16_t x, uint16_t y, uint16_t width, uint16_t height, uint8_t r, uint8_t g, uint8_t b) {
        const uint16_t columns = clip(x, width, w);
        const uint16_t lines = clip(y, height, h);
        if (columns == 0 || lines == 0)
            return;
        if constexpr (requires(Derived &display) { display.writeRect(x, y, columns, lines, r, g, b); }) {
            derived().writeRect(x, y, columns, lines, r, g, b);
        } else {
            for (uint16_t line = 0; line < lines; ++line)
                for (uint16_t column = 0; column < columns; ++column)
                    derived().writePixel(static_cast<uint16_t>(x + column), static_cast<uint16_t>(y + line), r, g, b);
        }
    }

    template <typename RgbColor> void fill(uint16_t x, uint16_t y, uint16_t width, uint16_t height, RgbColor color) {
        fill(x, y, width, height, color.red(), color.green(), color.blue());
    }

    /// 1 bit blit: draws the set pixels of the bitmask with the foreground color, leaves the others untouched.
    template <typename RgbColor, typename Mask> void fill(uint16_t x, uint16_t y, RgbColor foreground, const Mask &bitmask) {
        const uint16_t columns = clip(x, bitmask.width(), w);
        const uint16_t lines = clip(y, bitmask.height(), h);
        for (uint16_t line = 0; line < lines; ++line)
            for (uint16_t column = 0; column < columns; ++column)
                if (bitmask.test(static_cast<size_t>(line) * bitmask.width() + column))
                    setPixel(static_cast<uint16_t>(x + column), static_cast<uint16_t>(y + line), foreground);
    }

private:
    friend Derived;
    DisplayBase() = default;

    Derived &derived() { return static_cast<Derived &>(*this); }

    /// Length of the part of [start, start + length[ which lies in [0, limit[
    static constexpr uint16_t clip(uint16_t start, uint16_t length, uint16_t limit) {
        if (start >= limit)
            return 0;
        const auto room = static_cast<uint16_t>(limit - start);
        return length < room ? length : room;
    }
};

} // namespace etl::gfx
