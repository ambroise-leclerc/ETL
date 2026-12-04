/// @file text_sink.hpp
/// @author Ambroise Leclerc
/// @brief Text rendering on a display, as a sink of etl::TextStream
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

#include <cstdint>

#include <etl/drivers/gfx/display.hpp>
#include <etl/drivers/gfx/font5x7.hpp>

namespace etl::gfx {

/// Draws characters on a display, in cells of one pixel more than the glyphs of the font, from a cursor which
/// starts at the top-left corner. '\n' starts a new line and '\r' returns to its beginning. A character which
/// does not fit on the line wraps to the next one. There is no scrolling: after the last line, text goes back
/// to the top and overwrites the cells it is drawn on. Cells are opaque, drawn with setPixel.
template <Display D, typename Font = Font5x7> class DisplayTextSink {
public:
    static constexpr uint8_t cellWidth = Font::width + 1;
    static constexpr uint8_t cellHeight = Font::height + 1;
    static_assert(D::width() >= cellWidth && D::height() >= cellHeight, "The display is smaller than a character");

    explicit DisplayTextSink(D &display, RGB24 foreground = {255, 255, 255}, RGB24 background = {})
        : target(&display), ink(foreground), paper(background) {}

    /// Position of the top-left pixel of the next character
    void moveTo(uint16_t x, uint16_t y) {
        left = x;
        top = y;
    }
    uint16_t x() const { return left; }
    uint16_t y() const { return top; }

    void put(char c) {
        if (c == '\n') {
            newLine();
        } else if (c == '\r') {
            left = 0;
        } else {
            if (static_cast<uint32_t>(left) + cellWidth > D::width())
                newLine();
            draw(c);
            left = static_cast<uint16_t>(left + cellWidth);
        }
    }

private:
    void newLine() {
        left = 0;
        const bool fits = static_cast<uint32_t>(top) + 2U * cellHeight <= D::height();
        top = fits ? static_cast<uint16_t>(top + cellHeight) : uint16_t{0};
    }

    void draw(char c) {
        for (uint8_t column = 0; column < cellWidth; ++column) {
            const uint8_t bits = column < Font::width ? Font::column(c, column) : uint8_t{0};
            for (uint8_t row = 0; row < cellHeight; ++row) {
                // Checked before narrowing: a cursor near 65535 must not wrap around to the top
                if (static_cast<uint32_t>(top) + row >= D::height())
                    break;
                target->setPixel(static_cast<uint16_t>(left + column), static_cast<uint16_t>(top + row),
                                 (bits >> row & 1U) != 0 ? ink : paper);
            }
        }
    }

    D *target;
    RGB24 ink, paper;
    uint16_t left = 0, top = 0;
};

} // namespace etl::gfx
