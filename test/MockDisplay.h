// Framebuffer displays for the host tests.
#pragma once
#include <array>
#include <cstdint>
#include <string>

#include <etl/drivers/gfx/display.hpp>

/// Only provides the required hook, as the simplest RAM-less panel driver would.
template <uint16_t w, uint16_t h> class MockDisplay : public etl::gfx::DisplayBase<MockDisplay<w, h>, w, h> {
public:
    void writePixel(uint16_t x, uint16_t y, uint8_t r, uint8_t g, uint8_t b) {
        pixels.at(y * w + x) = {r, g, b};
        ++writes;
    }

    bool lit(uint16_t x, uint16_t y) const { return pixels.at(y * w + x).red() != 0; }

    /// One character per pixel, row by row, in the format of etl::gfx::Bitmask
    std::string picture() const {
        std::string result;
        for (const auto &pixel : pixels)
            result += pixel.red() != 0 ? '*' : ' ';
        return result;
    }

    std::array<etl::gfx::RGB24, w * h> pixels{};
    int writes = 0;
};

/// Provides every hook and records the calls.
class MockPanel : public etl::gfx::DisplayBase<MockPanel, 16, 8> {
public:
    struct Rectangle {
        uint16_t x, y, width, height;
        bool operator==(const Rectangle &) const = default;
    };

    void writePixel(uint16_t, uint16_t, uint8_t, uint8_t, uint8_t) { ++pixelWrites; }
    void writeRect(uint16_t x, uint16_t y, uint16_t width, uint16_t height, uint8_t, uint8_t, uint8_t) {
        rect = {x, y, width, height};
        ++rectWrites;
    }
    void writeWindow(uint16_t x, uint16_t y, uint16_t width, uint16_t height) { window = {x, y, width, height}; }

    Rectangle rect{}, window{};
    int pixelWrites = 0;
    int rectWrites = 0;
};
