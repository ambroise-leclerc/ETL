#include <catch.hpp>

#include <string>

#include "MockDisplay.h"

namespace {

using etl::gfx::Bitmask;
using etl::gfx::RGB15;
using etl::gfx::RGB24;
using Screen = MockDisplay<6, 4>;

static_assert(etl::gfx::Display<Screen>);
static_assert(etl::gfx::Display<MockPanel>);
static_assert(!etl::gfx::Display<int>);
static_assert(std::is_empty_v<etl::gfx::DisplayBase<Screen, 6, 4>>);

static_assert(RGB15(0xFF, 0, 0).value == 0x7C00);
static_assert(RGB15(0, 0xFF, 0).value == 0x03E0);
static_assert(RGB15(0, 0, 0xFF).value == 0x001F);
static_assert(RGB15(0x88, 0x50, 0x28).red() == 0x88);
static_assert(RGB15(0x88, 0x50, 0x28).green() == 0x50);
static_assert(RGB15(0x88, 0x50, 0x28).blue() == 0x28);

// Any size, readable at compile time
constexpr Bitmask<5, 4> shape{"*    "
                              " *   "
                              "    *"
                              "** **"};
static_assert(shape.size() == 20 && shape.test(0) && !shape.test(1) && shape.test(6) && shape.test(19));

constexpr RGB24 white{255, 255, 255};

} // namespace

SCENARIO("Display drawing", "[display]") {
    GIVEN("a blank screen") {
        Screen screen;

        WHEN("a rectangle is filled") {
            screen.fill(1, 1, 3, 2, white);
            THEN("exactly width x height pixels are written") {
                REQUIRE(screen.writes == 6);
                REQUIRE(screen.picture() == "      "
                                            " ***  "
                                            " ***  "
                                            "      ");
            }
        }

        WHEN("a rectangle crosses the right and bottom edges") {
            screen.fill(4, 3, 0xFFFF, 0xFFFF, white);
            THEN("it is clipped, without wrapping to the next line") {
                REQUIRE(screen.writes == 2);
                REQUIRE(screen.lit(4, 3));
                REQUIRE(screen.lit(5, 3));
            }
        }

        WHEN("drawing is empty or outside of the screen") {
            screen.fill(0, 0, 0, 4, white);
            screen.fill(0, 0, 6, 0, white);
            screen.fill(6, 0, 1, 1, white);
            screen.fill(0, 4, 1, 1, white);
            screen.setPixel(6, 0, white);
            screen.setPixel(0, 4, 255, 255, 255);
            screen.fill(6, 4, white, shape);
            THEN("nothing is written") { REQUIRE(screen.writes == 0); }
        }

        WHEN("a pixel is set from a 15 bits color") {
            screen.setPixel(2, 3, RGB15(0xF8, 0x80, 0x08));
            THEN("its channels are converted") {
                const auto pixel = screen.pixels[3 * 6 + 2];
                REQUIRE(pixel.red() == 0xF8);
                REQUIRE(pixel.green() == 0x80);
                REQUIRE(pixel.blue() == 0x08);
            }
        }

        WHEN("a bitmask is drawn") {
            screen.fill(1, 0, white, shape);
            THEN("it keeps its orientation") {
                REQUIRE(screen.picture() == " *    "
                                            "  *   "
                                            "     *"
                                            " ** **");
            }
        }

        WHEN("a bitmask is clipped") {
            screen.fill(3, 1, white, shape);
            THEN("its lines are not skewed") {
                REQUIRE(screen.picture() == "      "
                                            "   *  "
                                            "    * "
                                            "      ");
            }
        }
    }

    GIVEN("a panel with all the hooks") {
        MockPanel panel;

        WHEN("it is filled") {
            panel.fill(10, 6, 100, 100, white);
            THEN("the rectangle hook receives the clipped area") {
                REQUIRE(panel.rect == MockPanel::Rectangle{10, 6, 6, 2});
                REQUIRE(panel.rectWrites == 1);
                REQUIRE(panel.pixelWrites == 0);
            }
        }

        WHEN("a window is selected") {
            panel.selectWindow(2, 3, 100, 2);
            THEN("the window hook receives the clipped area") { REQUIRE(panel.window == MockPanel::Rectangle{2, 3, 14, 2}); }
            THEN("an empty window is not forwarded") {
                panel.selectWindow(16, 0, 1, 1);
                REQUIRE(panel.window == MockPanel::Rectangle{2, 3, 14, 2});
            }
        }
    }
}
