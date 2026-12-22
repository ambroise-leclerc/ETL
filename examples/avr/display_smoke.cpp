// The portable display contract with a RAM-less driver, streaming the pixels to the GPIOR0 register.
#include <etl.h>
#include <etl/drivers/gfx/display.hpp>

// The AVR Dx headers name the general purpose register GPR_GPR0
#if !defined(GPIOR0) && defined(GPR_GPR0)
#define GPIOR0 GPR_GPR0
#endif

namespace gfx = etl::gfx;

class Panel : public gfx::DisplayBase<Panel, 128, 64> {
public:
    void writePixel(uint16_t x, uint16_t y, uint8_t r, uint8_t g, uint8_t b) {
        GPIOR0 = static_cast<uint8_t>(x);
        GPIOR0 = static_cast<uint8_t>(y);
        GPIOR0 = r;
        GPIOR0 = g;
        GPIOR0 = b;
    }
};

static_assert(gfx::Display<Panel>);

constexpr gfx::Bitmask<5, 3> arrow{"  *  "
                                   " *** "
                                   "*****"};
volatile uint16_t position;
volatile uint16_t color;

int main() {
    Panel panel;
    gfx::RGBBitmap<2, 2, gfx::RGB15> bitmap{};
    bitmap.buffer[0] = gfx::RGB15(color);

    for (;;) {
        const uint16_t x = position;
        panel.selectWindow(x, x, 16, 16);
        panel.fill(x, x, 16, 16, bitmap.buffer[0]);
        panel.setPixel(x, x, gfx::RGB24(1, 2, 3));
        panel.fill(x, x, gfx::RGB24(255, 0, 0), arrow);
    }
}
