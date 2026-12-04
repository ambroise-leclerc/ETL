// etl::TextStream with its USART and display sinks.
#include "../libstd_harness/harness.h"

#include <climits>
#include <cstdint>
#include <string_view>

#include <etl/drivers/gfx/text_sink.hpp>
#include <etl/text_stream.h>

using namespace std;

namespace {

struct Buffer {
    char text[128]{};
    unsigned length = 0;
    void put(char c) {
        if (length < sizeof(text))
            text[length++] = c;
    }
    bool is(const char *expected) const { return string_view(text, length) == string_view(expected); }
};

struct FakeUart {
    inline static Buffer sent{};
    static void write(uint8_t datum) { sent.put(static_cast<char>(datum)); }
};

template <uint16_t w, uint16_t h> struct Screen : etl::gfx::DisplayBase<Screen<w, h>, w, h> {
    void writePixel(uint16_t x, uint16_t y, uint8_t r, uint8_t, uint8_t) { red[y][x] = r; }

    /// Whether the cell at (x, y) shows the glyph of c in the given colors
    bool shows(uint16_t x, uint16_t y, char c, uint8_t ink = 255, uint8_t paper = 0) const {
        for (uint8_t column = 0; column < 6; ++column) {
            const uint8_t bits = column < 5 ? etl::gfx::Font5x7::column(c, column) : uint8_t{0};
            for (uint8_t row = 0; row < 8; ++row)
                if (red[y + row][x + column] != ((bits >> row & 1U) != 0 ? ink : paper))
                    return false;
        }
        return true;
    }

    uint8_t red[h][w]{};
};

using Stream = etl::TextStream<Buffer>;

template <typename T>
concept Printable = requires(Stream &out, T value) { out << value; };

static_assert(Printable<int> && Printable<uint8_t> && Printable<const char *> && Printable<char *> && Printable<string_view>);
static_assert(!Printable<float> && !Printable<double> && !Printable<void *> && !Printable<int *> && !Printable<wchar_t>);
static_assert(!Printable<decltype(nullptr)> && !Printable<const unsigned char *>);

// A stream over a stateless sink has no storage
static_assert(sizeof(etl::TextStream<etl::UartSink<FakeUart>>) == 1);

struct Point {
    int x, y;
};
template <typename Sink> etl::TextStream<Sink> &operator<<(etl::TextStream<Sink> &out, const Point &point) {
    return out << '(' << point.x << ',' << point.y << ')';
}

} // namespace

TEST_CASE("text, characters and booleans") {
    Stream out;
    char mutableText[] = "cd";
    out << "ab" << mutableText << string_view("efgh", 3) << 'i' << static_cast<signed char>('j')
        << static_cast<unsigned char>('k') << true << false << "";
    CHECK(out.sink().is("abcdefgijk10"));
}

TEST_CASE("integers") {
    Stream out;
    out << 0 << ' ' << -42 << ' ' << static_cast<short>(-7) << ' ' << 65535U << ' ' << 100000L;
    CHECK(out.sink().is("0 -42 -7 65535 100000"));

    Stream extremes;
    extremes << LLONG_MIN << ' ' << ULLONG_MAX;
    CHECK(extremes.sink().is("-9223372036854775808 18446744073709551615"));
}

TEST_CASE("other bases") {
    Stream out;
    out << etl::hex(255) << ' ' << etl::hex(static_cast<int8_t>(-1)) << ' ' << etl::bin(static_cast<uint8_t>(5)) << ' '
        << etl::hex('A');
    CHECK(out.sink().is("ff ff 101 41"));

    Stream widest;
    widest << etl::bin(ULLONG_MAX);
    CHECK_EQ(widest.sink().length, 64U);
}

TEST_CASE("user types") {
    Stream out;
    out << Point{1, -2};
    CHECK(out.sink().is("(1,-2)"));
}

TEST_CASE("USART sink") {
    etl::TextStream<etl::UartSink<FakeUart>> log;
    log << "t=" << 12 << '\n';
    CHECK(FakeUart::sent.is("t=12\n"));
}

TEST_CASE("font") {
    // 'L': a full left column and the bottom row
    CHECK_EQ(etl::gfx::Font5x7::column('L', 0), 0x7F);
    CHECK_EQ(etl::gfx::Font5x7::column('L', 4), 0x40);
    CHECK_EQ(etl::gfx::Font5x7::column(' ', 2), 0);
    CHECK_EQ(etl::gfx::Font5x7::column('~', 0), 0x08);
    for (uint8_t column = 0; column < 5; ++column) {
        CHECK_EQ(etl::gfx::Font5x7::column('\x7f', column), etl::gfx::Font5x7::column('?', column));
        CHECK_EQ(etl::gfx::Font5x7::column('\x01', column), etl::gfx::Font5x7::column('?', column));
        CHECK_EQ(etl::gfx::Font5x7::column('\xe9', column), etl::gfx::Font5x7::column('?', column));
    }
}

TEST_CASE("display sink: lines, wrapping and return to the top") {
    using Display = Screen<14, 16>; // 2 columns, 2 lines
    Display screen;
    etl::TextStream out{etl::gfx::DisplayTextSink<Display>{screen}};

    out << "AB";
    CHECK(screen.shows(0, 0, 'A'));
    CHECK(screen.shows(6, 0, 'B'));
    CHECK_EQ(out.sink().x(), 12);
    CHECK_EQ(out.sink().y(), 0);

    out << 'C';
    CHECK(screen.shows(0, 8, 'C'));

    out << "\rD";
    CHECK(screen.shows(0, 8, 'D'));

    out << "\nE"; // below the last line
    CHECK(screen.shows(0, 0, 'E'));
    CHECK(screen.shows(6, 0, 'B'));
}

TEST_CASE("display sink: a full line followed by a newline leaves no empty line") {
    using Display = Screen<12, 24>;
    Display screen;
    etl::gfx::DisplayTextSink<Display> sink{screen};
    etl::TextStream out{sink};
    out << 12 << '\n' << 3;
    CHECK(screen.shows(6, 0, '2'));
    CHECK(screen.shows(0, 8, '3'));
}

TEST_CASE("display sink: colors, position and clipping") {
    using Display = Screen<8, 8>;
    Display screen;
    etl::gfx::DisplayTextSink<Display> sink{screen, {200, 0, 0}, {10, 0, 0}};
    sink.put('H');
    CHECK(screen.shows(0, 0, 'H', 200, 10));
    sink.moveTo(4, 4); // does not fit horizontally: wraps, and there is a single line
    sink.put('I');
    CHECK(screen.shows(0, 0, 'I', 200, 10));
    sink.moveTo(2, 4); // clipped at the bottom
    sink.put('J');
    CHECK_EQ(sink.x(), 8);
    // Entirely below the screen: nothing is drawn, in particular not at the top
    Display blank;
    etl::gfx::DisplayTextSink<Display> below{blank, {200, 0, 0}, {10, 0, 0}};
    below.moveTo(0, 65535);
    below.put('H');
    for (uint16_t y = 0; y < 8; ++y)
        for (uint16_t x = 0; x < 8; ++x)
            CHECK_EQ(blank.red[y][x], 0);
}
