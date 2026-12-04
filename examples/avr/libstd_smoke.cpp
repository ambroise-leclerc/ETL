
#include <etl.h>
#include <etl/CircularBuffer.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <queue>
#include <ranges>
#include <string_view>

int main() {
    constexpr std::string_view text("avr-libstd");
    std::array<unsigned char, 3> data{{1, 2, 3}};
    std::queue<unsigned char, etl::CircularBuffer<unsigned char, 4>> fifo;
    fifo.push(data[0]);
    fifo.push(static_cast<unsigned char>(std::chrono::milliseconds(2).count()));

    // Views and algorithms over static storage, volatile to keep them in the image
    volatile unsigned char input = 3;
    std::array<unsigned char, 5> samples{{input, 1, 4, 1, 5}};
    std::ranges::sort(samples);
    std::ranges::stable_sort(samples, std::ranges::greater{});
    int sum = 0;
    for (int value : samples | std::views::filter([](int v) { return v > 1; }) | std::views::transform([](int v) { return 2 * v; }))
        sum += value;
    data[1] = static_cast<unsigned char>(sum);

    return text.starts_with("avr") && fifo.front() == 1 && data[1] != 0 ? 0 : 1;
}
