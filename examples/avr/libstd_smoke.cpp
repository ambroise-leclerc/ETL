
#include <algorithm>
#include <array>
#include <atomic>
#include <bitset>
#include <chrono>
#include <etl.h>
#include <etl/CircularBuffer.h>
#include <queue>
#include <ranges>
#include <string>
#include <string_view>

namespace {

struct Sample {
    unsigned char channel;
    int value;
};

std::atomic<unsigned char> ticks;
std::atomic<long> total;
std::atomic<int *> cursor;
std::atomic<float> level;
std::atomic<Sample> last;
std::atomic_flag busy = ATOMIC_FLAG_INIT;
volatile std::atomic<unsigned> events;
long long shared_count;
int slots[4];

// Every kind of operation, kept in the image to inspect the critical sections
[[gnu::noinline]] int atomics(unsigned char input) {
    ticks.store(input);
    ticks.fetch_add(1);
    total += input;
    total.fetch_and(0xff);
    cursor.store(slots);
    ++cursor;
    level.fetch_add(input);
    last.store(Sample{input, 2});
    Sample expected{input, 2};
    last.compare_exchange_strong(expected, Sample{input, 3});
    std::atomic_ref<long long> count(shared_count);
    count.fetch_add(input);
    events.fetch_or(1U);
    while (busy.test_and_set(std::memory_order_acquire)) {
        busy.wait(true, std::memory_order_relaxed);
    }
    busy.clear(std::memory_order_release);
    busy.notify_one();
    total.wait(-1L);
    std::atomic_thread_fence(std::memory_order_seq_cst);
    std::atomic_signal_fence(std::memory_order_seq_cst);
    return ticks.load() + static_cast<int>(total.exchange(0)) + static_cast<int>(cursor.load() - slots) +
           static_cast<int>(level.load()) + last.load().value + static_cast<int>(count.load()) +
           static_cast<int>(events.load());
}

// Fixed storage first, then the heap-owning string; the checked accesses stay out of line
[[gnu::noinline]] bool containers(unsigned char input) {
    std::bitset<20> flags(input);
    flags <<= 3;
    flags.set(1);
    std::string line("avr");
    line += ' ';
    line.insert(0, line);
    line.replace(0, 3, flags.to_string(), 0, 4);
    const std::string_view view = line;
    std::queue<unsigned char, etl::CircularBuffer<unsigned char, 4>> fifo;
    fifo.push(static_cast<unsigned char>(flags.count()));
    return view.find("avr") != std::string_view::npos && line.starts_with("00") && fifo.size() == 1 &&
           flags.to_ulong() > 0 && (line <=> "a") < 0;
}

} // namespace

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
    for (int value :
         samples | std::views::filter([](int v) { return v > 1; }) | std::views::transform([](int v) { return 2 * v; }))
        sum += value;
    data[1] = static_cast<unsigned char>(sum);

    return text.starts_with("avr") && fifo.front() == 1 && data[1] != 0 && atomics(input) != 0 && containers(input) ? 0 : 1;
}
