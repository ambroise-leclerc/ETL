// <chrono>, <thread> and <random> with a configured clock, instantiated for every target (16-bit int and size_t on AVR)
#define ETLSTD_CLOCK_FREQUENCY 250000

#include <chrono>
#include <random>
#include <thread>

#include <etl/random.h>

using namespace std;
using namespace std::chrono_literals;

static_assert(__cpp_lib_chrono_udls == 201304L);
static_assert(is_same_v<chrono::steady_clock::period, ratio<1, 250000>>);
static_assert(chrono::duration_cast<chrono::milliseconds>(1h) == 3600000ms);
static_assert(chrono::round<chrono::seconds>(90500ms) == 90s);

long instantiate(unsigned seed, long long count) {
    etl::xorshift32_engine engine(seed);
    uniform_int_distribution<int> whole(numeric_limits<int>::min(), numeric_limits<int>::max());
    uniform_int_distribution<long long> wide(-count, count);
    uniform_int_distribution<unsigned short> narrow(1, 6);
    const auto start = chrono::steady_clock::now();
    this_thread::sleep_for(chrono::milliseconds(count));
    this_thread::sleep_for(chrono::hours(1));
    this_thread::sleep_for(chrono::duration<float>(1.5F));
    this_thread::sleep_for(chrono::duration<int, ratio<1, 3>>(whole(engine)));
    const auto elapsed = chrono::steady_clock::now() - start;
    return static_cast<long>(chrono::floor<chrono::milliseconds>(elapsed).count() + wide(engine) + narrow(engine));
}
