// Without ETLSTD_CLOCK_FREQUENCY there is no clock and no sleep_for; the calendar and the other clocks never are
#include <chrono>
#include <random>
#include <thread>

namespace std::this_thread {}
// An expected-absent name is ambiguous if a header declares it: a declaration in probe itself would hide it
namespace fallback {
struct steady_clock {};
struct system_clock {};
struct high_resolution_clock {};
struct hh_mm_ss {};
struct year_month_day {};
struct xorshift32_engine {};
struct default_random_engine {};
struct mt19937 {};
struct random_device {};
struct sleep_for {};
struct sleep_until {};
struct yield {};
struct thread {};
struct jthread {};
} // namespace fallback

namespace probe {
using namespace fallback;
using namespace std;
using namespace std::chrono;
using namespace std::this_thread;
steady_clock absent_steady_clock;
system_clock absent_system_clock;
high_resolution_clock absent_high_resolution_clock;
hh_mm_ss absent_hh_mm_ss;
year_month_day absent_year_month_day;
xorshift32_engine absent_xorshift32_engine;
default_random_engine absent_default_random_engine;
mt19937 absent_mt19937;
random_device absent_random_device;
sleep_for absent_sleep_for;
sleep_until absent_sleep_until;
yield absent_yield;
thread absent_thread;
jthread absent_jthread;
} // namespace probe
