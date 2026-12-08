/// @file test/libstd/chrono.cpp
/// @data 06/06/2016 22:23:53
/// @author Ambroise Leclerc
/// @brief BDD tests for chrono
//
// Copyright (c) 2016, Ambroise Leclerc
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
#include "../libstd_harness/bdd.h"

#include <chrono>
#include <stdint.h>

#include "clock_fixture.h"

using namespace std;
using namespace std::chrono;
using namespace std::chrono_literals;

// Predefined durations: signed, with at least the bits of [time.syn]
static_assert(is_signed_v<nanoseconds::rep> && sizeof(nanoseconds::rep) >= 8 && sizeof(seconds::rep) >= 5);
static_assert(sizeof(minutes::rep) >= 4 && sizeof(hours::rep) >= 3 && sizeof(years::rep) >= 3);
static_assert(is_same_v<days::period, ratio<86400>> && is_same_v<weeks::period, ratio<604800>>);
static_assert(is_same_v<months::period, ratio<2629746>> && is_same_v<years::period, ratio<31556952>>);

// Traits and common types
static_assert(treat_as_floating_point_v<double> && !treat_as_floating_point_v<long>);
static_assert(duration_values<int>::zero() == 0 && duration_values<int>::max() == numeric_limits<int>::max() &&
              duration_values<int>::min() == numeric_limits<int>::lowest());
static_assert(is_same_v<common_type_t<duration<int, ratio<1, 3>>, duration<int, ratio<1, 2>>>, duration<int, ratio<1, 6>>>);
static_assert(is_same_v<common_type_t<duration<int, ratio<2, 6>>>, duration<int, ratio<1, 3>>>);
static_assert(is_same_v<duration<int, ratio<2, 4>>::period, ratio<1, 2>>);

// Construction constraints: no implicit conversion from a count, no truncation without duration_cast
static_assert(!is_convertible_v<int, seconds> && is_constructible_v<seconds, int> && !is_constructible_v<seconds, double>);
static_assert(is_convertible_v<seconds, milliseconds> && !is_constructible_v<seconds, milliseconds>);
static_assert(is_constructible_v<duration<double>, milliseconds> && !is_constructible_v<seconds, duration<double>>);
static_assert(!is_constructible_v<duration<int, atto>, duration<int, exa>>); // the factor is not representable
struct explicit_ticks {
    explicit operator int() const;
};
static_assert(!is_constructible_v<duration<int>, duration<explicit_ticks>>);
static_assert(seconds::zero().count() == 0 && seconds::max().count() == numeric_limits<seconds::rep>::max());

// Arithmetic
static_assert(1s + 500ms == 1500ms && 1s - 1500ms == -500ms);
static_assert((2s * 3).count() == 6 && (3 * 2s).count() == 6 && (7s / 2).count() == 3 && 7s / 2s == 3);
static_assert((7s % 4).count() == 3 && 7s % 4s == 3s);
static_assert(-(2s) == seconds(-2) && +(2s) == 2s);
static_assert(1min > 59s && 1min >= 60s && 59s < 1min && 60s <= 1min && 1min != 61s);
static_assert((1s <=> 1000ms) == 0 && (1s <=> 1001ms) < 0);
template <typename A, typename B>
concept dividable = requires(A a, B b) { a / b; };
template <typename A, typename B>
concept multipliable = requires(A a, B b) { a * b; };
static_assert(dividable<seconds, int> && !dividable<int, seconds> && !multipliable<seconds, seconds>);

consteval bool compound() {
    seconds s(10);
    ++s;
    s++;
    --s;
    s--;
    bool ok = s == 10s;
    const seconds before = s++;
    const seconds after = s--;
    ok = ok && before == 10s && after == 11s;
    s += 5s;
    s -= 3s;
    s *= 4;
    s /= 3;
    ok = ok && s == 16s;
    s %= 7;
    ok = ok && s == 2s;
    s = 17s;
    s %= 5s;
    return ok && s == 2s;
}
static_assert(compound());

// Conversions and rounding
static_assert(duration_cast<seconds>(1999ms) == 1s && duration_cast<seconds>(-1999ms) == -1s);
static_assert(duration_cast<duration<int, ratio<1, 3>>>(duration<int, ratio<1, 2>>(3)).count() == 4);
static_assert(floor<seconds>(-1500ms) == -2s && ceil<seconds>(-1500ms) == -1s);
static_assert(floor<seconds>(1500ms) == 1s && ceil<seconds>(1500ms) == 2s && ceil<seconds>(2000ms) == 2s);
static_assert(round<seconds>(1500ms) == 2s && round<seconds>(2500ms) == 2s && round<seconds>(-1500ms) == -2s &&
              round<seconds>(-2500ms) == -2s && round<seconds>(1499ms) == 1s && round<seconds>(1501ms) == 2s);
static_assert(abs(-3s) == 3s && abs(3s) == 3s);
// The conversion is computed in a type wider than the representations
static_assert(duration_cast<duration<int32_t, milli>>(duration<int16_t>(30000)).count() == 30000000);

// A count beyond the destination gives its nearest representable value
using tiny = duration<signed char>;
static_assert(floor<tiny>(300s) == tiny(127) && ceil<tiny>(-300s) == tiny(-128) && round<tiny>(300s) == tiny(127));
static_assert(ceil<tiny>(300s) == tiny(127) && floor<tiny>(-300s) == tiny(-128) && round<tiny>(-300s) == tiny(-128));
static_assert(round<tiny>(127500ms) == tiny(127) && round<tiny>(-128500ms) == tiny(-128) && round<tiny>(126500ms) == tiny(126));
static_assert(ceil<tiny>(127500ms) == tiny(127) && floor<tiny>(-128500ms) == tiny(-128));
static_assert(floor<tiny>(duration<double>(1e30)) == tiny(127) && ceil<tiny>(duration<double>(-1e30)) == tiny(-128));
static_assert(floor<duration<unsigned char>>(-1500ms).count() == 0 && floor<duration<unsigned char>>(300s).count() == 255);

// A floating destination: the adjacent value, not one tick away
using float_seconds = duration<float>;
static_assert(floor<float_seconds>(duration<double>(1.0 - 0x1p-26)).count() == 1.0F - 0x1p-24F);
static_assert(ceil<float_seconds>(duration<double>(1.0 + 0x1p-26)).count() == 1.0F + 0x1p-23F);
static_assert(floor<float_seconds>(duration<double>(-1.0 - 0x1p-26)).count() == -1.0F - 0x1p-23F);
static_assert(ceil<float_seconds>(duration<double>(-1.0 + 0x1p-26)).count() == -1.0F + 0x1p-24F);
static_assert(ceil<float_seconds>(duration<double>(1e-60)).count() == __FLT_DENORM_MIN__);
static_assert(floor<float_seconds>(duration<double>(-1e-60)).count() == -__FLT_DENORM_MIN__);

// A scalar operand reaches the operator of the representation with its own type
struct scalar {
    constexpr operator int() const { return 2; }
};
constexpr int operator*(int, const scalar &) { return 15; }
constexpr int operator/(int, const scalar &) { return 16; }
constexpr int operator%(int, const scalar &) { return 17; }
static_assert((duration<int>(5) * scalar{}).count() == 15 && (scalar{} * duration<int>(5)).count() == 15);
static_assert((duration<int>(5) / scalar{}).count() == 16 && (duration<int>(5) % scalar{}).count() == 17);

// time_point
struct test_clock {
    using rep = long;
    using period = milli;
    using duration = chrono::duration<rep, period>;
    using time_point = chrono::time_point<test_clock>;
    static constexpr bool is_steady = false;
    static time_point now() { return time_point(); }
};
static_assert(is_clock_v<test_clock> && !is_clock_v<int> && is_clock<test_clock>::value);
using seconds_point = time_point<test_clock, seconds>;
static_assert(seconds_point().time_since_epoch() == 0s);
static_assert(!is_convertible_v<seconds, seconds_point> && is_convertible_v<seconds_point, test_clock::time_point>);
static_assert((seconds_point(2s) + 500ms).time_since_epoch() == 2500ms);
static_assert((500ms + seconds_point(2s)).time_since_epoch() == 2500ms);
static_assert((seconds_point(2s) - 500ms).time_since_epoch() == 1500ms);
static_assert(seconds_point(5s) - seconds_point(2s) == 3s);
static_assert(seconds_point(1s) < seconds_point(2s) && seconds_point(2s) > seconds_point(1s) &&
              seconds_point(1s) <= seconds_point(1s) && seconds_point(1s) >= seconds_point(1s) &&
              seconds_point(1s) == test_clock::time_point(1000ms) && (seconds_point(1s) <=> seconds_point(2s)) < 0);
static_assert(is_same_v<common_type_t<seconds_point, test_clock::time_point>::duration, common_type_t<seconds, milliseconds>>);
static_assert(time_point_cast<seconds>(test_clock::time_point(1500ms)) == seconds_point(1s));
static_assert(floor<seconds>(test_clock::time_point(-1500ms)) == seconds_point(-2s));
static_assert(ceil<seconds>(test_clock::time_point(1500ms)) == seconds_point(2s));
static_assert(round<seconds>(seconds::max()) == seconds::max() && round<seconds>(seconds::min()) == seconds::min());
// The ends of the source, and a finer destination which cannot hold the value
static_assert(round<seconds>(milliseconds::max()).count() == milliseconds::max().count() / 1000 + 1);
static_assert(round<seconds>(milliseconds::min()).count() == milliseconds::min().count() / 1000 - 1);
static_assert(floor<nanoseconds>(seconds(10000000000LL)) == nanoseconds::max() &&
              ceil<nanoseconds>(seconds(10000000000LL)) == nanoseconds::max() &&
              round<nanoseconds>(seconds(10000000000LL)) == nanoseconds::max());
static_assert(floor<nanoseconds>(seconds(-10000000000LL)) == nanoseconds::min() &&
              ceil<nanoseconds>(seconds(-10000000000LL)) == nanoseconds::min() &&
              round<nanoseconds>(seconds(-10000000000LL)) == nanoseconds::min());
static_assert(round<seconds>(test_clock::time_point(2500ms)) == seconds_point(2s));
static_assert(seconds_point::min().time_since_epoch() == seconds::min() &&
              seconds_point::max().time_since_epoch() == seconds::max());
consteval bool move_point() {
    seconds_point p(5s);
    ++p;
    p++;
    --p;
    p--;
    const seconds_point before = p++;
    const seconds_point after = p--;
    const bool ok = before == seconds_point(5s) && after == seconds_point(6s);
    p += 10s;
    p -= 3s;
    return ok && p == seconds_point(12s);
}
static_assert(move_point());

// Literals
static_assert(is_same_v<decltype(1h), hours> && is_same_v<decltype(1min), minutes> && is_same_v<decltype(1s), seconds>);
static_assert(is_same_v<decltype(1ms), milliseconds> && is_same_v<decltype(1us), microseconds> &&
              is_same_v<decltype(1ns), nanoseconds>);
static_assert(0x10ms == 16ms && 0b101ms == 5ms && 010ms == 8ms && 1'000ms == 1s && 0s == 0ms);
static_assert(1.5h == 90min && 1.5min == 90s && 1.5s == 1500ms && 1.5ms == 1500us && 1.5us == 1500ns);
static_assert(2.0ns == 2ns && is_same_v<decltype(1.0s), duration<long double>>);

const auto steady_clock_scenario = bdd::scenario("std::chrono::steady_clock", "[libstd][chrono]", [] {
    static_assert(steady_clock::is_steady && is_clock_v<steady_clock>);
    static_assert(is_same_v<steady_clock::period, ratio<1, ETLSTD_CLOCK_FREQUENCY>>);
    bdd::given("a platform tick count close to its wrap around", [&] {
        mock_clock::now = 0xfffffff0u;
        const auto before = steady_clock::now();
        mock_clock::now = 0x10u;
        const auto after = steady_clock::now();
        bdd::then("the clock goes on forward", [&] {
            bdd::require(after > before);
            bdd::require(after - before == steady_clock::duration(0x20));
        });
    });
});
