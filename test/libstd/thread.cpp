/// @file test/libstd/thread.cpp
/// @date 01/07/2026
/// @author Ambroise Leclerc
/// @brief Tests for <thread>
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
#include "../libstd_harness/bdd.h"

#include <thread>

#include "clock_fixture.h"

using namespace std;
using namespace std::chrono;
using namespace std::chrono_literals;

// One tick per microsecond (ETLSTD_CLOCK_FREQUENCY, CMakeLists.txt)
static unsigned long long ticks_of(auto duration) {
    mock_clock::reset();
    this_thread::sleep_for(duration);
    return mock_clock::slept;
}

const auto sleep_for_scenario = bdd::scenario("std::this_thread::sleep_for", "[libstd][thread]", [] {
    bdd::then("it sleeps the duration, rounded up to whole ticks", [&] {
        bdd::require(ticks_of(3us) == 3);
        bdd::require(ticks_of(2ms) == 2000);
        bdd::require(ticks_of(1ns) == 1);
        bdd::require(ticks_of(1001ns) == 2);
        bdd::require(ticks_of(duration<int, ratio<1, 3>>(1)) == 333334);
        const auto lvalue = 5ms;
        bdd::require(ticks_of(lvalue) == 5000);
    });
    bdd::then("non-positive durations return at once", [&] {
        bdd::require(ticks_of(0s) == 0);
        bdd::require(ticks_of(-1s) == 0);
        bdd::require(ticks_of(seconds::min()) == 0);
        bdd::require(ticks_of(duration<double>(-1.0)) == 0);
        bdd::require(ticks_of(duration<double>(__builtin_nan(""))) == 0);
        bdd::require(mock_clock::sleeps == 0);
    });
    bdd::then("floating durations are never shortened", [&] {
        const auto slept = ticks_of(duration<double, micro>(2.5));
        bdd::require(slept >= 3 && slept <= 4);
        bdd::require(ticks_of(duration<double>(5000.0)) >= 5000000000ULL);
    });
    bdd::then("long sleeps are cut into pieces the hook can take", [&] {
        bdd::require(ticks_of(hours(2)) == 7200000000ULL);
        bdd::require(mock_clock::sleeps == 2);
    });
});
