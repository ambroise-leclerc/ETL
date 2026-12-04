/// @file test/libstd/random.cpp
/// @data 01/07/2026 08:00:53
/// @author Ambroise Leclerc
/// @brief Tests for <random>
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

#include <random>

using namespace std;

const auto xorshift32_engine_scenario = bdd::scenario("xorshift32_engine", [] {
    bdd::given("two engines seeded identically", [&] {
        xorshift32_engine gen1(42u);
        xorshift32_engine gen2(42u);

        bdd::then("they produce the same sequence", [&] {
            for (int i = 0; i < 100; ++i) {
                bdd::require(gen1() == gen2());
            }
        });
    });

    bdd::given("two engines seeded differently", [&] {
        xorshift32_engine gen1(1u);
        xorshift32_engine gen2(2u);

        bdd::then("their sequences differ", [&] {
            bool anyDifferent = false;
            for (int i = 0; i < 10; ++i) {
                if (gen1() != gen2())
                    anyDifferent = true;
            }
            bdd::require(anyDifferent);
        });
    });

    bdd::given("a re-seeded engine", [&] {
        xorshift32_engine gen(7u);
        auto first = gen();
        gen.seed(7u);

        bdd::then("it replays from the start", [&] { bdd::require(gen() == first); });
    });
});

const auto uniform_int_distribution_stays_within_bounds_scenario =
    bdd::scenario("uniform_int_distribution stays within bounds", [] {
        bdd::given("a distribution over [10, 20]", [&] {
            xorshift32_engine gen(1234u);
            uniform_int_distribution<int> dist(10, 20);

            bdd::then("every draw lies within [a, b]", [&] {
                for (int i = 0; i < 10000; ++i) {
                    auto v = dist(gen);
                    bdd::require(v >= 10);
                    bdd::require(v <= 20);
                }
            });
        });

        bdd::given("a single-value distribution [5, 5]", [&] {
            xorshift32_engine gen(99u);
            uniform_int_distribution<uint8_t> dist(5, 5);

            bdd::then("every draw equals 5", [&] {
                for (int i = 0; i < 100; ++i) {
                    bdd::require(dist(gen) == 5);
                }
            });
        });

        bdd::given("a distribution over the full range of uint8_t", [&] {
            xorshift32_engine gen(555u);
            uniform_int_distribution<uint8_t> dist(0, 255);

            bdd::then("draws stay within range and both halves get hit", [&] {
                bool low = false, high = false;
                for (int i = 0; i < 1000; ++i) {
                    auto v = dist(gen);
                    if (v < 128)
                        low = true;
                    else
                        high = true;
                }
                bdd::require(low);
                bdd::require(high);
            });
        });

        bdd::given("a distribution over a negative-to-positive range [-10, 10]", [&] {
            xorshift32_engine gen(4242u);
            uniform_int_distribution<int> dist(-10, 10);

            bdd::then("every draw lies within [a, b] and both signs get hit", [&] {
                bool sawNegative = false, sawPositive = false;
                for (int i = 0; i < 10000; ++i) {
                    auto v = dist(gen);
                    bdd::require(v >= -10);
                    bdd::require(v <= 10);
                    if (v < 0)
                        sawNegative = true;
                    else if (v > 0)
                        sawPositive = true;
                }
                bdd::require(sawNegative);
                bdd::require(sawPositive);
            });
        });

        bdd::given("two distributions drawing from identically seeded generators", [&] {
            xorshift32_engine gen1(2026u);
            xorshift32_engine gen2(2026u);
            uniform_int_distribution<int> dist1(0, 1000);
            uniform_int_distribution<int> dist2(0, 1000);

            bdd::then("the drawn sequences are identical (determinism)", [&] {
                for (int i = 0; i < 50; ++i) {
                    bdd::require(dist1(gen1) == dist2(gen2));
                }
            });
        });
    });
