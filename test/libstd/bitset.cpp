/// @file test/libstd/bitset.cpp
/// @data 29/08/2017 08:00:53
/// @author Ambroise Leclerc
/// @brief Tests for <bitset>
//
// Copyright (c) 2017, Ambroise Leclerc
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

#define __Mock_Mock__
#include <bitset>

using namespace std;

const auto bitset_scenario = bdd::scenario("bitset", "[libstd][bitset]", [] {
    bitset<17> bits0;
    bdd::require(bits0.size() == 17);
    bdd::require(sizeof(bits0) == 3); // 17 bits should not take more than 3 bytes
    bdd::require(bits0.to_ulong() == 0b0);

    bits0.set(1);
    bdd::require(bits0.to_ulong() == 0b10);
    bits0.set(3);
    bdd::require(bits0.to_ulong() == 0b1010);
    bits0.set(8);
    bdd::require(bits0.to_ulong() == 0b100001010);
    bits0.set(16);
    bdd::require(bits0.to_ulong() == 0b10000000100001010);
    bits0.set(8, false);
    bdd::require(bits0.to_ulong() == 0b10000000000001010);
    bits0.reset(3);
    bdd::require(bits0.to_ulong() == 0b10000000000000010);
    bits0.set(0).reset(1);
    bdd::require(bits0.to_ulong() == 0b10000000000000001);
    bits0.set(2).set(13);
    bdd::require(bits0.test(2));
    bdd::require(bits0.test(13));

    bitset<23> bits1(0b00001111000011111111111);
    bdd::require(bits1.size() == 23);
    bdd::require(sizeof(bits1) == 3); // 23 bits should not take more than 3 bytes
    bdd::require(bits1.count() == 15);
    bdd::require(bits1.to_ulong() == 0b00001111000011111111111);
    bits1.set(22);
    bdd::require(bits1.to_ulong() == 0b10001111000011111111111);
    bdd::require(bits1.count() == 16);
    bits1.reset().set(0).set(22);
    bdd::require(bits1.to_ulong() == 0b10000000000000000000001);
    bdd::require(bits1.count() == 2);
    bits1.set().reset(21).set(1, false);
    bdd::require(bits1.to_ulong() == 0b10111111111111111111101);
    bdd::require(bits1.count() == 21);
    bits1.flip().flip(22).flip(0);
    bdd::require(bits1.to_ulong() == 0b11000000000000000000011);
    bdd::require(bits1.count() == 4);
    bits1.flip(3).flip(19);
    bdd::require(bits1[3]);
    bdd::require(bits1[19]);
    bdd::require(!bits1[12]);
    bits1[4] = true;
    bits1[18] = true;
    bits1[1] = false;
    bits1[21] = false;
    bdd::require(bits1.to_ulong() == 0b10011000000000000011001);
    bdd::require(~bits1[2]);
    bdd::require(~bits1[20]);
    bits1[2].flip();
    bits1[20].flip();
    bdd::require(bits1.to_ulong() == 0b10111000000000000011101);
    bdd::require(!bits1.all());
    bits1.set();
    bdd::require(bits1.all());

    bdd::when("bitset is one bit sized", [&] {
        bitset<1> bits;
        bits.set();
        bdd::require(bits.all());
        bdd::require(!bits.none());
        bdd::require(bits.any());

        bits[0].flip();
        bdd::require(!bits.all());

        bits.reset();
        bdd::require(!bits.all());
        bdd::require(bits.none());
        bdd::require(!bits.any());

        bits[0].flip();
        bdd::require(bits.any());
    });

    bdd::when("bitset is 8 bits sized", [&] {
        bitset<8> bits;
        bits.set();
        bdd::require(bits.all());
        bdd::require(!bits.none());
        bdd::require(bits.any());

        bits[0].flip();
        bdd::require(!bits.all());

        bits.reset();
        bdd::require(!bits.all());
        bdd::require(bits.none());
        bdd::require(!bits.any());

        bits[0].flip();
        bdd::require(bits.any());
    });

    bdd::when("bitset is 27 bits sized", [&] {
        bitset<27> bits;
        bits.set();
        bdd::require(bits.all());
        bdd::require(!bits.none());
        bdd::require(bits.any());
        bdd::require(bits.count() == 27);

        bits[0].flip();
        bdd::require(!bits.all());
        bdd::require(bits.count() == 26);

        bits.reset();
        bdd::require(!bits.all());
        bdd::require(bits.none());
        bdd::require(!bits.any());
        bdd::require(bits.count() == 0);

        bits[0].flip();
        bdd::require(bits.any());
    });

    bdd::when("constructing from a string", [&] {
        const bitset<8> bits("1010");
        bdd::require(bits.to_ulong() == 10);
        // Only the first N characters of the selected range are used
        bdd::require(bitset<4>(string("xx110011"), 2).to_ulong() == 0b1100);
        bdd::require(bitset<4>("abab", 3, 'a', 'b').to_ulong() == 0b010);
        bdd::require_throws<invalid_argument>([] { bitset<4> invalid("012"); });
        bdd::require_throws<invalid_argument>([] { bitset<2> invalid("112"); });
        bdd::require_throws<out_of_range>([] { bitset<4> invalid(string("01"), 3); });
        bdd::require(bits.to_string() == "00001010");
        bdd::require(bits.to_string('.', '#') == "....#.#.");
    });

    bdd::when("a position is out of range", [&] {
        bitset<17> bits;
        bdd::require_throws<out_of_range>([&] { bits.set(17); });
        bdd::require_throws<out_of_range>([&] { bits.reset(17); });
        bdd::require_throws<out_of_range>([&] { bits.flip(17); });
        bdd::require_throws<out_of_range>([&] { static_cast<void>(bits.test(17)); });
        bdd::require(bits.none());
    });

    bdd::when("the value does not fit", [&] {
        bitset<80> bits;
        bits.set(40);
#if __SIZEOF_LONG__ == 4
        bdd::require_throws<overflow_error>([&] { static_cast<void>(bits.to_ulong()); });
#endif
        bdd::require(bits.to_ullong() == 1ULL << 40);
        bits.set(64);
        bdd::require_throws<overflow_error>([&] { static_cast<void>(bits.to_ullong()); });
    });
});

constexpr bool bit_operations() {
    bitset<12> a(0b110000111100ULL);
    const bitset<12> b(0b101010101010ULL);
    bool ok = (a & b).to_ulong() == 0b100000101000 && (a | b).to_ulong() == 0b111010111110;
    ok = ok && (a ^ b).to_ulong() == 0b011010010110 && (~a).to_ulong() == 0b001111000011;
    ok = ok && (a << 3).to_ulong() == 0b000111100000 && (a >> 3).to_ulong() == 0b000110000111;
    ok = ok && (a << 12).none() && (a >> 12).none() && (a << static_cast<size_t>(-1)).none() && (a >> static_cast<size_t>(-1)).none();
    a &= b;
    a[0] = a[3];
    a[1] = ~a[0];
    return ok && a.test(0) && !a[1] && a != b && a == a && a.count() == 4;
}
static_assert(bit_operations());
static_assert(bitset<0>().all() && bitset<0>().none() && bitset<0>().count() == 0 && bitset<0>(5).to_ulong() == 0);
static_assert(bitset<80>(~0ULL).count() == 64);

const auto bitset_hash_scenario = bdd::scenario("bitset hash", "[libstd][bitset]", [] {
    const hash<bitset<20>> hasher;
    bdd::require(hasher(bitset<20>(77)) == hasher(bitset<20>(77)));
});
// zero is tested first: with identical symbols, every bit is zero
const auto bitset_identical_symbols_scenario = bdd::scenario("bitset with identical symbols", "[libstd][bitset]", [] {
    bdd::require(bitset<3>("xx", 2, 'x', 'x').none());
    bdd::require(bitset<3>(string("xxx"), 0, 3, 'x', 'x').none());
});

static_assert(bitset<0>().all() && bitset<0>().none());
static_assert(bitset<8>(0xFF).all() && !bitset<8>(0x7F).all() && bitset<17>(0x1FFFF).all() && !bitset<17>(0x1FFFE).all());
static_assert(!bitset<17>(0xFFFF).all() && bitset<17>(0x10000).any() && bitset<17>().none());
