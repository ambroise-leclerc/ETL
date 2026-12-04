/// @file test/libstd/string.cpp
/// @data 28/09/2016 22:23:53
/// @author Ambroise Leclerc
/// @brief BDD tests for <string>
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

#define __Mock_Mock__
#include <string>

using namespace std;

const auto std_string_subset_owns_null_terminated_storage_scenario =
    bdd::scenario("std::string subset owns null-terminated storage", "[libstd][string]", [] {
        string text("ETL");

        bdd::require(text.size() == 3);
        bdd::require(text.length() == 3);
        bdd::require_false(text.empty());
        bdd::require(text.front() == 'E');
        bdd::require(text.back() == 'L');
        bdd::require(text[1] == 'T');
        bdd::require(text.c_str()[3] == '\0');
        bdd::require(text.view() == "ETL"sv);
    });

const auto std_string_subset_supports_embedded_friendly_growth_scenario =
    bdd::scenario("std::string subset supports embedded-friendly growth", "[libstd][string]", [] {
        string text("ET");

        text.reserve(8);
        bdd::require(text.capacity() >= 8);
        bdd::require(text.view() == "ET"sv);

        text += 'L';
        text.append(" std");
        text.push_back('!');
        bdd::require(text.view() == "ETL std!"sv);

        text.append(text.data(), 3);
        bdd::require(text.view() == "ETL std!ETL"sv);

        text.resize(3);
        bdd::require(text.view() == "ETL"sv);
        bdd::require(text.c_str()[3] == '\0');

        text.resize(5, '?');
        bdd::require(text.view() == "ETL??"sv);

        text.clear();
        bdd::require(text.empty());
        bdd::require(text.size() == 0);
        bdd::require(text.c_str()[0] == '\0');
    });

const auto std_string_subset_handles_self_assign_when_count_exceeds_capacity_scenario =
    bdd::scenario("std::string subset handles self-assign when count exceeds capacity", "[libstd][string]", [] {
        string text("AB");
        text.append("CD");
        text.resize(2);
        bdd::require(text.capacity() == 4);

        text.assign(text.data(), 5);
        bdd::require(text.size() == 5);
        bdd::require(text[0] == 'A');
        bdd::require(text[1] == 'B');
        bdd::require(text[2] == '\0');
        bdd::require(text[3] == 'D');
        bdd::require(text[4] == '\0');

        string tail("hi");
        tail.reserve(6);
        tail.resize(6, 'Z');
        tail.resize(2);
        bdd::require(tail.capacity() == 6);

        tail.assign(tail.data() + 3, 7);
        bdd::require(tail.size() == 7);
        bdd::require(tail[0] == 'Z');
        bdd::require(tail[1] == 'Z');
        bdd::require(tail[2] == 'Z');
        bdd::require(tail[3] == '\0');
    });

const auto std_string_subset_handles_self_append_overlap_without_corrupting_data_scenario =
    bdd::scenario("std::string subset handles self-append overlap without corrupting data", "[libstd][string]", [] {
        string text("ABCDEFGH");
        text.reserve(13);
        bdd::require(text.capacity() >= 13);

        text.append(text.data() + 4, 5);

        bdd::require(text.size() == 13);
        bdd::require(text[8] == 'E');
        bdd::require(text[9] == 'F');
        bdd::require(text[10] == 'G');
        bdd::require(text[11] == 'H');
        bdd::require(text[12] == '\0');
    });

const auto std_string_subset_interoperates_with_string_view_and_move_semantics_scenario =
    bdd::scenario("std::string subset interoperates with string_view and move semantics", "[libstd][string]", [] {
        string source("embedded");
        string copy(source);
        string_view prefix("embed");

        bdd::require(copy == source);
        bdd::require(copy.starts_with(prefix));

        char buffer[5] = {};
        bdd::require(copy.copy(buffer, 4) == 4);
        bdd::require(string_view(buffer, 4) == "embe"sv);

        string tail = copy.substr(3, 5);
        bdd::require(tail.view() == "edded"sv);

        string moved(std::move(copy));
        bdd::require(moved.view() == "embedded"sv);
        // NOLINTNEXTLINE(bugprone-use-after-move): the moved-from state is checked
        bdd::require(copy.empty());
    });
