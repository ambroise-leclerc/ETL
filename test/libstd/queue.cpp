/// @file test/libstd/queue.cpp
/// @data 20/09/2016 17:40:53
/// @author Ambroise Leclerc and Cécile Gomes
/// @brief BDD tests for <queue>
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
#include <new> // placement new, which <memory> uses without including <new>

#include <cstddef>
#include <etl/CircularBuffer.h>
#include <memory>
#include <queue>

using namespace std;

uint32_t mockStatus;

class SequenceContainerMock {
public:
    using value_type = uint8_t;
    using size_type = std::size_t;
    using reference = value_type &;
    using const_reference = const value_type &;

    SequenceContainerMock() : elemF(8), elemB(2), contSize(0) {}
    SequenceContainerMock(const SequenceContainerMock &) = delete;
    SequenceContainerMock &operator=(const SequenceContainerMock &) = delete;
    SequenceContainerMock(SequenceContainerMock &&other) noexcept
        : elemF(other.elemF), elemB(other.elemB), contSize(other.contSize) {
        mockStatus += MoveConstruct;
    }
    SequenceContainerMock &operator=(SequenceContainerMock &&other) noexcept {
        mockStatus += MoveAssign;
        elemF = other.elemF;
        elemB = other.elemB;
        contSize = other.contSize;
        return *this;
    }

    bool empty() const {
        mockStatus += Empty;
        return false;
    }
    size_type size() const {
        mockStatus += Size;
        return contSize;
    }
    reference front() {
        mockStatus += Front;
        return elemF;
    }
    reference back() {
        mockStatus += Back;
        return elemB;
    }
    void push_back(const_reference elem) {
        mockStatus += PushBack;
        contSize++;
        elemB = elem;
    }
    void pop_front() {
        mockStatus += PopFront;
        contSize--;
    }
    template <typename... Args> void emplace_back(Args &&...args) {
        mockStatus += Emplace;
        new (&elemB) uint8_t(std::forward<Args>(args)...);
    }
    enum method {
        Size = 1,
        Front = 10,
        Back = 100,
        PushBack = 1000,
        PopFront = 10000,
        Empty = 100000,
        Emplace = 1000000,
        MoveConstruct = 10000000,
        MoveAssign = 100000000
    };

protected:
    value_type elemF, elemB;
    size_type contSize;
};

const auto queue_scenario = bdd::scenario("Queue", "[libstd][queue]", [] {
    using Fifo = std::queue<uint8_t, SequenceContainerMock>;
    bdd::given("An empty Fifo", [&] {
        Fifo fifo;
        mockStatus = 0;
        bdd::require(fifo.size() == 0);

        while (fifo.size() < fifo.front())
            fifo.push(2);
        bdd::require(mockStatus == 8100);

        while (fifo.size() > fifo.back())
            fifo.pop();
        bdd::require(mockStatus == 68807);

        // NOLINTNEXTLINE(bugprone-standalone-empty): the call itself is checked
        fifo.empty();
        bdd::require(mockStatus == 168807);

        fifo.emplace(150);
        bdd::require(fifo.back() == 150);
        bdd::require(mockStatus == 1168907);

        Fifo fifo2;
        mockStatus = 0;
        fifo2.swap(fifo);
        bdd::require(mockStatus == SequenceContainerMock::MoveConstruct + 2 * SequenceContainerMock::MoveAssign);
        bdd::require(fifo2.back() == 150);
        bdd::require(fifo.back() == 2);
    });
});

const auto queue_uses_explicit_embedded_storage_scenario = bdd::scenario("Queue uses explicit embedded storage", [] {
    using EmbeddedFifo = std::queue<uint8_t, etl::CircularBuffer<uint8_t, 4>>;

    EmbeddedFifo fifo;
    fifo.push(1);
    fifo.push(2);
    fifo.emplace(3);
    bdd::require(fifo.front() == 1);
    bdd::require(fifo.back() == 3);

    fifo.pop();
    bdd::require(fifo.front() == 2);

    EmbeddedFifo other;
    other.push(9);
    fifo.swap(other);
    bdd::require(fifo.front() == 9);
    bdd::require(fifo.size() == 1);
    bdd::require(other.front() == 2);
    bdd::require(other.back() == 3);
});
