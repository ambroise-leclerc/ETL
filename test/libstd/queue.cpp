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
#include <algorithm>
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
        static_cast<void>(fifo.empty());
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

namespace conformance {

// A container with the whole interface that the comparisons, ranges and allocator constructors use
struct Tag {
    using value_type = int;
    void *allocate(std::size_t);
};
struct Box {
    using value_type = int;
    using size_type = std::size_t;
    using reference = int &;
    using const_reference = const int &;
    using allocator_type = Tag;
    int items[8]{};
    size_type count = 0;
    bool tagged = false;

    constexpr Box() = default;
    explicit Box(const Tag &) : tagged(true) {}
    Box(const Box &other, const Tag &) : Box(other) { tagged = true; }
    Box(Box &&other, const Tag &) : Box(other) {
        tagged = true;
        other.count = 0; // moved from
    }
    template <typename It> Box(It first, It last) {
        for (; first != last; ++first)
            push_back(*first);
    }
    template <typename It> Box(It first, It last, const Tag &) : Box(first, last) { tagged = true; }
    bool empty() const { return count == 0; }
    size_type size() const { return count; }
    int &front() { return items[0]; }
    const int &front() const { return items[0]; }
    int &back() { return items[count - 1]; }
    const int &back() const { return items[count - 1]; }
    void push_back(int value) { items[count++] = value; }
    template <typename... Args> int &emplace_back(Args &&...args) { return items[count++] = int(std::forward<Args>(args)...); }
    void pop_front() {
        for (size_type i = 1; i < count; ++i)
            items[i - 1] = items[i];
        --count;
    }
    int *begin() { return items; }
    int *end() { return items + count; }
    friend bool operator==(const Box &x, const Box &y) {
        return std::ranges::equal(x.items, x.items + x.count, y.items, y.items + y.count);
    }
    friend std::strong_ordering operator<=>(const Box &x, const Box &y) {
        return std::lexicographical_compare_three_way(x.items, x.items + x.count, y.items, y.items + y.count);
    }
};

static_assert(std::uses_allocator_v<std::queue<int, Box>, Tag>);
static_assert(!std::is_constructible_v<std::queue<uint8_t, etl::CircularBuffer<uint8_t, 4>>, std::allocator<uint8_t>>);
static_assert(std::is_same_v<decltype(std::queue(Box{})), std::queue<int, Box>>);
static_assert(std::is_same_v<decltype(std::queue(Box{}, Tag{})), std::queue<int, Box>>);

// A static queue over constexpr storage needs no startup code
constinit std::queue<uint8_t, etl::CircularBuffer<uint8_t, 4>> static_fifo;

} // namespace conformance

const auto queue_construction_and_comparison_scenario =
    bdd::scenario("Queue construction, ranges and comparisons", "[libstd][queue]", [] {
        using conformance::Box;
        using Fifo = std::queue<int, Box>;
        const int values[] = {1, 2, 3};

        Fifo a(values, values + 3);
        Fifo b(std::from_range, values);
        bdd::require(a == b && !(a != b) && a <= b && a >= b && (a <=> b) == 0);
        b.push_range(values);
        bdd::require(b.size() == 6 && a < b && b > a);
        bdd::require(b.emplace(7) == 7);
        swap(a, b);
        bdd::require(a.size() == 7 && b.size() == 3 && a.back() == 7);

        Box box;
        box.push_back(5);
        const Fifo copied(box);
        const Fifo moved(Box{});
        bdd::require(copied.front() == 5 && moved.empty());
        const Fifo tagged(copied, conformance::Tag{});
        bdd::require(tagged == copied);
    });

// [queue.cons.alloc]: each constructor gives the allocator to the container
namespace conformance {
struct Exposed : std::queue<int, Box> {
    using std::queue<int, Box>::queue;
    const Box &container() const { return c; }
};
} // namespace conformance

const auto queue_allocator_extended_constructors_scenario =
    bdd::scenario("Queue allocator-extended constructors", "[libstd][queue]", [] {
        using conformance::Box;
        using conformance::Exposed;
        using conformance::Tag;
        const int values[] = {4, 5, 6};
        const Tag tag;
        Box box(values, values + 3);

        bdd::when("from the allocator alone", [&] {
            const Exposed q(tag);
            bdd::require(q.container().tagged && q.empty());
        });
        // The moved-from state is what these two cases check; Box has no move constructor of its own
        // NOLINTBEGIN(performance-move-const-arg,bugprone-use-after-move)
        bdd::when("from a container and the allocator", [&] {
            const Exposed copied(box, tag);
            bdd::require(copied.container().tagged && copied.size() == 3 && box.count == 3);
            const Exposed moved(std::move(box), tag);
            bdd::require(moved.container().tagged && moved.size() == 3 && moved.back() == 6 && box.count == 0);
        });
        bdd::when("from a queue and the allocator", [&] {
            Exposed source(box);
            bdd::require(!source.container().tagged);
            const Exposed copied(source, tag);
            bdd::require(copied.container().tagged && copied.size() == 3 && source.size() == 3);
            const Exposed moved(std::move(source), tag);
            bdd::require(moved.container().tagged && moved.front() == 4 && source.empty());
        });
        // NOLINTEND(performance-move-const-arg,bugprone-use-after-move)
        bdd::when("from iterators or a range, and the allocator", [&] {
            const Exposed iterated(values, values + 3, tag);
            bdd::require(iterated.container().tagged && iterated.size() == 3 && iterated.front() == 4);
            const Exposed ranged(std::from_range, values, tag);
            bdd::require(ranged.container().tagged && ranged.size() == 3 && ranged.back() == 6);
        });
        // A container which takes no allocator has none of these constructors
        using Embedded = std::queue<uint8_t, etl::CircularBuffer<uint8_t, 4>>;
        static_assert(!std::is_constructible_v<Embedded, const Embedded &, std::allocator<uint8_t>>);
        static_assert(!std::is_constructible_v<Embedded, Embedded, std::allocator<uint8_t>>);
        static_assert(!std::uses_allocator_v<Embedded, std::allocator<uint8_t>>);
    });
