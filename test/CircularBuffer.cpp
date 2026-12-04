#include "libstd_harness/bdd.h"

#include <new> // placement new, which <memory> uses without including <new>

#include <array>
#include <etl/CircularBuffer.h>
#include <memory>
#include <queue>
#include <utility>

using namespace std;

const auto circularbuffer_for_fifo_of_bytes_scenario = bdd::scenario("CircularBuffer for fifo of bytes", [] {
    using fifo = queue<uint8_t, etl::CircularBuffer<uint8_t, 32>>;

    fifo etlQueue;
    bdd::require(etlQueue.size() == 0);
    bdd::require(etlQueue.empty());
    etlQueue.push(30);
    bdd::require(etlQueue.size() == 1);
    bdd::require(etlQueue.front() == 30);
    bdd::require(etlQueue.back() == 30);
    bdd::require(etlQueue.size() == 1);
    etlQueue.pop();
    bdd::require(etlQueue.size() == 0);
    bdd::require(etlQueue.empty());

    etlQueue.push(30);
    etlQueue.push(20);
    etlQueue.push(10);
    bdd::require(etlQueue.size() == 3);
    bdd::require(!etlQueue.empty());
    bdd::require(etlQueue.front() == 30);
    bdd::require(etlQueue.back() == 10);
    etlQueue.pop();
    bdd::require(etlQueue.front() == 20);
    bdd::require(etlQueue.back() == 10);
    bdd::require(etlQueue.size() == 2);

    fifo etlQueue2;
    etlQueue2.push(18);
    bdd::require(etlQueue2.front() == 18);
    etlQueue.swap(etlQueue2);
    bdd::require(etlQueue.front() == 18);
    bdd::require(etlQueue.size() == 1);
    bdd::require(etlQueue2.front() == 20);
    bdd::require(etlQueue2.back() == 10);
    bdd::require(etlQueue.front() == 18);
    bdd::require(etlQueue.back() == 18);
    bdd::require(etlQueue.size() == 1);

    etlQueue.emplace(10);
    bdd::require(etlQueue.size() == 2);
    bdd::require(etlQueue.back() == 10);
});

class Element {
    uint8_t id;

public:
    Element(uint8_t id) : id(id) {
        ++nbCreated;
        ++nbActive;
    }
    ~Element() { --nbActive; }
    auto getId() { return id; }

    static uint8_t nbCreated, nbActive;
};

uint8_t Element::nbCreated = 0;
uint8_t Element::nbActive = 0;

const auto circularbuffer_holding_unique_ptrs_scenario = bdd::scenario("CircularBuffer holding unique_ptrs", [] {
    using Buffer = etl::CircularBuffer<unique_ptr<Element>, 8>;
    Buffer buffer;
    for (uint8_t i = 0; i < 9; ++i)
        buffer.push_back(make_unique<Element>(i));
    bdd::require(Element::nbCreated == 9);
    bdd::require(Element::nbActive == 8);
    bdd::require(buffer.front()->getId() == 1);
    bdd::require(buffer.back()->getId() == 8);

    auto sum = 1 + 2 + 3 + 4 + 5 + 6 + 7 + 8;
    for (uint8_t i = 0; i < 10; i++) {
        auto a = move(buffer.pop_front());
        if (a)
            sum -= a->getId();
    }
    bdd::require(sum == 0);
    bdd::require(Element::nbActive == 0);
    bdd::require(buffer.empty());

    array<unique_ptr<Element>, 15> source;
    for (uint8_t i = 0; i < 15; i++)
        source[i] = make_unique<Element>(100 + i);

    bdd::require(Element::nbCreated == 24);
    bdd::require(Element::nbActive == 15);

    queue<unique_ptr<Element>, Buffer> fifo;
    for (auto &&elem : source)
        fifo.push(move(elem));
});

const auto circularbuffer_overhead_scenario = bdd::scenario("CircularBuffer overhead", [] {
    bdd::require(sizeof(etl::CircularBuffer<uint8_t, 1>) == 1 + 2);
    bdd::require(sizeof(etl::CircularBuffer<uint8_t, 100>) == 100 + 2);
    bdd::require(sizeof(etl::CircularBuffer<uint8_t, 1000>) == 1000 + 4);
    bdd::require(sizeof(etl::CircularBuffer<uint8_t, 10000>) == 10000 + 4);
    bdd::require(sizeof(etl::CircularBuffer<uint8_t, 100000>) == 100000 + 8);
});