// Instrumented elements, deleters and allocators of the vector and shared ownership suites
#pragma once

#include <memory>
#include <new>
#include <utility>

namespace fixtures {

// Counts down the operations which may fail: the one reaching zero throws. A negative count never fails.
inline int fuse = -1;
struct failure {};
inline void burn() {
    if (fuse == 0)
        throw failure();
    if (fuse > 0)
        --fuse;
}

inline int live = 0;
inline int allocations = 0; // outstanding

// Copy and move may throw: growth must copy it
struct Item {
    int value;
    Item(int v = 0) : value(v) {
        burn();
        ++live;
    }
    Item(const Item &other) : value(other.value) {
        burn();
        ++live;
    }
    // NOLINTNEXTLINE(performance-noexcept-move-constructor,bugprone-exception-escape): failing is the point
    Item(Item &&other) : value(other.value) {
        burn();
        other.value = -1;
        ++live;
    }
    Item &operator=(const Item &other) {
        burn();
        value = other.value;
        return *this;
    }
    // NOLINTNEXTLINE(performance-noexcept-move-constructor,bugprone-exception-escape): failing is the point
    Item &operator=(Item &&other) {
        burn();
        value = std::exchange(other.value, -1);
        return *this;
    }
    ~Item() { --live; }
    friend bool operator==(const Item &a, const Item &b) { return a.value == b.value; }
};

// Propagate gives the three propagate_on_container traits. Memory must go back to an allocator of the same id.
template <typename T, bool Propagate> struct Allocator {
    using value_type = T;
    using propagate_on_container_copy_assignment = std::bool_constant<Propagate>;
    using propagate_on_container_move_assignment = std::bool_constant<Propagate>;
    using propagate_on_container_swap = std::bool_constant<Propagate>;
    using is_always_equal = std::false_type;
    template <typename U> struct rebind {
        using other = Allocator<U, Propagate>;
    };
    int id;
    explicit Allocator(int i = 0) : id(i) {}
    template <typename U> Allocator(const Allocator<U, Propagate> &other) : id(other.id) {}
    T *allocate(std::size_t n) {
        burn();
        auto *raw = static_cast<int *>(::operator new(n * sizeof(T) + 16));
        *raw = id;
        ++allocations;
        return reinterpret_cast<T *>(reinterpret_cast<unsigned char *>(raw) + 16);
    }
    void deallocate(T *p, std::size_t) {
        auto *raw = reinterpret_cast<int *>(reinterpret_cast<unsigned char *>(p) - 16);
        if (*raw != id)
            __builtin_trap();
        --allocations;
        ::operator delete(raw);
    }
    friend bool operator==(const Allocator &a, const Allocator &b) { return a.id == b.id; }
};

// A fancy pointer: not a raw pointer, reached through operator->
template <typename T> struct Fancy {
    T *raw = nullptr;
    Fancy() = default;
    Fancy(std::nullptr_t) {}
    explicit Fancy(T *p) : raw(p) {}
    template <typename U>
        requires std::is_convertible_v<U *, T *>
    Fancy(const Fancy<U> &other) : raw(other.raw) {}
    T *operator->() const { return raw; }
    friend bool operator==(const Fancy &a, const Fancy &b) { return a.raw == b.raw; }
};
template <typename T> struct FancyAllocator {
    using value_type = T;
    using pointer = Fancy<T>;
    FancyAllocator() = default;
    template <typename U> FancyAllocator(const FancyAllocator<U> &) {}
    pointer allocate(std::size_t n) {
        ++allocations;
        return pointer(std::allocator<T>().allocate(n));
    }
    void deallocate(pointer p, std::size_t n) {
        --allocations;
        std::allocator<T>().deallocate(p.raw, n);
    }
    friend bool operator==(const FancyAllocator &, const FancyAllocator &) { return true; }
};

} // namespace fixtures
