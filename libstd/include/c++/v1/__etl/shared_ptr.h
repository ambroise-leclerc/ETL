/// @file __etl/shared_ptr.h
/// @brief A subset of shared_ptr, a hosted facility whose completion is separate work.
//
// Copyright (c) 2014, Ambroise Leclerc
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

#pragma once

#include "../cstddef"
#include "../type_traits"
#include "../utility"

namespace std {
namespace __etl {
class refCounter {
    long count;

public:
    refCounter() : count(1) {}
    virtual ~refCounter() = default;

    void inc() { ++count; }
    void dec() { --count; }
    long use_count() const { return count; }
};

template <typename T> struct refCountAndPointer : refCounter {
    T *pointee;
    explicit refCountAndPointer(T *p) : pointee(p) {}
    ~refCountAndPointer() override { delete pointee; }
};

template <typename T> struct refCountAndObject : refCounter {
    T object;
    template <typename... Args> refCountAndObject(Args &&...args) : object(forward<Args>(args)...) {}
};
} // namespace __etl

template <typename T> class shared_ptr {
public:
    using element_type = remove_extent_t<T>;

    constexpr shared_ptr() : pointee(nullptr), counter(nullptr) {}
    constexpr shared_ptr(nullptr_t) : pointee(nullptr), counter(nullptr) {}
    explicit shared_ptr(T *p) : pointee(nullptr), counter(nullptr) { createCounter(p); }
    template <typename U> shared_ptr(const shared_ptr<U> &ptr) : counter(ptr.counter), pointee(ptr.pointee) {
        if (counter)
            counter->inc();
    }
    shared_ptr(const shared_ptr &ptr) : counter(ptr.counter), pointee(ptr.pointee) {
        if (counter)
            counter->inc();
    }

    // Aliasing constructor: shares ownership with ptr but points at p (e.g. a sub-object of *ptr).
    template <typename U> shared_ptr(const shared_ptr<U> &ptr, T *p) : pointee(p), counter(ptr.counter) {
        if (counter)
            counter->inc();
    }

    ~shared_ptr() { release(); }

    void reset() { release(); }
    void reset(T *p) {
        release();
        createCounter(p);
    }

    shared_ptr &operator=(const shared_ptr &rhs) {
        shared_ptr(rhs).swap(*this);
        return *this;
    }

    void swap(shared_ptr &lhs) {
        std::swap(pointee, lhs.pointee);
        std::swap(counter, lhs.counter);
    }

    operator bool() const { return pointee != nullptr; }
    bool unique() const { return 1 == use_count(); }
    long use_count() const { return counter ? counter->use_count() : 0; }
    T &operator*() const { return *pointee; }
    T *operator->() const { return pointee; }
    T *get(void) const { return pointee; }

private:
    void createCounter(T *p) {
        if (p == nullptr) {
            pointee = nullptr;
            counter = nullptr;
            return;
        }
        auto tmp = new __etl::refCountAndPointer<T>(p);
        pointee = tmp->pointee;
        counter = tmp;
    }

    void release() {
        if (counter) {
            counter->dec();
            if (0 == counter->use_count()) {
                delete counter;
            }
            counter = nullptr;
        }
        pointee = nullptr;
    }

private:
    template <typename U> friend class shared_ptr;
    template <typename T1, typename... Args> friend shared_ptr<T1> make_shared(Args &&...args);
    T *pointee;
    __etl::refCounter *counter;
};

template <typename T, typename U> bool operator==(const shared_ptr<T> &l, const shared_ptr<U> &r) {
    return (l.get() == r.get());
}
template <typename T, typename U> bool operator!=(const shared_ptr<T> &l, const shared_ptr<U> &r) {
    return (l.get() != r.get());
}
template <typename T, typename U> bool operator<=(const shared_ptr<T> &l, const shared_ptr<U> &r) {
    return (l.get() <= r.get());
}
template <typename T, typename U> bool operator<(const shared_ptr<T> &l, const shared_ptr<U> &r) { return (l.get() < r.get()); }
template <typename T, typename U> bool operator>=(const shared_ptr<T> &l, const shared_ptr<U> &r) {
    return (l.get() >= r.get());
}
template <typename T, typename U> bool operator>(const shared_ptr<T> &l, const shared_ptr<U> &r) { return (l.get() > r.get()); }
template <typename T, typename U> shared_ptr<T> static_pointer_cast(const shared_ptr<U> &ptr) {
    return shared_ptr<T>(ptr, static_cast<typename shared_ptr<T>::element_type *>(ptr.get()));
}

template <typename T, typename... Args> shared_ptr<T> make_shared(Args &&...args) {
    shared_ptr<T> ptr;
    auto tmp = new __etl::refCountAndObject<T>(forward<Args>(args)...);
    ptr.pointee = &tmp->object;
    ptr.counter = tmp;

    return ptr;
}

} // namespace std
