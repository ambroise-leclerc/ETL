/// @file __etl/shared_ptr.h
/// @brief shared_ptr, weak_ptr and the related facilities ([util.sharedptr]).
///
/// Full profile facility: it allocates. The reference counts are updated by the compiler __atomic_* builtins, and
/// on AVR inside the critical section of <atomic> (SREG saved, cli, SREG restored): nothing is lock-free there.
/// A count which would overflow calls std::terminate. atomic<shared_ptr> is not provided.
//
// Embedded Template Library
// Copyright (c) 2014-2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include "../compare"
#include "../cstddef"
#include "../exception"
#include "../new"
#include "../type_traits"
#include "../utility"
#include "allocator.h"
#include "atomic_core.h"
#include "default_delete.h"
#include "functional_operators.h"
#include "functional_reference_wrapper.h"
#include "harden.h"
#include "hash.h"
#include "unique_ptr.h"

namespace std {

class bad_weak_ptr : public exception {
public:
    const char *what() const noexcept override { return "bad_weak_ptr"; }
};

template <typename T> class shared_ptr;
template <typename T> class weak_ptr;
template <typename T> class enable_shared_from_this;

namespace __etl {

[[noreturn]] inline void throw_bad_weak_ptr() {
#if defined(__cpp_exceptions)
    throw bad_weak_ptr();
#else
    std::terminate();
#endif
}
[[noreturn]] inline void throw_bad_array_length() {
#if defined(__cpp_exceptions)
    throw bad_array_new_length();
#else
    std::terminate();
#endif
}

inline constexpr long reference_count_max = __LONG_MAX__;

// Adds one reference, unless the count is zero and only_if_owned; a full count terminates instead of wrapping
inline bool add_reference(long &count, bool only_if_owned) noexcept {
#if defined(__AVR__)
    const uint8_t status = atomic_lock();
    const long old = count;
    const bool add = !(only_if_owned && old == 0);
    if (add && old != reference_count_max)
        count = old + 1;
    atomic_unlock(status);
    if (add && old == reference_count_max)
        std::terminate();
    return add;
#else
    long old = __atomic_load_n(&count, __ATOMIC_RELAXED);
    for (;;) {
        if (only_if_owned && old == 0)
            return false;
        if (old == reference_count_max)
            std::terminate();
        if (__atomic_compare_exchange_n(&count, &old, old + 1, true, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED))
            return true;
    }
#endif
}
// Removes one reference: true for the last one
inline bool remove_reference_count(long &count) noexcept {
#if defined(__AVR__)
    const uint8_t status = atomic_lock();
    const long left = count - 1;
    count = left;
    atomic_unlock(status);
    return left == 0;
#else
    return __atomic_sub_fetch(&count, 1, __ATOMIC_ACQ_REL) == 0;
#endif
}
inline long read_count(const long &count) noexcept {
#if defined(__AVR__)
    const uint8_t status = atomic_lock();
    const long value = count;
    atomic_unlock(status);
    return value;
#else
    return __atomic_load_n(&count, __ATOMIC_RELAXED);
#endif
}

// The identity of a deleter type, without RTTI
template <typename D> inline char deleter_tag = 0;

// weak_ptr instances count as one weak reference each, and the shared_ptr instances as one all together
class control_block {
    long owners_ = 1;
    long observers_ = 1;

    virtual void dispose() noexcept = 0; // destroys the owned object
    virtual void destroy() noexcept = 0; // destroys and deallocates the control block

protected:
    control_block() = default;
    ~control_block() = default; // destroy() destroys the most derived type

public:
    control_block(const control_block &) = delete;
    control_block &operator=(const control_block &) = delete;

    virtual void *deleter(const char *) noexcept { return nullptr; }
    void add_owner() noexcept { static_cast<void>(__etl::add_reference(owners_, false)); }
    bool lock() noexcept { return __etl::add_reference(owners_, true); }
    void add_observer() noexcept { static_cast<void>(__etl::add_reference(observers_, false)); }
    void remove_owner() noexcept {
        if (__etl::remove_reference_count(owners_)) {
            dispose();
            remove_observer();
        }
    }
    void remove_observer() noexcept {
        if (__etl::remove_reference_count(observers_))
            destroy();
    }
    long use_count() const noexcept { return __etl::read_count(owners_); }
};

// Deallocates a control block through its own allocator, which it holds
template <typename Block> void delete_block(Block *block) noexcept {
    using traits = allocator_traits<typename Block::block_allocator>;
    typename Block::block_allocator alloc(block->alloc);
    const typename traits::pointer self = block->self;
    block->~Block();
    traits::deallocate(alloc, self, 1);
}

// A pointer and its deleter
template <typename P, typename D, typename A> class pointer_block final : public control_block {
public:
    using block_allocator = typename allocator_traits<A>::template rebind_alloc<pointer_block>;
    using self_pointer = typename allocator_traits<block_allocator>::pointer;

    P pointee;
    self_pointer self;
    [[no_unique_address]] block_allocator alloc;
    [[no_unique_address]] D del;

    pointer_block(P p, D &d, const block_allocator &a, self_pointer s) : pointee(p), self(s), alloc(a), del(std::move(d)) {}

    void *deleter(const char *tag) noexcept override {
        return tag == __builtin_addressof(deleter_tag<D>)
                   ? const_cast<void *>(static_cast<const volatile void *>(__builtin_addressof(del)))
                   : nullptr;
    }

private:
    void dispose() noexcept override { del(pointee); }
    void destroy() noexcept override { __etl::delete_block(this); }
};

// The deleters of shared_ptr(p), which get_deleter does not expose to the program
template <typename Y, bool Array> struct delete_pointer {
    void operator()(Y *p) const noexcept {
        static_assert(sizeof(Y) > 0, "deletion of a pointer to an incomplete type");
        if constexpr (Array)
            delete[] p;
        else
            delete p;
    }
};

// Releases the block memory, and calls the deleter on the pointer, unless dismissed
template <typename Traits> struct block_memory {
    typename Traits::allocator_type &alloc;
    typename Traits::pointer memory;
    typename Traits::size_type count;
    bool dismissed = false;
    ~block_memory() {
        if (!dismissed)
            Traits::deallocate(alloc, memory, count);
    }
};
template <typename P, typename D> struct delete_unless {
    P pointee;
    D &del;
    bool dismissed = false;
    ~delete_unless() {
        if (!dismissed)
            del(pointee);
    }
};

template <typename P, typename D, typename A> auto allocate_pointer_block(P p, D &d, const A &a) {
    using block = pointer_block<P, D, A>;
    using traits = allocator_traits<typename block::block_allocator>;
    typename block::block_allocator alloc(a);
    block_memory<traits> memory{alloc, traits::allocate(alloc, 1), 1};
    block *result = ::new (static_cast<void *>(std::to_address(memory.memory))) block(p, d, alloc, memory.memory);
    memory.dismissed = true;
    return result;
}
// [util.smartptr.shared.const]: if the control block cannot be built, the deleter is called with the pointer
template <typename P, typename D, typename A> control_block *make_pointer_block(P p, D &d, const A &a) {
    delete_unless<P, D> guard{p, d};
    control_block *block = __etl::allocate_pointer_block(p, d, a);
    guard.dismissed = true;
    return block;
}

// The object built inside the control block (make_shared, allocate_shared and their for_overwrite forms)
template <typename T, typename A, bool Overwrite> class object_block final : public control_block {
public:
    using block_allocator = typename allocator_traits<A>::template rebind_alloc<object_block>;
    using element_allocator = typename allocator_traits<A>::template rebind_alloc<T>;
    using self_pointer = typename allocator_traits<block_allocator>::pointer;

    self_pointer self;
    [[no_unique_address]] block_allocator alloc;
    union {
        T value;
    };

    template <typename... Args> object_block(const block_allocator &a, self_pointer s, Args &&...args) : self(s), alloc(a) {
        if constexpr (Overwrite) {
            ::new (__etl::voidify(value)) T;
        } else {
            element_allocator elements(alloc);
            allocator_traits<element_allocator>::construct(elements, __builtin_addressof(value), std::forward<Args>(args)...);
        }
    }
    ~object_block() {} // value is destroyed by dispose

private:
    void dispose() noexcept override {
        if constexpr (Overwrite) {
            std::destroy_at(__builtin_addressof(value));
        } else {
            element_allocator elements(alloc);
            allocator_traits<element_allocator>::destroy(elements, __builtin_addressof(value));
        }
    }
    void destroy() noexcept override { __etl::delete_block(this); }
};

// The unit of the allocation of an array, aligned for the control block and for the elements which follow it
template <typename Flat, typename A> consteval size_t array_alignment() {
    size_t result = alignof(control_block);
    if (alignof(Flat) > result)
        result = alignof(Flat);
    if (alignof(A) > result)
        result = alignof(A);
    return result;
}
template <typename Flat, typename A> struct alignas(__etl::array_alignment<Flat, A>()) array_unit {
    unsigned char byte;
};

// An array, in the same allocation as its control block. Flat is the element type without any extent.
template <typename Flat, typename A, bool Overwrite> class array_block final : public control_block {
public:
    using element_allocator = typename allocator_traits<A>::template rebind_alloc<Flat>;
    using unit = array_unit<Flat, element_allocator>;
    using unit_allocator = typename allocator_traits<A>::template rebind_alloc<unit>;
    using unit_pointer = typename allocator_traits<unit_allocator>::pointer;
    using unit_count = typename allocator_traits<unit_allocator>::size_type;

    unit_pointer self;
    unit_count units;
    [[no_unique_address]] element_allocator alloc;
    Flat *elements;
    size_t count;
    size_t built = 0;

    array_block(unit_pointer s, unit_count u, const element_allocator &a, Flat *e, size_t n)
        : self(s), units(u), alloc(a), elements(e), count(n) {}

    // Fill: the stride elements of source are copied into each element of the array. Chosen at compile time, so that
    // an overload only requires the construction it performs.
    template <bool Fill> void construct([[maybe_unused]] const Flat *source, [[maybe_unused]] size_t stride) {
        for (; built != count; ++built) {
            if constexpr (Overwrite)
                ::new (__etl::voidify(elements[built])) Flat;
            else if constexpr (Fill)
                allocator_traits<element_allocator>::construct(alloc, elements + built, source[built % stride]);
            else
                allocator_traits<element_allocator>::construct(alloc, elements + built);
        }
    }

private:
    // In reverse order of construction
    void dispose() noexcept override {
        while (built != 0) {
            --built;
            if constexpr (Overwrite)
                std::destroy_at(elements + built);
            else
                allocator_traits<element_allocator>::destroy(alloc, elements + built);
        }
    }
    void destroy() noexcept override {
        using traits = allocator_traits<unit_allocator>;
        unit_allocator memory(alloc);
        const unit_pointer pointer = self;
        const unit_count n = units;
        this->~array_block();
        traits::deallocate(memory, pointer, n);
    }

public:
    // Allocates the block and builds the count elements; a size which cannot be represented is rejected
    template <bool Fill> static array_block *create(const A &a, size_t n, const Flat *source, size_t stride) {
        static_assert(alignof(array_block) <= alignof(unit), "unsupported alignment of the allocator pointer");
        using traits = allocator_traits<unit_allocator>;
        constexpr size_t offset = (sizeof(array_block) + alignof(Flat) - 1) / alignof(Flat) * alignof(Flat);
        if (n > (static_cast<size_t>(-1) - offset - (sizeof(unit) - 1)) / sizeof(Flat))
            __etl::throw_bad_array_length();
        const size_t needed = (offset + n * sizeof(Flat) + sizeof(unit) - 1) / sizeof(unit);
        unit_allocator memory(a);
        if (static_cast<unsigned long long>(needed) > static_cast<unsigned long long>(traits::max_size(memory)))
            __etl::throw_bad_array_length();
        const auto count_of_units = static_cast<unit_count>(needed);
        block_memory<traits> guard{memory, traits::allocate(memory, count_of_units), count_of_units};
        auto *storage = reinterpret_cast<unsigned char *>(std::to_address(guard.memory));
        auto *block = ::new (static_cast<void *>(storage))
            array_block(guard.memory, count_of_units, element_allocator(a), reinterpret_cast<Flat *>(storage + offset), n);
        construction rollback{block};
        block->template construct<Fill>(source, stride);
        rollback.block = nullptr;
        guard.dismissed = true;
        return block;
    }

private:
    // Destroys the elements already built and the block, before the memory is released
    struct construction {
        array_block *block;
        ~construction() {
            if (block != nullptr) {
                block->dispose();
                block->~array_block();
            }
        }
    };
};

// Y* is compatible with T* ([util.smartptr.shared.general])
template <typename Y, typename T> inline constexpr bool compatible_pointer = is_convertible_v<Y *, T *>;
template <typename U, size_t N> inline constexpr bool compatible_pointer<U[N], U[]> = true;
template <typename U, size_t N> inline constexpr bool compatible_pointer<U[N], const U[]> = true;
template <typename U, size_t N> inline constexpr bool compatible_pointer<U[N], volatile U[]> = true;
template <typename U, size_t N> inline constexpr bool compatible_pointer<U[N], const volatile U[]> = true;

// The constraint of shared_ptr<T>(Y*)
template <typename Y, typename T> inline constexpr bool owns_pointer = is_convertible_v<Y *, T *>;
template <typename Y, typename T> inline constexpr bool owns_pointer<Y, T[]> = is_convertible_v<Y (*)[], T (*)[]>;
template <typename Y, typename T, size_t N> inline constexpr bool owns_pointer<Y, T[N]> = is_convertible_v<Y (*)[N], T (*)[N]>;

// The unambiguous and accessible enable_shared_from_this base of an object
template <typename U> const enable_shared_from_this<U> *shared_from_this_base(const enable_shared_from_this<U> *base) {
    return base;
}

struct shared_access;

} // namespace __etl

template <typename T> class shared_ptr {
public:
    using element_type = remove_extent_t<T>;
    using weak_type = weak_ptr<T>;

    // [util.smartptr.shared.const]
    constexpr shared_ptr() noexcept = default;
    constexpr shared_ptr(nullptr_t) noexcept {}

    template <typename Y>
        requires __etl::owns_pointer<Y, T>
    explicit shared_ptr(Y *p) {
        __etl::delete_pointer<Y, is_array_v<T>> del;
        control_ = __etl::make_pointer_block(p, del, allocator<char>());
        pointee_ = p;
        enable(p);
    }
    template <typename Y, typename D>
        requires(__etl::owns_pointer<Y, T> && is_move_constructible_v<D> && is_invocable_v<D &, Y *&>)
    shared_ptr(Y *p, D d) : shared_ptr(p, std::move(d), allocator<char>()) {}
    template <typename Y, typename D, typename A>
        requires(__etl::owns_pointer<Y, T> && is_move_constructible_v<D> && is_invocable_v<D &, Y *&>)
    shared_ptr(Y *p, D d, A a) {
        control_ = __etl::make_pointer_block(p, d, a);
        pointee_ = p;
        enable(p);
    }
    template <typename D>
        requires(is_move_constructible_v<D> && is_invocable_v<D &, nullptr_t &>)
    shared_ptr(nullptr_t, D d) : shared_ptr(nullptr, std::move(d), allocator<char>()) {}
    template <typename D, typename A>
        requires(is_move_constructible_v<D> && is_invocable_v<D &, nullptr_t &>)
    shared_ptr(nullptr_t, D d, A a) {
        control_ = __etl::make_pointer_block(nullptr, d, a);
    }

    template <typename Y> shared_ptr(const shared_ptr<Y> &r, element_type *p) noexcept : pointee_(p), control_(r.control_) {
        acquire();
    }
    template <typename Y> shared_ptr(shared_ptr<Y> &&r, element_type *p) noexcept : pointee_(p), control_(r.control_) {
        r.pointee_ = nullptr;
        r.control_ = nullptr;
    }

    shared_ptr(const shared_ptr &r) noexcept : pointee_(r.pointee_), control_(r.control_) { acquire(); }
    template <typename Y>
        requires __etl::compatible_pointer<Y, T>
    shared_ptr(const shared_ptr<Y> &r) noexcept : pointee_(r.pointee_), control_(r.control_) {
        acquire();
    }
    shared_ptr(shared_ptr &&r) noexcept : pointee_(r.pointee_), control_(r.control_) {
        r.pointee_ = nullptr;
        r.control_ = nullptr;
    }
    template <typename Y>
        requires __etl::compatible_pointer<Y, T>
    shared_ptr(shared_ptr<Y> &&r) noexcept : pointee_(r.pointee_), control_(r.control_) {
        r.pointee_ = nullptr;
        r.control_ = nullptr;
    }

    template <typename Y>
        requires __etl::compatible_pointer<Y, T>
    explicit shared_ptr(const weak_ptr<Y> &r) {
        if (r.control_ == nullptr || !r.control_->lock())
            __etl::throw_bad_weak_ptr();
        pointee_ = r.pointee_;
        control_ = r.control_;
    }

    // Failure leaves r unchanged: it gives its pointer up only once the control block exists
    template <typename Y, typename D>
        requires(__etl::compatible_pointer<Y, T> && is_convertible_v<typename unique_ptr<Y, D>::pointer, element_type *>)
    shared_ptr(unique_ptr<Y, D> &&r) {
        if (r.get() == nullptr)
            return;
        using unique_pointer = typename unique_ptr<Y, D>::pointer;
        using deleter = conditional_t<is_reference_v<D>, reference_wrapper<remove_reference_t<D>>, D>;
        const unique_pointer p = r.get();
        element_type *const raw = p;
        control_ = allocate_from_unique<unique_pointer, deleter>(p, r.get_deleter());
        pointee_ = raw;
        static_cast<void>(r.release());
        if constexpr (!is_array_v<Y>)
            enable(raw_pointer(p));
    }

    // [util.smartptr.shared.dest]
    ~shared_ptr() {
        if (control_ != nullptr)
            control_->remove_owner();
    }

    // [util.smartptr.shared.assign]
    shared_ptr &operator=(const shared_ptr &r) noexcept {
        shared_ptr(r).swap(*this);
        return *this;
    }
    template <typename Y>
        requires __etl::compatible_pointer<Y, T>
    shared_ptr &operator=(const shared_ptr<Y> &r) noexcept {
        shared_ptr(r).swap(*this);
        return *this;
    }
    shared_ptr &operator=(shared_ptr &&r) noexcept {
        shared_ptr(std::move(r)).swap(*this);
        return *this;
    }
    template <typename Y>
        requires __etl::compatible_pointer<Y, T>
    shared_ptr &operator=(shared_ptr<Y> &&r) noexcept {
        shared_ptr(std::move(r)).swap(*this);
        return *this;
    }
    template <typename Y, typename D>
        requires(__etl::compatible_pointer<Y, T> && is_convertible_v<typename unique_ptr<Y, D>::pointer, element_type *>)
    shared_ptr &operator=(unique_ptr<Y, D> &&r) {
        shared_ptr(std::move(r)).swap(*this);
        return *this;
    }

    // [util.smartptr.shared.mod]
    void swap(shared_ptr &r) noexcept {
        element_type *const pointee = pointee_;
        pointee_ = r.pointee_;
        r.pointee_ = pointee;
        __etl::control_block *const control = control_;
        control_ = r.control_;
        r.control_ = control;
    }
    void reset() noexcept { shared_ptr().swap(*this); }
    template <typename Y> void reset(Y *p) { shared_ptr(p).swap(*this); }
    template <typename Y, typename D> void reset(Y *p, D d) { shared_ptr(p, std::move(d)).swap(*this); }
    template <typename Y, typename D, typename A> void reset(Y *p, D d, A a) {
        shared_ptr(p, std::move(d), std::move(a)).swap(*this);
    }

    // [util.smartptr.shared.obs]
    element_type *get() const noexcept { return pointee_; }
    add_lvalue_reference_t<T> operator*() const noexcept
        requires(!is_array_v<T> && !is_void_v<T>)
    {
        return *pointee_;
    }
    T *operator->() const noexcept
        requires(!is_array_v<T>)
    {
        return pointee_;
    }
    add_lvalue_reference_t<element_type> operator[](ptrdiff_t i) const noexcept
        requires is_array_v<T>
    {
        __ETL_HARDEN(i >= 0 && (extent_v<T> == 0 || static_cast<size_t>(i) < extent_v<T>));
        return pointee_[i];
    }
    long use_count() const noexcept { return control_ != nullptr ? control_->use_count() : 0; }
    explicit operator bool() const noexcept { return pointee_ != nullptr; }
    template <typename U> bool owner_before(const shared_ptr<U> &b) const noexcept {
        return less<__etl::control_block *>()(control_, b.control_);
    }
    template <typename U> bool owner_before(const weak_ptr<U> &b) const noexcept {
        return less<__etl::control_block *>()(control_, b.control_);
    }

private:
    template <typename U> friend class shared_ptr;
    template <typename U> friend class weak_ptr;
    friend struct __etl::shared_access;

    void acquire() const noexcept {
        if (control_ != nullptr)
            control_->add_owner();
    }
    template <typename P, typename D, typename E> static __etl::control_block *allocate_from_unique(P p, E &del) {
        if constexpr (is_same_v<D, E>) {
            return __etl::allocate_pointer_block(p, del, allocator<char>());
        } else {
            D reference(del);
            return __etl::allocate_pointer_block(p, reference, allocator<char>());
        }
    }
    template <typename P> static auto raw_pointer(const P &p) noexcept { return std::to_address(p); }

    // Initializes the weak_this of an object which derives from enable_shared_from_this, once
    template <typename Y> void enable(Y *p) noexcept {
        if constexpr (!is_array_v<T> && requires { __etl::shared_from_this_base(p); }) {
            if (p == nullptr)
                return;
            const auto *base = __etl::shared_from_this_base(p);
            if (base->weak_this.expired())
                base->weak_this = shared_ptr<remove_cv_t<Y>>(*this, const_cast<remove_cv_t<Y> *>(p));
        } else {
            static_cast<void>(p);
        }
    }

    element_type *pointee_ = nullptr;
    __etl::control_block *control_ = nullptr;
};

template <typename T> shared_ptr(weak_ptr<T>) -> shared_ptr<T>;
template <typename T, typename D> shared_ptr(unique_ptr<T, D>) -> shared_ptr<T>;

// [util.smartptr.weak]
template <typename T> class weak_ptr {
public:
    using element_type = remove_extent_t<T>;

    constexpr weak_ptr() noexcept = default;
    template <typename Y>
        requires __etl::compatible_pointer<Y, T>
    weak_ptr(const shared_ptr<Y> &r) noexcept : pointee_(r.pointee_), control_(r.control_) {
        acquire();
    }
    weak_ptr(const weak_ptr &r) noexcept : pointee_(r.pointee_), control_(r.control_) { acquire(); }
    // The pointer is converted while the object is owned: a conversion to a virtual base reads the object
    template <typename Y>
        requires __etl::compatible_pointer<Y, T>
    weak_ptr(const weak_ptr<Y> &r) noexcept : pointee_(r.lock().get()), control_(r.control_) {
        acquire();
    }
    weak_ptr(weak_ptr &&r) noexcept : pointee_(r.pointee_), control_(r.control_) {
        r.pointee_ = nullptr;
        r.control_ = nullptr;
    }
    template <typename Y>
        requires __etl::compatible_pointer<Y, T>
    weak_ptr(weak_ptr<Y> &&r) noexcept : pointee_(r.lock().get()), control_(r.control_) {
        r.pointee_ = nullptr;
        r.control_ = nullptr;
    }

    ~weak_ptr() {
        if (control_ != nullptr)
            control_->remove_observer();
    }

    weak_ptr &operator=(const weak_ptr &r) noexcept {
        weak_ptr(r).swap(*this);
        return *this;
    }
    template <typename Y>
        requires __etl::compatible_pointer<Y, T>
    weak_ptr &operator=(const weak_ptr<Y> &r) noexcept {
        weak_ptr(r).swap(*this);
        return *this;
    }
    template <typename Y>
        requires __etl::compatible_pointer<Y, T>
    weak_ptr &operator=(const shared_ptr<Y> &r) noexcept {
        weak_ptr(r).swap(*this);
        return *this;
    }
    weak_ptr &operator=(weak_ptr &&r) noexcept {
        weak_ptr(std::move(r)).swap(*this);
        return *this;
    }
    template <typename Y>
        requires __etl::compatible_pointer<Y, T>
    weak_ptr &operator=(weak_ptr<Y> &&r) noexcept {
        weak_ptr(std::move(r)).swap(*this);
        return *this;
    }

    void swap(weak_ptr &r) noexcept {
        element_type *const pointee = pointee_;
        pointee_ = r.pointee_;
        r.pointee_ = pointee;
        __etl::control_block *const control = control_;
        control_ = r.control_;
        r.control_ = control;
    }
    void reset() noexcept { weak_ptr().swap(*this); }

    long use_count() const noexcept { return control_ != nullptr ? control_->use_count() : 0; }
    bool expired() const noexcept { return use_count() == 0; }
    shared_ptr<T> lock() const noexcept {
        shared_ptr<T> result;
        if (control_ != nullptr && control_->lock()) {
            result.pointee_ = pointee_;
            result.control_ = control_;
        }
        return result;
    }
    template <typename U> bool owner_before(const shared_ptr<U> &b) const noexcept {
        return less<__etl::control_block *>()(control_, b.control_);
    }
    template <typename U> bool owner_before(const weak_ptr<U> &b) const noexcept {
        return less<__etl::control_block *>()(control_, b.control_);
    }

private:
    template <typename U> friend class shared_ptr;
    template <typename U> friend class weak_ptr;

    void acquire() const noexcept {
        if (control_ != nullptr)
            control_->add_observer();
    }

    element_type *pointee_ = nullptr;
    __etl::control_block *control_ = nullptr;
};

template <typename T> weak_ptr(shared_ptr<T>) -> weak_ptr<T>;

// [util.smartptr.enab]
template <typename T> class enable_shared_from_this {
protected:
    constexpr enable_shared_from_this() noexcept = default;
    enable_shared_from_this(const enable_shared_from_this &) noexcept {}
    // NOLINTNEXTLINE(bugprone-unhandled-self-assignment): nothing is copied
    enable_shared_from_this &operator=(const enable_shared_from_this &) noexcept { return *this; }
    ~enable_shared_from_this() = default;

public:
    shared_ptr<T> shared_from_this() { return shared_ptr<T>(weak_this); }
    shared_ptr<const T> shared_from_this() const { return shared_ptr<const T>(weak_this); }
    weak_ptr<T> weak_from_this() noexcept { return weak_this; }
    weak_ptr<const T> weak_from_this() const noexcept { return weak_this; }

private:
    template <typename U> friend class shared_ptr;
    mutable weak_ptr<T> weak_this;
};

// [util.smartptr.ownerless]
template <typename T = void> struct owner_less;
namespace __etl {
template <typename Shared, typename Weak> struct owner_less_of {
    bool operator()(const Shared &a, const Shared &b) const noexcept { return a.owner_before(b); }
    bool operator()(const Shared &a, const Weak &b) const noexcept { return a.owner_before(b); }
    bool operator()(const Weak &a, const Shared &b) const noexcept { return a.owner_before(b); }
};
} // namespace __etl
template <typename T> struct owner_less<shared_ptr<T>> : __etl::owner_less_of<shared_ptr<T>, weak_ptr<T>> {};
template <typename T> struct owner_less<weak_ptr<T>> {
    bool operator()(const weak_ptr<T> &a, const weak_ptr<T> &b) const noexcept { return a.owner_before(b); }
    bool operator()(const shared_ptr<T> &a, const weak_ptr<T> &b) const noexcept { return a.owner_before(b); }
    bool operator()(const weak_ptr<T> &a, const shared_ptr<T> &b) const noexcept { return a.owner_before(b); }
};
template <> struct owner_less<void> {
    template <typename T, typename U> bool operator()(const shared_ptr<T> &a, const shared_ptr<U> &b) const noexcept {
        return a.owner_before(b);
    }
    template <typename T, typename U> bool operator()(const shared_ptr<T> &a, const weak_ptr<U> &b) const noexcept {
        return a.owner_before(b);
    }
    template <typename T, typename U> bool operator()(const weak_ptr<T> &a, const shared_ptr<U> &b) const noexcept {
        return a.owner_before(b);
    }
    template <typename T, typename U> bool operator()(const weak_ptr<T> &a, const weak_ptr<U> &b) const noexcept {
        return a.owner_before(b);
    }
    using is_transparent = void;
};

// [util.smartptr.shared.cmp]
template <typename T, typename U> bool operator==(const shared_ptr<T> &a, const shared_ptr<U> &b) noexcept {
    return a.get() == b.get();
}
template <typename T> bool operator==(const shared_ptr<T> &a, nullptr_t) noexcept { return !a; }
template <typename T, typename U> strong_ordering operator<=>(const shared_ptr<T> &a, const shared_ptr<U> &b) noexcept {
    return compare_three_way()(a.get(), b.get());
}
template <typename T> strong_ordering operator<=>(const shared_ptr<T> &a, nullptr_t) noexcept {
    return compare_three_way()(a.get(), static_cast<typename shared_ptr<T>::element_type *>(nullptr));
}

// [util.smartptr.shared.spec], [util.smartptr.weak.spec]
template <typename T> void swap(shared_ptr<T> &a, shared_ptr<T> &b) noexcept { a.swap(b); }
template <typename T> void swap(weak_ptr<T> &a, weak_ptr<T> &b) noexcept { a.swap(b); }

// [util.smartptr.shared.cast]
template <typename T, typename U> shared_ptr<T> static_pointer_cast(const shared_ptr<U> &r) noexcept {
    return shared_ptr<T>(r, static_cast<typename shared_ptr<T>::element_type *>(r.get()));
}
template <typename T, typename U> shared_ptr<T> static_pointer_cast(shared_ptr<U> &&r) noexcept {
    auto *p = static_cast<typename shared_ptr<T>::element_type *>(r.get());
    return shared_ptr<T>(std::move(r), p);
}
template <typename T, typename U> shared_ptr<T> dynamic_pointer_cast(const shared_ptr<U> &r) noexcept {
    auto *p = dynamic_cast<typename shared_ptr<T>::element_type *>(r.get());
    return p != nullptr ? shared_ptr<T>(r, p) : shared_ptr<T>();
}
template <typename T, typename U> shared_ptr<T> dynamic_pointer_cast(shared_ptr<U> &&r) noexcept {
    auto *p = dynamic_cast<typename shared_ptr<T>::element_type *>(r.get());
    return p != nullptr ? shared_ptr<T>(std::move(r), p) : shared_ptr<T>();
}
template <typename T, typename U> shared_ptr<T> const_pointer_cast(const shared_ptr<U> &r) noexcept {
    return shared_ptr<T>(r, const_cast<typename shared_ptr<T>::element_type *>(r.get()));
}
template <typename T, typename U> shared_ptr<T> const_pointer_cast(shared_ptr<U> &&r) noexcept {
    auto *p = const_cast<typename shared_ptr<T>::element_type *>(r.get());
    return shared_ptr<T>(std::move(r), p);
}
template <typename T, typename U> shared_ptr<T> reinterpret_pointer_cast(const shared_ptr<U> &r) noexcept {
    return shared_ptr<T>(r, reinterpret_cast<typename shared_ptr<T>::element_type *>(r.get()));
}
template <typename T, typename U> shared_ptr<T> reinterpret_pointer_cast(shared_ptr<U> &&r) noexcept {
    auto *p = reinterpret_cast<typename shared_ptr<T>::element_type *>(r.get());
    return shared_ptr<T>(std::move(r), p);
}

// [util.smartptr.hash]
template <typename T> struct hash<shared_ptr<T>> {
    size_t operator()(const shared_ptr<T> &p) const noexcept {
        return std::hash<typename shared_ptr<T>::element_type *>()(p.get());
    }
};

namespace __etl {
struct shared_access {
    template <typename D, typename T> static D *deleter(const shared_ptr<T> &p) noexcept {
        if (p.control_ == nullptr)
            return nullptr;
        return static_cast<D *>(p.control_->deleter(__builtin_addressof(deleter_tag<remove_cv_t<D>>)));
    }
    // Takes the reference the new control block was created with
    template <typename T> static shared_ptr<T> adopt(control_block *control, typename shared_ptr<T>::element_type *p) {
        shared_ptr<T> result;
        result.control_ = control;
        result.pointee_ = p;
        return result;
    }
    template <typename T, typename Y> static void enable(shared_ptr<T> &owner, Y *p) noexcept { owner.enable(p); }
};

template <typename T, bool Overwrite, typename A, typename... Args> shared_ptr<T> allocate_object(const A &a, Args &&...args) {
    using block = object_block<remove_cv_t<T>, A, Overwrite>;
    using traits = allocator_traits<typename block::block_allocator>;
    typename block::block_allocator alloc(a);
    block_memory<traits> memory{alloc, traits::allocate(alloc, 1), 1};
    block *result =
        ::new (static_cast<void *>(std::to_address(memory.memory))) block(alloc, memory.memory, std::forward<Args>(args)...);
    memory.dismissed = true;
    auto owner = shared_access::adopt<T>(result, __builtin_addressof(result->value));
    shared_access::enable(owner, __builtin_addressof(result->value));
    return owner;
}

// The n elements of an array type T, each of them possibly an array itself, initialized from *value if Fill
template <typename T, bool Overwrite, bool Fill = false, typename A>
shared_ptr<T> allocate_array(const A &a, size_t n, const remove_extent_t<T> *value) {
    using element = remove_extent_t<T>;
    using flat = remove_cv_t<remove_all_extents_t<element>>;
    using block = array_block<flat, A, Overwrite>;
    constexpr size_t stride = sizeof(element) / sizeof(flat);
    if (n > static_cast<size_t>(-1) / sizeof(element))
        __etl::throw_bad_array_length();
    block *result = block::template create<Fill>(
        a, n * stride, reinterpret_cast<const flat *>(const_cast<const remove_cv_t<element> *>(value)), stride);
    return shared_access::adopt<T>(result, reinterpret_cast<element *>(result->elements));
}
} // namespace __etl

// [util.smartptr.getdeleter]
template <typename D, typename T> D *get_deleter(const shared_ptr<T> &p) noexcept {
    return __etl::shared_access::deleter<D>(p);
}

// [util.smartptr.shared.create]
template <typename T, typename A, typename... Args>
    requires(!is_array_v<T>)
shared_ptr<T> allocate_shared(const A &a, Args &&...args) {
    return __etl::allocate_object<T, false>(a, std::forward<Args>(args)...);
}
template <typename T, typename A>
    requires is_unbounded_array_v<T>
shared_ptr<T> allocate_shared(const A &a, size_t n) {
    return __etl::allocate_array<T, false>(a, n, nullptr);
}
template <typename T, typename A>
    requires is_unbounded_array_v<T>
shared_ptr<T> allocate_shared(const A &a, size_t n, const remove_extent_t<T> &value) {
    return __etl::allocate_array<T, false, true>(a, n, __builtin_addressof(value));
}
template <typename T, typename A>
    requires is_bounded_array_v<T>
shared_ptr<T> allocate_shared(const A &a) {
    return __etl::allocate_array<T, false>(a, extent_v<T>, nullptr);
}
template <typename T, typename A>
    requires is_bounded_array_v<T>
shared_ptr<T> allocate_shared(const A &a, const remove_extent_t<T> &value) {
    return __etl::allocate_array<T, false, true>(a, extent_v<T>, __builtin_addressof(value));
}
template <typename T, typename... Args>
    requires(!is_array_v<T>)
shared_ptr<T> make_shared(Args &&...args) {
    return __etl::allocate_object<T, false>(allocator<unsigned char>(), std::forward<Args>(args)...);
}
template <typename T>
    requires is_unbounded_array_v<T>
shared_ptr<T> make_shared(size_t n) {
    return __etl::allocate_array<T, false>(allocator<unsigned char>(), n, nullptr);
}
template <typename T>
    requires is_unbounded_array_v<T>
shared_ptr<T> make_shared(size_t n, const remove_extent_t<T> &value) {
    return __etl::allocate_array<T, false, true>(allocator<unsigned char>(), n, __builtin_addressof(value));
}
template <typename T>
    requires is_bounded_array_v<T>
shared_ptr<T> make_shared() {
    return __etl::allocate_array<T, false>(allocator<unsigned char>(), extent_v<T>, nullptr);
}
template <typename T>
    requires is_bounded_array_v<T>
shared_ptr<T> make_shared(const remove_extent_t<T> &value) {
    return __etl::allocate_array<T, false, true>(allocator<unsigned char>(), extent_v<T>, __builtin_addressof(value));
}
template <typename T, typename A>
    requires(!is_unbounded_array_v<T>)
shared_ptr<T> allocate_shared_for_overwrite(const A &a) {
    if constexpr (is_array_v<T>)
        return __etl::allocate_array<T, true>(a, extent_v<T>, nullptr);
    else
        return __etl::allocate_object<T, true>(a);
}
template <typename T, typename A>
    requires is_unbounded_array_v<T>
shared_ptr<T> allocate_shared_for_overwrite(const A &a, size_t n) {
    return __etl::allocate_array<T, true>(a, n, nullptr);
}
template <typename T>
    requires(!is_unbounded_array_v<T>)
shared_ptr<T> make_shared_for_overwrite() {
    return std::allocate_shared_for_overwrite<T>(allocator<unsigned char>());
}
template <typename T>
    requires is_unbounded_array_v<T>
shared_ptr<T> make_shared_for_overwrite(size_t n) {
    return std::allocate_shared_for_overwrite<T>(allocator<unsigned char>(), n);
}

} // namespace std
