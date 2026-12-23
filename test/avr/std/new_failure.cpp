/// @brief A failed operator new ([new.delete]): the new-handler is called until it gives up, then the throwing forms
/// throw std::bad_alloc where the program can throw and call std::terminate otherwise, and the nothrow forms return
/// a null pointer. An array whose size does not fit in size_t throws std::bad_array_new_length ([expr.new]).
#include "report.h"

#include <exception>
#include <new>

#include <avr/io.h>

namespace {

constexpr unsigned whole = RAMEND - RAMSTART; // more than the heap can ever give

unsigned char calls;
void givesUpAtTheThirdCall() {
    if (++calls == 3)
        std::set_new_handler(nullptr);
}

void *volatile sink;

// An alignment beyond that of every fundamental type
bool overAligned() {
    void *const block = ::operator new(4, std::align_val_t(16));
    const bool aligned = block != nullptr && reinterpret_cast<__UINTPTR_TYPE__>(block) % 16 == 0;
    ::operator delete(block, std::align_val_t(16));
    unsigned char *const array = new (std::align_val_t(16)) unsigned char[4];
    const bool arrayAligned = reinterpret_cast<__UINTPTR_TYPE__>(array) % 16 == 0;
    ::operator delete[](array, std::align_val_t(16));
    return aligned && arrayAligned;
}

} // namespace

#if defined(__cpp_exceptions)

namespace {

struct Big {
    unsigned char bytes[whole];
};

template <typename Allocate> bool throwsBadAlloc(Allocate allocate) {
    try {
        sink = allocate();
    } catch (const std::bad_array_new_length &) { return false; } catch (const std::bad_alloc &error) {
        return error.what()[0] != '\0';
    }
    return false;
}

template <typename Allocate> bool throwsBadArrayNewLength(Allocate allocate) {
    try {
        sink = allocate();
    } catch (const std::bad_array_new_length &error) {
        const std::bad_alloc &base = error;
        return base.what()[0] != '\0';
    } catch (...) {}
    return false;
}

} // namespace

int main() {
    using etl_harness::check;
    check(overAligned(), __LINE__);
    check(throwsBadAlloc([] { return static_cast<void *>(new Big); }), __LINE__);
    check(throwsBadAlloc([] { return static_cast<void *>(new unsigned char[whole]); }), __LINE__);
    check(throwsBadAlloc([] { return ::operator new(whole, std::align_val_t(8)); }), __LINE__);
    check(throwsBadAlloc([] { return ::operator new[](whole, std::align_val_t(8)); }), __LINE__);

    std::set_new_handler(givesUpAtTheThirdCall);
    check(throwsBadAlloc([] { return static_cast<void *>(new Big); }), __LINE__);
    check(calls == 3 && std::get_new_handler() == nullptr, __LINE__);

    // The nothrow forms call the handler too, and report the failure by their result
    calls = 0;
    std::set_new_handler(givesUpAtTheThirdCall);
    sink = new (std::nothrow) Big;
    check(sink == nullptr && calls == 3, __LINE__);
    sink = new (std::nothrow) unsigned char[whole];
    check(sink == nullptr, __LINE__);
    sink = ::operator new(whole, std::align_val_t(8), std::nothrow);
    check(sink == nullptr, __LINE__);
    sink = ::operator new[](whole, std::align_val_t(8), std::nothrow);
    check(sink == nullptr, __LINE__);

    // A length whose size in bytes does not fit in size_t. (GCC does not check a negative length of elements of
    // one byte, and throws from the nothrow form too: see docs/avr-exceptions.md.)
    volatile unsigned huge = 0x9000;
    check(throwsBadArrayNewLength([&] { return static_cast<void *>(new long[huge]); }), __LINE__);

    // The heap is still usable
    int *const value = new int(4);
    check(*value == 4, __LINE__);
    delete value;
    report_and_stop();
}

#else

// Without exceptions there is nothing to throw: the throwing forms end the program
int main() {
    using etl_harness::check;
    check(overAligned(), __LINE__);
    sink = new (std::nothrow) unsigned char[whole];
    check(sink == nullptr, __LINE__);
    std::set_new_handler(givesUpAtTheThirdCall);
    std::set_terminate([] {
        check(calls == 3 && std::get_new_handler() == nullptr, __LINE__);
        report_and_stop();
    });
    sink = new unsigned char[whole];
    check(false, __LINE__); // the allocation returned
    report_and_stop();
}

#endif
