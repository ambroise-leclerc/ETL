/// @file libstd/src/abi/guard.cpp
/// @brief Initialization of local statics (Itanium C++ ABI 3.3.2), without threads
// The first byte of the guard tells that the object is initialized: the compiler reads it before calling. The second
// one tells that its initialization is running: a recursive one, or one entered again from an interrupt, terminates.
// A local static first used both in an interrupt and outside of it must be initialized before the interrupts are
// enabled.

#include <exception>

namespace __cxxabiv1 {

__extension__ typedef int __guard __attribute__((mode(__DI__)));

extern "C" int __cxa_guard_acquire(__guard *guard) {
    unsigned char *const state = reinterpret_cast<unsigned char *>(guard);
    if (state[0] != 0) {
        return 0;
    }
    if (state[1] != 0) {
        std::terminate();
    }
    state[1] = 1;
    return 1;
}

extern "C" void __cxa_guard_release(__guard *guard) noexcept { reinterpret_cast<unsigned char *>(guard)[0] = 1; }

/// The initialization threw: the next use runs it again.
extern "C" void __cxa_guard_abort(__guard *guard) noexcept { reinterpret_cast<unsigned char *>(guard)[1] = 0; }

} // namespace __cxxabiv1
