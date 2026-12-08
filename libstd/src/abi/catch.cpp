/// @file libstd/src/abi/catch.cpp
/// @brief Entry and exit of the handlers, and rethrow (Itanium C++ ABI 2.5)

#include "exception.h"

using __etl::abi::ExceptionHeader;
using __etl::abi::globals;
using __etl::abi::header_of_unwind;

namespace __cxxabiv1 {

extern "C" void *__cxa_get_exception_ptr(void *unwind) noexcept { return header_of_unwind(unwind).adjusted; }

extern "C" void *__cxa_begin_catch(void *unwind) noexcept {
    ExceptionHeader &header = header_of_unwind(unwind);
    // A rethrown exception, caught again, is still counted by the handlers which have not been left
    header.handlers = (header.handlers < 0 ? -header.handlers : header.handlers) + 1;
    if (globals.caught != &header) {
        header.next_caught = globals.caught;
        globals.caught = &header;
    }
    --globals.uncaught;
    return header.adjusted;
}

extern "C" void __cxa_end_catch() {
    ExceptionHeader *const header = globals.caught;
    if (header == nullptr) {
        return;
    }
    if (header->handlers < 0) {
        // Rethrown: it is in flight, the last handler left does not destroy it
        if (++header->handlers == 0) {
            globals.caught = header->next_caught;
        }
    } else if (--header->handlers == 0) {
        globals.caught = header->next_caught;
        _Unwind_DeleteException(&header->unwind);
    }
}

extern "C" void __cxa_rethrow() {
    ExceptionHeader *const header = globals.caught;
    if (header != nullptr && __etl::abi::unwinder_usable) {
        header->handlers = -header->handlers;
        ++globals.uncaught;
        _Unwind_SjLj_Resume_or_Rethrow(&header->unwind);
        __cxa_begin_catch(&header->unwind);
    }
    std::terminate();
}

/// An exception which must not leave a function reached its boundary.
extern "C" void __cxa_call_terminate(void *unwind) noexcept {
    if (unwind != nullptr) {
        __cxa_begin_catch(unwind);
    }
    std::terminate();
}

} // namespace __cxxabiv1
