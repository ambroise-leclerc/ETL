/// @file libstd/src/abi/throw.cpp
/// @brief throw (Itanium C++ ABI 2.4.3), and the lifetime of the exception objects

#include "exception.h"

namespace __etl::abi {

void release(void *object) noexcept {
    ExceptionHeader &header = header_of_object(object);
    if (--header.references == 0) {
        if (header.destructor != nullptr) {
            header.destructor(object);
        }
        __cxxabiv1::__cxa_free_exception(object);
    }
}

namespace {

/// Called by the unwinder when the last handler of an exception is left.
void cleanup(_Unwind_Reason_Code, _Unwind_Exception *unwind) {
    ExceptionHeader &header = header_of_unwind(unwind);
    void *const object = header.object;
    if (header.dependent()) {
        __cxxabiv1::__cxa_free_exception(&header + 1);
    }
    release(object);
}

} // namespace

void raise(ExceptionHeader &header) {
    if constexpr (unwinder_usable) {
        __builtin_memcpy(&header.unwind.exception_class, "ETLCxx\0\0", sizeof(header.unwind.exception_class));
        header.unwind.exception_cleanup = cleanup;
        ++globals.uncaught;
        _Unwind_SjLj_RaiseException(&header.unwind);
        // No handler: the exception counts as caught in the terminate handler
        __cxxabiv1::__cxa_begin_catch(&header.unwind);
    }
    std::terminate();
}

} // namespace __etl::abi

namespace __cxxabiv1 {

extern "C" void __cxa_throw(void *object, std::type_info *type, void (*destructor)(void *)) {
    __etl::abi::ExceptionHeader &header = __etl::abi::header_of_object(object);
    header.references = 1;
    header.type = type;
    header.destructor = destructor;
    header.object = object;
    __etl::abi::raise(header);
}

} // namespace __cxxabiv1
