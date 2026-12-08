/// @file libstd/src/abi/exception_ptr.cpp
/// @brief std::exception_ptr, std::current_exception, std::rethrow_exception and std::uncaught_exceptions

#include "exception.h"

namespace std {

namespace __exception_ptr {

struct access {
    static void *&object(exception_ptr &pointer) { return pointer._M_exception_object; }
};

void exception_ptr::_M_addref() noexcept { ++::__etl::abi::header_of_object(_M_exception_object).references; }
void exception_ptr::_M_release() noexcept { ::__etl::abi::release(_M_exception_object); }

} // namespace __exception_ptr

int uncaught_exceptions() noexcept { return ::__etl::abi::globals.uncaught; }

exception_ptr current_exception() noexcept {
    exception_ptr result;
    if (const ::__etl::abi::ExceptionHeader *const header = ::__etl::abi::globals.caught) {
        __exception_ptr::access::object(result) = header->object;
        ++::__etl::abi::header_of_object(header->object).references;
    }
    return result;
}

void rethrow_exception(exception_ptr pointer) {
    void *const object = __exception_ptr::access::object(pointer);
    if (object == nullptr) {
        terminate();
    }
    ::__etl::abi::ExceptionHeader &primary = ::__etl::abi::header_of_object(object);
    // The object may be in flight or handled already: a dependent exception has its own unwinding state
    ::__etl::abi::ExceptionHeader &dependent = ::__etl::abi::header_of_object(__cxxabiv1::__cxa_allocate_exception(0));
    dependent.type = primary.type;
    dependent.object = object;
    ++primary.references;
    ::__etl::abi::raise(dependent);
}

} // namespace std
