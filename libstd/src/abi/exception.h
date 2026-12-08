/// @file libstd/src/abi/exception.h
/// @brief What the parts of the exception runtime share (Itanium C++ ABI, level 2)
#pragma once

#include <exception>
#include <stddef.h>
#include <typeinfo>
#include <unwind.h>

#ifndef __USING_SJLJ_EXCEPTIONS__
#error "This exception runtime is that of the setjmp/longjmp scheme of AVR GCC"
#endif

namespace __etl::abi {

/// Precedes each exception object. A dependent exception, thrown by std::rethrow_exception, has no object behind it:
/// it refers to that of the exception it comes from.
struct ExceptionHeader {
    unsigned int references; // of the object: its throw and each exception_ptr
    const std::type_info *type;
    void (*destructor)(void *);
    void *object;
    ExceptionHeader *next_caught;
    int handlers;     // negative once rethrown
    int switch_value; // found by the personality routine in its search phase
    _Unwind_Ptr landing_pad;
    void *adjusted; // what __cxa_begin_catch gives to the handler
    _Unwind_Exception unwind;

    bool dependent() const { return object != this + 1; }
};

inline ExceptionHeader &header_of_object(void *object) { return static_cast<ExceptionHeader *>(object)[-1]; }
inline ExceptionHeader &header_of_unwind(void *unwind) {
    return *reinterpret_cast<ExceptionHeader *>(static_cast<char *>(unwind) - __builtin_offsetof(ExceptionHeader, unwind));
}

/// The exceptions of the program, which has one thread. Interrupt handlers must not throw.
struct Globals {
    ExceptionHeader *caught; // the one of the innermost handler first
    int uncaught;
};
extern Globals globals;

/// GCC 14 and earlier unwind with an _Unwind_Word too narrow for a pointer (docs/avr-exceptions.md): a throw
/// terminates there, instead of running into undefined behavior.
constexpr bool unwinder_usable = sizeof(_Unwind_Word) >= sizeof(void *);

/// Throws the exception of a filled header; terminates when no handler takes it.
[[noreturn]] void raise(ExceptionHeader &header);

/// Drops one reference to an exception object, and destroys it with the last one.
void release(void *object) noexcept;

/// Whether a handler of this type takes an exception of the thrown type. object points to the exception object, and is
/// converted to what the handler receives.
bool catches(const std::type_info &handler, const std::type_info &thrown, void *&object);

} // namespace __etl::abi

namespace __cxxabiv1 {

extern "C" {
void *__cxa_allocate_exception(size_t size) noexcept;
void __cxa_free_exception(void *object) noexcept;
void *__cxa_begin_catch(void *unwind) noexcept;
}

} // namespace __cxxabiv1
