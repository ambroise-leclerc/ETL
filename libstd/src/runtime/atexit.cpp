/// @file atexit.cpp
/// @author Ambroise Leclerc
/// @brief atexit and __cxa_atexit on one list, so that exit destroys the static objects and calls the atexit
/// functions in the reverse order of their registration ([support.start.term])
//
// Embedded Template Library
// Copyright (c) 2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
//
// avr-libc keeps the atexit functions apart from the destructors of the static objects, and runs all of the former
// first. A program built with -fuse-cxa-atexit, as the ETLStd profiles are, registers each static object here when
// its construction ends: exit then follows one order. The destructors which a translation unit built without the
// option leaves in .dtors still run afterwards, as before.

#if defined(__AVR__)
#include <exception>
#include <stdlib.h>

#include <etlstd/platform.h>

extern "C" {
// Names the program image in the registrations of the compiler. There is one image: the value is not used.
[[gnu::visibility("hidden")]] void *__dso_handle = nullptr;
int __cxa_atexit(void (*destructor)(void *), void *object, void *image) noexcept;
void __etl_run_exit_functions() noexcept;
}

namespace {

// As small as the registration of avr-libc: 32 of them, which C++ requires, must fit in the 512 bytes of an ATtiny84
struct Registration {
    Registration *next;
    void (*function)(); ///< &destroysAnObject in an ObjectRegistration
};

/// What a static object registers: its destructor takes the object
struct ObjectRegistration : Registration {
    void (*destructor)(void *);
    void *object;
};

Registration *registrations = nullptr;

// Never called: its address tells the two kinds of registration apart
void destroysAnObject() {}

// Interrupts may register: the list is only touched in a critical section, which is left before a function runs
void add(Registration &node) noexcept {
    const auto state = etlstd_critical_enter();
    node.next = registrations;
    registrations = &node;
    etlstd_critical_leave(state);
}

} // namespace

extern "C" int atexit(void (*function)()) {
    auto *const node = static_cast<Registration *>(etlstd_allocate(sizeof(Registration), alignof(Registration)));
    if (node == nullptr)
        return 1;
    node->function = function;
    add(*node);
    return 0;
}

extern "C" int __cxa_atexit(void (*destructor)(void *), void *object, void *) noexcept {
    auto *const node =
        static_cast<ObjectRegistration *>(etlstd_allocate(sizeof(ObjectRegistration), alignof(ObjectRegistration)));
    if (node == nullptr)
        return 1;
    node->function = destroysAnObject;
    node->destructor = destructor;
    node->object = object;
    add(*node);
    return 0;
}

// Reverse order of registration. What a function registers runs next, before the earlier registrations. An
// exception leaving a function calls std::terminate: AVR GCC does not enforce noexcept in a function without a
// handler of its own (docs/avr-exceptions.md), hence the explicit one.
extern "C" void __etl_run_exit_functions() noexcept {
    for (;;) {
        const auto state = etlstd_critical_enter();
        Registration *const node = registrations;
        if (node != nullptr)
            registrations = node->next;
        etlstd_critical_leave(state);
        if (node == nullptr)
            return;
        void (*const function)() = node->function;
        void (*destructor)(void *) = nullptr;
        void *object = nullptr;
        if (function == destroysAnObject) {
            auto *const entry = static_cast<ObjectRegistration *>(node);
            destructor = entry->destructor;
            object = entry->object;
            etlstd_deallocate(entry, alignof(ObjectRegistration));
        } else {
            etlstd_deallocate(node, alignof(Registration));
        }
#if defined(__cpp_exceptions)
        try {
#endif
            if (destructor != nullptr)
                destructor(object);
            else
                function();
#if defined(__cpp_exceptions)
        } catch (...) { std::terminate(); }
#endif
    }
}

// exit falls through the .fini sections from 9 down to 0: .fini8 is where avr-libc runs its own atexit list, before
// the .dtors of .fini6
namespace {
[[gnu::naked, gnu::used, gnu::section(".fini8")]] void runAtExit() {
#if defined(__AVR_HAVE_JMP_CALL__)
    __asm__("call __etl_run_exit_functions");
#else
    __asm__("rcall __etl_run_exit_functions");
#endif
}
} // namespace
#endif
