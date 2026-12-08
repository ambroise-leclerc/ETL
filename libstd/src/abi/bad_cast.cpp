/// @file libstd/src/abi/bad_cast.cpp
/// @brief Failed dynamic_cast to a reference (Itanium C++ ABI 2.9)

#include <exception>
#include <typeinfo>

extern "C" void __cxa_bad_cast() {
#if defined(__EXCEPTIONS)
    throw std::bad_cast();
#else
    std::terminate();
#endif
}
