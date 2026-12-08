/// @file libstd/src/abi/bad_typeid.cpp
/// @brief typeid of a null pointer (Itanium C++ ABI 2.9)

#include <exception>
#include <typeinfo>

extern "C" void __cxa_bad_typeid() {
#if defined(__EXCEPTIONS)
    throw std::bad_typeid();
#else
    std::terminate();
#endif
}
