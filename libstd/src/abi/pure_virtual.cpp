/// @file libstd/src/abi/pure_virtual.cpp
/// @brief Call of a pure virtual function (Itanium C++ ABI 3.2.6)

#include <exception>

extern "C" [[gnu::weak]] void __cxa_pure_virtual() { std::terminate(); }
