/// @file libstd/src/abi/deleted_virtual.cpp
/// @brief Call of a deleted virtual function (Itanium C++ ABI 3.2.6)

#include <exception>

extern "C" [[gnu::weak]] void __cxa_deleted_virtual() { std::terminate(); }
