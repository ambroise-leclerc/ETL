/// @file libstd/src/abi/bad_array_new_length.cpp
/// @brief new[] with an invalid length (Itanium C++ ABI 2.4)

#include <new>

extern "C" void __cxa_throw_bad_array_new_length() { throw std::bad_array_new_length(); }
