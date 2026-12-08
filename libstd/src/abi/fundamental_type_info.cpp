/// @file libstd/src/abi/fundamental_type_info.cpp
/// @brief Descriptors of the fundamental types
// GCC defines the descriptors of every fundamental type, and of the pointers to them, where it defines this function.

#include "type_info.h"

namespace __cxxabiv1 {

__fundamental_type_info::~__fundamental_type_info() = default;

} // namespace __cxxabiv1
