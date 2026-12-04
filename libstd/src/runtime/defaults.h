#pragma once

#include <new>

// The default definitions behind the weak throwing forms of operator new
extern "C" {
void* __etl_default_new(std::size_t size);
void* __etl_default_new_aligned(std::size_t size, std::align_val_t alignment);
void* __etl_default_new_array(std::size_t size);
void* __etl_default_new_array_aligned(std::size_t size, std::align_val_t alignment);
}

/// Whether the function in use is the default one. Compared at run time: a compiler may decide at compile time that
/// two distinct symbols have distinct addresses, although the weak one is an alias of the other.
template <typename Function> inline bool isDefault(Function* current, Function* fallback) {
    Function* volatile inUse = current;
    Function* volatile original = fallback;
    return inUse == original;
}
