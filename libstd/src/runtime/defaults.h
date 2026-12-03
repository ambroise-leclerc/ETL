#pragma once

#include <new>

// The default definitions behind the weak throwing forms of operator new
extern "C" {
void* __etl_default_new(std::size_t size);
void* __etl_default_new_aligned(std::size_t size, std::align_val_t alignment);
void* __etl_default_new_array(std::size_t size);
void* __etl_default_new_array_aligned(std::size_t size, std::align_val_t alignment);
}
