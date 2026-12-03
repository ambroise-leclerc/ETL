#pragma once

#include <stddef.h>

// Internal allocation hooks of the runtime. Not part of any public interface.
extern "C" {
/// Returns a block of at least size (> 0) bytes aligned on alignment (a power of two), or nullptr.
void* __etl_platform_allocate(size_t size, size_t alignment) noexcept;
/// Releases a block returned by __etl_platform_allocate() with the same alignment. nullptr is ignored.
void __etl_platform_deallocate(void* ptr, size_t alignment) noexcept;
}
