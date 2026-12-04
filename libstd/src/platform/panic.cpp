/// @file libstd/src/platform/panic.cpp
/// @brief Default panic hook: abort()

#include <etlstd/platform.h>

#include <stdlib.h>

extern "C" [[gnu::weak]] void etlstd_panic(etlstd_panic_reason_t) noexcept { ::abort(); }
