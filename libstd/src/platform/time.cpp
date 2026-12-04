/// @file libstd/src/platform/time.cpp
/// @brief Default clock hooks: no clock until the program provides one

#include <etlstd/platform.h>

extern "C" [[gnu::weak]] uint32_t etlstd_ticks_per_second() noexcept { return 0; }
extern "C" [[gnu::weak]] uint32_t etlstd_ticks() noexcept { return 0; }
extern "C" [[gnu::weak]] bool etlstd_sleep_ticks(uint32_t) noexcept { return false; }
