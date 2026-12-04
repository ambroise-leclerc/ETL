// <cstdlib> compiles on its own
#include <cstdlib>
void handler();
static_assert(noexcept(std::abort()));
static_assert(noexcept(std::_Exit(0)));
static_assert(noexcept(std::quick_exit(0)));
static_assert(noexcept(std::atexit(handler)));
static_assert(noexcept(std::at_quick_exit(handler)));
static_assert(sizeof(std::size_t) == sizeof(sizeof(0)));
#ifndef NULL
#error "NULL is missing"
#endif
