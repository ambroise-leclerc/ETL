// <atomic> compiles on its own
#include <atomic>
#include <version>

static_assert(__cpp_lib_atomic_ref == 201806L && __cpp_lib_atomic_wait == 201907L && __cpp_lib_atomic_flag_test == 201907L);
static_assert(__cpp_lib_atomic_float == 201711L && __cpp_lib_atomic_is_always_lock_free == 201603L);
static_assert(__cpp_lib_atomic_value_initialization == 201911L);
