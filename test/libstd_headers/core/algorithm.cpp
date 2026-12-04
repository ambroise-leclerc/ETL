// <algorithm> compiles on its own
#include <algorithm>
#include <version>

static_assert(__cpp_lib_clamp == 201603L && __cpp_lib_constexpr_algorithms == 201806L && __cpp_lib_ranges_contains == 202207L);
static_assert(__cpp_lib_ranges_find_last == 202207L && __cpp_lib_ranges_starts_ends_with == 202106L);
static_assert(__cpp_lib_robust_nonmodifying_seq_ops == 201304L && __cpp_lib_sample == 201603L && __cpp_lib_shift == 202202L);
