// Must not compile: std::integer_sequence requires an integral type.
#include <utility>

static_assert(std::integer_sequence<float>::size() == 0);
