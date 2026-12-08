// <optional> compiles on its own, with <compare> and the vocabulary which its synopsis names
#include <optional>

std::optional<int> value;
static_assert(sizeof(std::strong_ordering) != 0 && sizeof(std::nullopt) != 0 && sizeof(std::bad_optional_access) != 0);
static_assert(__cpp_lib_optional >= 202110L);
