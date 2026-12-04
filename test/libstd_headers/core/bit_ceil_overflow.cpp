// Must not compile: the result of bit_ceil is not representable
#include <bit>
constexpr unsigned char bad = std::bit_ceil(static_cast<unsigned char>(129));
