// A product that intmax_t cannot represent is ill-formed
#include <cstdint>
#include <ratio>

using overflow = std::ratio_multiply<std::ratio<INTMAX_MAX>, std::ratio<2>>;
