// Must not compile: an integer literal that its duration type cannot represent
#include <chrono>

using namespace std::chrono_literals;

const auto overflow = 9223372036854775808ns;
