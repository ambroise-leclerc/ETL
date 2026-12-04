#include <array>
#include <type_traits>
#include <utility>

static_assert(std::is_same_v<std::array<int, 2>::value_type, int>);

extern "C" int c_value(void);

int main() {
    std::array<int, 2> values{{1, 2}};
    std::swap(values[0], values[1]);
    return values[0] == c_value() ? 0 : 1;
}
