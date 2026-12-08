// <span> compiles on its own
#include <span>

// The range access functions come with <span> ([iterator.range])
int elements[2]{};
std::span<int> view(elements);
static_assert(sizeof(std::size(view)) != 0 && sizeof(std::ssize(view)) != 0 && sizeof(std::data(view)) != 0 &&
              sizeof(std::empty(view)) != 0 && sizeof(std::begin(elements)) != 0 && sizeof(std::end(view)) != 0);
