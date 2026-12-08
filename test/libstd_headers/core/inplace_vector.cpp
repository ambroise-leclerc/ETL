// <inplace_vector> compiles on its own
#include <inplace_vector>

#if __cplusplus > 202302L
// The range access functions come with <inplace_vector> ([iterator.range]), as do <compare> and <initializer_list>
std::inplace_vector<int, 2> elements;
static_assert(sizeof(std::size(elements)) != 0 && sizeof(std::ssize(elements)) != 0 && sizeof(std::data(elements)) != 0 &&
              sizeof(std::empty(elements)) != 0 && sizeof(std::begin(elements)) != 0 && sizeof(std::end(elements)) != 0);
static_assert(sizeof(std::strong_ordering) != 0 && sizeof(std::initializer_list<int>) != 0);
#endif
