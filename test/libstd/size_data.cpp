/// @file test/libstd/size_data.cpp
/// @brief Overload resolution, types and values of std::size and std::data
#include "../libstd_harness/harness.h"

#include <cstddef>
#include <initializer_list>
#include <iterator>
#include <type_traits>
#include <utility>

using namespace std;

namespace {

struct Container {
    int values[3];
    constexpr unsigned char size() const { return 3; }
    constexpr int *data() { return values; }
    constexpr const int *data() const { return values; }
};

// Only callable on a non-const object: std::size takes const C&
struct MutableOnlySize {
    constexpr int size() { return 1; }
};

struct NoexceptContainer {
    constexpr long size() const noexcept { return -1; }
};

template <typename T> concept HasSize = requires(T &&t) { std::size(static_cast<T &&>(t)); };
template <typename T> concept HasData = requires(T &&t) { std::data(static_cast<T &&>(t)); };

static_assert(HasSize<Container &> && HasSize<int (&)[2]> && HasSize<NoexceptContainer>);
static_assert(!HasSize<int> && !HasSize<int *> && !HasSize<int (&)[]> && !HasSize<MutableOnlySize &>);
static_assert(HasData<Container &> && HasData<const Container &> && HasData<int (&)[2]>);
static_assert(HasData<initializer_list<int>>);
static_assert(!HasData<int> && !HasData<int *> && !HasData<int (&)[]> && !HasData<NoexceptContainer &>);

int array[4] = {1, 2, 3, 4};
const int constArray[2] = {5, 6};
int matrix[2][3] = {};
Container container{{7, 8, 9}};
const Container constContainer{{7, 8, 9}};

// Containers: the type of the member function is preserved
static_assert(is_same_v<decltype(std::size(container)), unsigned char>);
static_assert(is_same_v<decltype(std::size(NoexceptContainer{})), long>);
static_assert(is_same_v<decltype(std::data(container)), int *>);
static_assert(is_same_v<decltype(std::data(constContainer)), const int *>);

// Built-in arrays
static_assert(is_same_v<decltype(std::size(array)), size_t>);
static_assert(is_same_v<decltype(std::size(constArray)), size_t>);
static_assert(noexcept(std::size(array)));
static_assert(noexcept(std::data(array)));
static_assert(is_same_v<decltype(std::data(array)), int *>);
static_assert(is_same_v<decltype(std::data(constArray)), const int *>);
static_assert(is_same_v<decltype(std::data(matrix)), int (*)[3]>);
static_assert(std::size(array) == 4 && std::size(constArray) == 2 && std::size(matrix) == 2);
static_assert(std::data(array) == array && std::data(constArray) == constArray);

// initializer_list
static_assert(is_same_v<decltype(std::data(declval<initializer_list<int>>())), const int *>);
static_assert(is_same_v<decltype(std::data(declval<initializer_list<int> &>())), const int *>);
static_assert(noexcept(std::data(declval<initializer_list<int> &>())));
static_assert(is_same_v<decltype(std::size(declval<initializer_list<int> &>())), size_t>);

// Constant evaluation
constexpr bool evaluate() {
    int values[3] = {1, 2, 3};
    Container local{{4, 5, 6}};
    initializer_list<int> list = {1, 2};
    return std::size(values) == 3 && std::data(values)[2] == 3 && std::size(local) == 3 && std::data(local)[1] == 5
        && std::size(list) == 2 && std::data(list) == list.begin() && std::data(list)[1] == 2;
}
static_assert(evaluate());

} // namespace

TEST_CASE("std::size and std::data") {
    CHECK_EQ(std::size(array), 4u);
    CHECK_EQ(std::size(container), 3);
    CHECK(std::data(container) == container.values);
    CHECK(std::data(constContainer) == constContainer.values);
    CHECK_EQ(*std::data(array), 1);
    initializer_list<int> list = {10, 20, 30};
    CHECK_EQ(std::size(list), 3u);
    CHECK_EQ(std::data(list)[2], 30);
    CHECK(std::data(initializer_list<int>{}) == nullptr);
}
