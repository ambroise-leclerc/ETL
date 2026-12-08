// The hardened preconditions of C++26 (ETLSTD_HARDENED): a violation traps, a valid call is not affected.
// Every violation below stays inside the array of the fixture: without the checks nothing would fault, so a trap
// proves that the check is there.
#include "../libstd_harness/harness.h"

#include <array>
#include <bitset>
#if __cplusplus > 202302L
#include <inplace_vector>
#endif
#include <iterator>
#include <limits>
#include <memory>
#include <optional>
#include <ranges>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include <setjmp.h>
#include <signal.h>

static_assert(ETLSTD_HARDENED);
#if __cplusplus > 202302L
static_assert(__cpp_lib_hardened_array == 202502L);
static_assert(__cpp_lib_hardened_inplace_vector == 202502L);
static_assert(__cpp_lib_hardened_span == 202502L);
static_assert(__cpp_lib_hardened_view_interface == 202506L);
#endif

using namespace std;

namespace {

sigjmp_buf resume;

extern "C" void on_trap(int) { siglongjmp(resume, 1); }

// __builtin_trap() raises SIGILL or SIGTRAP, according to the processor
template <typename F> bool traps(F f) {
    struct sigaction handler{}, previous_ill{}, previous_trap{};
    handler.sa_handler = on_trap;
    sigaction(SIGILL, &handler, &previous_ill);
    sigaction(SIGTRAP, &handler, &previous_trap);
    bool trapped = true;
    if (sigsetjmp(resume, 1) == 0) {
        f();
        trapped = false;
    }
    sigaction(SIGILL, &previous_ill, nullptr);
    sigaction(SIGTRAP, &previous_trap, nullptr);
    return trapped;
}

// The result is used, so that the call is not removed
volatile unsigned char sink;
template <typename T> void use(const T &value) { sink = *reinterpret_cast<const unsigned char *>(__builtin_addressof(value)); }

// A violation in a constant expression is a compilation error
template <auto F>
concept constant = requires { typename bool_constant<(F(), true)>; };
constexpr int storage[4]{1, 2, 3, 4};
static_assert(constant<[] { return span<const int>(storage, 2)[1]; }>);
static_assert(!constant<[] { return span<const int>(storage, 2)[2]; }>);
static_assert(constant<[] { return counted_iterator(storage, 0).count(); }>);
static_assert(!constant<[] { return counted_iterator(storage + 1, -1).count(); }>);

struct two : ranges::view_interface<two> {
    int *data_;
    int count;
    int *begin() const { return data_; }
    int *end() const { return data_ + count; }
};

// Records that something was done with it
bool touched;
struct touching_range {
    int *first;
    int *data() {
        touched = true;
        return first;
    }
    int *begin() { return first; }
    int *end() { return first + 2; }
    int size() const { return 2; }
};
struct touching_pointer {
    using value_type = int;
    using difference_type = ptrdiff_t;
    int *p = nullptr;
    touching_pointer() = default;
    explicit touching_pointer(int *at) : p(at) {}
    touching_pointer(const touching_pointer &) = default;
    touching_pointer(touching_pointer &&other) noexcept : p(other.p) { touched = true; }
    touching_pointer &operator=(const touching_pointer &) = default;
    int &operator*() const { return *p; }
    touching_pointer &operator++() {
        ++p;
        return *this;
    }
    touching_pointer operator++(int) { return touching_pointer(p++); }
};

} // namespace

TEST_CASE("a violation is reported before anything is done with the arguments") {
    int values[4]{1, 2, 3, 4};
    touching_range range{values};
    touched = false;
    CHECK(traps([&] { use(span<int, 3>(range)); }));
    CHECK(!touched);

    touching_pointer pointer(values);
    CHECK(traps([&] { use(counted_iterator<touching_pointer>(pointer, -1)); }));
    // The copy into the parameter is done by the caller; the constructor has moved nothing
    CHECK(!touched);
}

TEST_CASE("hardened span") {
    int values[4]{1, 2, 3, 4};
    span<int> s(values, 2);
    span<int> none(values, 0);
    CHECK(!traps([&] { use(s[1]); }));
    CHECK(traps([&] { use(s[2]); }));
    CHECK(traps([&] { use(none.front()); }));
    CHECK(traps([&] { use(none.back()); }));
    CHECK(!traps([&] { use(s.first(2)); }));
    CHECK(traps([&] { use(s.first(3)); }));
    CHECK(traps([&] { use(s.last(3)); }));
    CHECK(traps([&] { use(s.first<3>()); }));
    CHECK(traps([&] { use(s.last<3>()); }));
    CHECK(!traps([&] { use(s.subspan(2)); }));
    CHECK(traps([&] { use(s.subspan(3)); }));
    CHECK(traps([&] { use(s.subspan(1, 2)); }));
    CHECK(traps([&] { use(s.subspan<3>()); }));
    CHECK(traps([&] { use(s.subspan<1, 2>()); }));
    // A static extent which the source does not have
    CHECK(traps([&] { use(span<int, 3>(values, 2)); }));
    CHECK(traps([&] { use(span<int, 3>(values, values + 2)); }));
    CHECK(traps([&] { use(span<int, 3>(s)); }));
    vector<int> two_values(2, 0);
    CHECK(traps([&] { use(span<int, 3>(two_values)); }));
    CHECK(!traps([&] { use(span<int, 2>(s)); }));
}

TEST_CASE("hardened containers") {
    array<int, 2> a{1, 2};
    array<int, 0> empty_array{};
    CHECK(!traps([&] { use(a[1]); }));
    CHECK(traps([&] { use(a[2]); }));
    CHECK(traps([&] { use(empty_array.front()); }));
    CHECK(traps([&] { use(empty_array.back()); }));
    CHECK(traps([&] { use(empty_array[0]); }));

    vector<int> v;
    v.reserve(4);
    v.push_back(1);
    CHECK(!traps([&] { use(v.back()); }));
    CHECK(traps([&] { use(v[1]); }));
    v.clear();
    CHECK(traps([&] { use(v.front()); }));
    CHECK(traps([&] { use(v.back()); }));
    CHECK(traps([&] { v.pop_back(); }));
    CHECK(v.empty());

    string text = "ab";
    CHECK(!traps([&] { use(text[2]); })); // the terminating character
    CHECK(traps([&] { use(text[3]); }));
    text.clear();
    CHECK(traps([&] { use(text.front()); }));
    CHECK(traps([&] { use(text.back()); }));
    CHECK(traps([&] { text.pop_back(); }));

    string_view view("abcd", 2);
    CHECK(traps([&] { use(view[2]); }));
    CHECK(traps([&] { view.remove_prefix(3); }));
    CHECK(traps([&] { view.remove_suffix(3); }));
    CHECK_EQ(view.size(), 2u);
    view.remove_prefix(2);
    CHECK(traps([&] { use(view.front()); }));
    CHECK(traps([&] { use(view.back()); }));

    bitset<4> bits;
    CHECK(!traps([&] { use(static_cast<bool>(bits[3])); }));
    CHECK(traps([&] { use(static_cast<bool>(bits[4])); }));

    shared_ptr<int[]> dynamic(new int[2]{});
    shared_ptr<int[2]> fixed(new int[2]{});
    CHECK(traps([&] { use(dynamic[-1]); }));
    CHECK(!traps([&] { use(fixed[1]); }));
    CHECK(traps([&] { use(fixed[2]); }));
}

#if __cplusplus > 202302L
TEST_CASE("hardened inplace_vector") {
    inplace_vector<int, 2> v{1};
    CHECK(!traps([&] { use(v[0]); }));
    CHECK(traps([&] { use(v[1]); }));
    CHECK(traps([&] { use(as_const(v)[1]); }));
    v.push_back(2);
    CHECK(traps([&] { v.unchecked_push_back(3); }));
    CHECK(traps([&] { v.unchecked_emplace_back(3); }));
    CHECK_EQ(v.size(), 2u);
    v.clear();
    CHECK(traps([&] { use(v.front()); }));
    CHECK(traps([&] { use(v.back()); }));
    CHECK(traps([&] { use(as_const(v).front()); }));
    CHECK(traps([&] { use(as_const(v).back()); }));
    CHECK(traps([&] { v.pop_back(); }));
    CHECK(v.empty());

    inplace_vector<int, 0> none;
    CHECK(traps([&] { use(none[0]); }));
    CHECK(traps([&] { use(none.front()); }));
    CHECK(traps([&] { none.pop_back(); }));

    optional<int &> nothing;
    CHECK(traps([&] { use(*nothing); }));
    static int *address; // static: its own address goes to the sink
    CHECK(traps([&] { use(address = nothing.operator->()); }));
}
#endif

TEST_CASE("hardened optional") {
    optional<int> none;
    optional<int> one(1);
    CHECK(!traps([&] { use(*one); }));
    CHECK(traps([&] { use(*none); }));
    CHECK(traps([&] { use(*as_const(none)); }));
    CHECK(traps([&] { use(*std::move(none)); }));
    static int *address; // static: its own address goes to the sink
    CHECK(traps([&] { use(address = none.operator->()); }));
}

TEST_CASE("hardened iterators and views") {
    int values[4]{1, 2, 3, 4};

    counted_iterator<int *> last(values + 2, 0);
    counted_iterator<int *> one(values, 1);
    CHECK(traps([&] { use(counted_iterator<int *>(values, -1)); }));
    CHECK(!traps([&] { use(*one); }));
    CHECK(traps([&] { use(*last); }));
    CHECK(traps([&] { use(one[1]); }));
    CHECK(traps([&] { ++last; }));
    CHECK(traps([&] { last++; }));
    CHECK(traps([&] { one += 2; }));
    CHECK(traps([&] { one -= -2; }));
    CHECK(traps([&] { one -= numeric_limits<ptrdiff_t>::min(); }));
    CHECK(traps([&] { use(one + 2); }));
    CHECK(traps([&] { use(one - -2); }));
    CHECK(!traps([&] { use(one + 1); }));
    CHECK(traps([&] { use(ranges::iter_move(last)); }));
    CHECK(traps([&] { ranges::iter_swap(one, last); }));

    using common = common_iterator<counted_iterator<int *>, default_sentinel_t>;
    common end(default_sentinel);
    common begin(counted_iterator<int *>(values, 1));
    CHECK(!traps([&] { use(*begin); }));
    CHECK(traps([&] { use(*end); }));
    CHECK(traps([&] { use(end.operator->()); }));
    CHECK(traps([&] { ++end; }));
    CHECK(traps([&] { end++; }));
    CHECK(traps([&] { use(ranges::iter_move(end)); }));
    CHECK(traps([&] { ranges::iter_swap(begin, end); }));

    two view{{}, values, 0};
    CHECK(traps([&] { use(view.front()); }));
    CHECK(traps([&] { use(view.back()); }));
    view.count = 1;
    CHECK(!traps([&] { use(view.back()); }));

    // The precondition uses the empty() of view_interface: a member of the view which hides it changes nothing
    struct named : ranges::view_interface<named> {
        int *data_;
        bool empty;
        int *begin() const { return data_; }
        int *end() const { return data_ + 1; }
    } shadowed{{}, values, false};
    CHECK(!traps([&] { use(shadowed.front()); }));
    CHECK(!traps([&] { use(as_const(shadowed).back()); }));
}
