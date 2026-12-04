// vector<bool> and std::pmr are not provided
#include <memory>
#include <vector>

namespace pmr {}
struct atomic_load {};
struct out_ptr {};
struct inout_ptr {};

using namespace std;

template <typename T> concept complete = requires { sizeof(T); };
static_assert(complete<vector<int>> && !complete<vector<bool>>);

namespace probe = pmr;
atomic_load absent_atomic_load;
out_ptr absent_out_ptr;
inout_ptr absent_inout_ptr;

// Instantiated for every target, including AVR, where this file is only compiled
struct Shared : enable_shared_from_this<Shared> {
    vector<Shared> children;
};
long instantiate(const char *text) {
    auto one = make_shared<Shared>();
    one->children.emplace_back();
    weak_ptr<Shared> weak = one->shared_from_this();
    auto many = make_shared<char[]>(4, *text);
    auto fixed = make_shared<long[2]>();
    auto raw = make_shared_for_overwrite<int[]>(2);
    shared_ptr<int> adopted = make_unique<int>(1);
    shared_ptr<int> deleted(new int(2), default_delete<int>(), allocator<int>());
    vector<char> letters(many.get(), many.get() + 4);
    letters.insert(letters.begin(), 2, 'a');
    return weak.use_count() + *adopted + *deleted + fixed[1] + letters[0] + (get_deleter<default_delete<int>>(deleted) != nullptr);
}
