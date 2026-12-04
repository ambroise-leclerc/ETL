// <atomic>: atomic_flag, and waiting for another execution agent
#include "../libstd_harness/harness.h"

#include <atomic>
#include <type_traits>

// The host suites have no <thread>: the other agent is a POSIX thread
#if !defined(__AVR__) && __has_include(<pthread.h>)
#include <pthread.h>
#define ETL_TEST_THREADS
#endif

using namespace std;

static_assert(!is_copy_constructible_v<atomic_flag> && !is_copy_assignable_v<atomic_flag>);
static_assert(is_nothrow_default_constructible_v<atomic_flag>);

constinit atomic_flag initialized = ATOMIC_FLAG_INIT;

TEST_CASE("atomic_flag members") {
    CHECK(!initialized.test());
    atomic_flag flag;
    CHECK(!flag.test(memory_order_relaxed));
    CHECK(!flag.test_and_set());
    CHECK(flag.test_and_set(memory_order_acquire));
    CHECK(flag.test());
    flag.wait(false);
    flag.clear(memory_order_release);
    flag.wait(true, memory_order_acquire);
    flag.notify_one();
    flag.notify_all();
    volatile atomic_flag v;
    CHECK(!v.test_and_set());
    CHECK(v.test());
    v.wait(false);
    v.clear();
    v.notify_one();
    v.notify_all();
}

template <typename Flag> void non_member_functions(Flag *flag) {
    CHECK(!atomic_flag_test_and_set(flag));
    CHECK(atomic_flag_test_and_set_explicit(flag, memory_order_acq_rel));
    CHECK(atomic_flag_test(flag));
    atomic_flag_wait(flag, false);
    atomic_flag_wait_explicit(flag, false, memory_order_acquire);
    atomic_flag_clear(flag);
    CHECK(!atomic_flag_test_explicit(flag, memory_order_relaxed));
    atomic_flag_test_and_set(flag);
    atomic_flag_clear_explicit(flag, memory_order_release);
    CHECK(!atomic_flag_test(static_cast<const Flag *>(flag)));
    atomic_flag_notify_one(flag);
    atomic_flag_notify_all(flag);
}

TEST_CASE("atomic_flag non-member functions") {
    atomic_flag flag;
    non_member_functions(&flag);
    volatile atomic_flag v;
    non_member_functions(&v);
}

#ifdef ETL_TEST_THREADS
namespace {

atomic<int> request{0};
atomic<int> reply{0};
atomic_flag lock;
long counter = 0;
atomic<long> sum{0};
atomic<double> total{0};

void *worker(void *) {
    request.wait(0);
    reply.store(request.load() + 1);
    reply.notify_all();
    for (int i = 0; i < 20000; ++i) {
        while (lock.test_and_set(memory_order_acquire)) {
            lock.wait(true, memory_order_relaxed);
        }
        ++counter;
        lock.clear(memory_order_release);
        lock.notify_one();
        sum.fetch_add(1, memory_order_relaxed);
        total += 1;
    }
    return nullptr;
}

} // namespace

TEST_CASE("two threads: wait, notify, mutual exclusion and read-modify-write") {
    pthread_t first;
    CHECK_EQ(pthread_create(&first, nullptr, worker, nullptr), 0);
    request.store(1);
    request.notify_all();
    reply.wait(0);
    CHECK_EQ(reply.load(), 2);
    pthread_t second;
    CHECK_EQ(pthread_create(&second, nullptr, worker, nullptr), 0);
    pthread_join(first, nullptr);
    pthread_join(second, nullptr);
    CHECK_EQ(counter, 40000);
    CHECK_EQ(sum.load(), 40000);
    CHECK(total.load() == 40000);
}
#endif
