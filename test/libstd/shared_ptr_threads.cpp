// The reference counts are shared safely between execution agents
#include "../libstd_harness/harness.h"

#include <memory>
#include <pthread.h>

namespace {
std::shared_ptr<int> owner;
std::weak_ptr<int> observer;

void *churn(void *) {
    for (int i = 0; i < 20000; ++i) {
        std::shared_ptr<int> copy = owner;
        std::weak_ptr<int> weak = copy;
        std::shared_ptr<int> locked = observer.lock();
        if (!locked || !weak.lock() || *copy != 5)
            __builtin_trap();
    }
    return nullptr;
}
} // namespace

TEST_CASE("shared_ptr counts stay exact across threads", "[libstd][shared]") {
    owner = std::make_shared<int>(5);
    observer = owner;
    pthread_t threads[4];
    for (auto &thread : threads)
        CHECK_EQ(pthread_create(&thread, nullptr, churn, nullptr), 0);
    for (auto &thread : threads)
        pthread_join(thread, nullptr);
    CHECK_EQ(owner.use_count(), 1);
    owner.reset();
    CHECK(observer.expired());
}
