// <coroutine> ([coroutine.syn])
#include "../libstd_harness/harness.h"

#include <coroutine>

static_assert(__cpp_lib_coroutine == 201902L);

struct Task {
    struct promise_type {
        int value = 0;
        Task get_return_object() { return {std::coroutine_handle<promise_type>::from_promise(*this)}; }
        std::suspend_always initial_suspend() noexcept { return {}; }
        std::suspend_always final_suspend() noexcept { return {}; }
        std::suspend_never yield_value(int v) noexcept {
            value = v;
            return {};
        }
        void return_value(int v) noexcept { value = v; }
        void unhandled_exception() noexcept {}
    };
    std::coroutine_handle<promise_type> handle;
};

static Task counter() {
    co_yield 1;
    co_await std::suspend_always{};
    co_return 2;
}

using handle = std::coroutine_handle<>;
using typed = std::coroutine_handle<Task::promise_type>;
using noop = std::noop_coroutine_handle;

template <typename R>
concept has_promise_type = requires { typename std::coroutine_traits<R>::promise_type; };
static_assert(__is_same(std::coroutine_traits<Task, int>::promise_type, Task::promise_type));
static_assert(!has_promise_type<int>);

static_assert(!handle() && !handle(nullptr) && !typed() && handle().address() == nullptr);
static_assert(handle() == typed() && (handle() <=> handle()) == std::strong_ordering::equal);
static_assert(!handle::from_address(nullptr));
static_assert(noexcept(handle() == handle()) && noexcept(handle() <=> handle()));
static_assert(__is_convertible(typed, handle) && __is_convertible(noop, handle));
static_assert(__is_same(noop, std::coroutine_handle<std::noop_coroutine_promise>));
static_assert(!__is_constructible(noop));
static_assert(noexcept(std::noop_coroutine()) && noexcept(std::noop_coroutine().resume()));

static_assert(std::suspend_never().await_ready() && !std::suspend_always().await_ready());
static_assert((std::suspend_always().await_suspend(handle()), std::suspend_never().await_resume(), true));
static_assert(noexcept(std::suspend_always().await_suspend(handle())));

TEST_CASE("a coroutine is resumed through its handle", "[libstd][support]") {
    Task task = counter();
    const handle erased = task.handle;
    CHECK(static_cast<bool>(erased));
    CHECK(erased == task.handle);
    CHECK(typed::from_address(erased.address()) == task.handle);
    CHECK(&typed::from_promise(task.handle.promise()).promise() == &task.handle.promise());
    const std::hash<typed> hashTyped;
    const std::hash<typed> again;
    CHECK_EQ(hashTyped(task.handle), again(task.handle));
    CHECK_EQ(std::hash<handle>()(erased), std::hash<handle>()(task.handle));
    CHECK(!erased.done());
    erased.resume();
    CHECK_EQ(task.handle.promise().value, 1);
    task.handle();
    CHECK(task.handle.done());
    CHECK_EQ(task.handle.promise().value, 2);
    erased.destroy();
    task.handle = nullptr;
    CHECK(!task.handle);
}

TEST_CASE("the no-op coroutine never completes", "[libstd][support]") {
    const noop nothing = std::noop_coroutine();
    const handle erased = nothing;
    CHECK(static_cast<bool>(nothing));
    CHECK(nothing.address() != nullptr);
    CHECK(erased.address() == nothing.address());
    CHECK(!nothing.done());
    CHECK(!erased.done());
    nothing();
    erased.resume();
    erased.destroy();
    CHECK(!erased.done());
    static_cast<void>(nothing.promise());
}
