#pragma once

/**
 * @file ReactorTask.hpp
 * @brief C++20 coroutine support for the master reactor.
 *
 * Completion<T> is the awaitable counterpart of upstream ReactorCompletion;
 * Task<T> is a coroutine return type that captures exceptions and can be
 * awaited by another reactor coroutine. All suspension/resumption happens on
 * the reactor thread.
 */

#include "Reactor.hpp"

#include <cstdio>
#include <cstdlib>
#include <exception>
#include <mutex>
#include <optional>
#include <string>
#include <type_traits>
#include <utility>

namespace tether::klipper::host {

namespace detail {

/// Reactor currently dispatching on this thread. Set by dispatchCycle for
/// the duration of callback/timer/fd/posted work so coroutine promises can
/// route uncaught task exceptions to the reactor error path (upstream
/// greenlet exceptions propagate to the reactor run loop the same way).
inline thread_local Reactor* t_currentReactor = nullptr;

} // namespace detail

/**
 * One-shot result cell. complete() is safe to call from any thread; waiters
 * are resumed on the reactor thread. Mirrors upstream ReactorCompletion.
 *
 * Deliberate mapping vs upstream ReactorCompletion.wait(waketime,
 * waketime_result): there is no generic timeout await. Upstream's only two
 * timeout consumers are covered by dedicated mechanisms instead — MCU
 * command retry deadlines live in McuSerial's ResponseWaiter retry timer
 * (upstream mcu.py `completion.wait(query_time + RETRY_TIME)`), and the
 * serial identify deadline is kIdentifyTimeout in McuSerial (upstream
 * serialhdl.py `completion.wait(now + 5.)`). Callers needing a deadline
 * race should co_await a Completion against reactorSleep and pick the
 * first finisher.
 */
template<typename T>
class Completion {
    struct State;

public:
    explicit Completion(Reactor& reactor)
        : m_reactor(&reactor), m_state(std::make_shared<State>()) {}
    Completion(Reactor& reactor, T value)
        : m_reactor(&reactor), m_state(std::make_shared<State>())
    {
        complete(std::move(value));
    }

    // Copies share the result state. Each co_await creates its own
    // frame-owned waiter slot, so multiple coroutines can wait on one
    // completion object as upstream permits.
    Completion(const Completion&) = default;
    Completion& operator=(const Completion&) = default;
    Completion(Completion&&) noexcept = default;
    Completion& operator=(Completion&&) noexcept = default;

    /// True once complete() has been called.
    bool test() const
    {
        std::lock_guard<std::mutex> lock(m_state->mutex);
        return m_state->ready;
    }

    /// Store the result and resume all waiters on the reactor thread.
    /// Safe from any thread.
    void complete(T value) const
    {
        WaiterList waiters;
        {
            std::lock_guard<std::mutex> lock(m_state->mutex);
            if (m_state->ready)
                return;
            m_state->ready = true;
            m_state->value = std::move(value);
            waiters = std::move(m_state->waiters);
            m_state->waiters.clear();
        }
        resumeWaiters(std::move(waiters));
    }

    class Awaiter {
    public:
        explicit Awaiter(const Completion& completion)
            : m_reactor(completion.m_reactor), m_state(completion.m_state) {}

        bool await_ready() const
        {
            std::lock_guard<std::mutex> lock(m_state->mutex);
            return m_state->ready;
        }
        bool await_suspend(std::coroutine_handle<> handle)
        {
            std::lock_guard<std::mutex> lock(m_state->mutex);
            if (m_state->ready)
                return false;
            if (m_reactor && m_reactor->pausePrevented())
                throw ReactorError("Internal error - reactor pause disabled");
            m_slot = std::make_shared<WaiterSlot>(WaiterSlot{handle});
            m_state->waiters.push_back(m_slot);
            return true;
        }
        T await_resume()
        {
            std::lock_guard<std::mutex> lock(m_state->mutex);
            if constexpr (std::is_copy_constructible_v<T>)
                return *m_state->value;
            else
                return std::move(*m_state->value);
        }

    private:
        Reactor* m_reactor;
        std::shared_ptr<State> m_state;
        std::shared_ptr<WaiterSlot> m_slot;
    };

    Awaiter operator co_await() const { return Awaiter(*this); }

    /// Direct result access for callers that already know the completion
    /// is ready (test/query helpers). Uses the same copy/move policy as
    /// the awaiter.
    T await_resume()
    {
        std::lock_guard<std::mutex> lock(m_state->mutex);
        if constexpr (std::is_copy_constructible_v<T>)
            return *m_state->value;
        else
            return std::move(*m_state->value);
    }

private:
    struct State {
        std::mutex mutex;
        bool ready = false;
        std::optional<T> value;
        WaiterList waiters;
    };

    void resumeWaiters(WaiterList waiters) const
    {
        if (waiters.empty() || !m_reactor)
            return;
        m_reactor->post([waiters = std::move(waiters)]() mutable {
            for (auto& w : waiters)
                if (auto s = w.lock())
                    s->handle.resume();
        });
    }

    Reactor* m_reactor = nullptr;
    std::shared_ptr<State> m_state;
};

template<>
class Completion<void> {
    struct State;

public:
    explicit Completion(Reactor& reactor)
        : m_reactor(&reactor), m_state(std::make_shared<State>()) {}

    Completion(const Completion&) = default;
    Completion& operator=(const Completion&) = default;
    Completion(Completion&&) noexcept = default;
    Completion& operator=(Completion&&) noexcept = default;

    bool test() const
    {
        std::lock_guard<std::mutex> lock(m_state->mutex);
        return m_state->ready;
    }

    void complete() const
    {
        WaiterList waiters;
        {
            std::lock_guard<std::mutex> lock(m_state->mutex);
            if (m_state->ready)
                return;
            m_state->ready = true;
            waiters = std::move(m_state->waiters);
            m_state->waiters.clear();
        }
        resumeWaiters(std::move(waiters));
    }

    class Awaiter {
    public:
        explicit Awaiter(const Completion& completion)
            : m_reactor(completion.m_reactor), m_state(completion.m_state) {}

        bool await_ready() const
        {
            std::lock_guard<std::mutex> lock(m_state->mutex);
            return m_state->ready;
        }
        bool await_suspend(std::coroutine_handle<> handle)
        {
            std::lock_guard<std::mutex> lock(m_state->mutex);
            if (m_state->ready)
                return false;
            if (m_reactor && m_reactor->pausePrevented())
                throw ReactorError("Internal error - reactor pause disabled");
            m_slot = std::make_shared<WaiterSlot>(WaiterSlot{handle});
            m_state->waiters.push_back(m_slot);
            return true;
        }
        void await_resume() const noexcept {}

    private:
        Reactor* m_reactor;
        std::shared_ptr<State> m_state;
        std::shared_ptr<WaiterSlot> m_slot;
    };

    Awaiter operator co_await() const { return Awaiter(*this); }

    void await_resume() const noexcept {}

private:
    struct State {
        std::mutex mutex;
        bool ready = false;
        WaiterList waiters;
    };

    void resumeWaiters(WaiterList waiters) const
    {
        if (waiters.empty() || !m_reactor)
            return;
        m_reactor->post([waiters = std::move(waiters)]() mutable {
            for (auto& w : waiters)
                if (auto s = w.lock())
                    s->handle.resume();
        });
    }

    Reactor* m_reactor = nullptr;
    std::shared_ptr<State> m_state;
};

/**
 * Coroutine return object. Exceptions are captured in the promise and
 * rethrown to whoever co_awaits the task. Dropping a suspended Task destroys
 * the coroutine; use detach() for fire-and-forget work that must outlive
 * the returned object.
 */
template<typename T>
struct Task {
    struct promise_type {
        std::optional<T> value;
        std::exception_ptr error;
        std::coroutine_handle<> waiter;

        Task get_return_object()
        {
            return Task{std::coroutine_handle<promise_type>::from_promise(*this)};
        }
        std::suspend_never initial_suspend() { return {}; }

        struct FinalAwaiter {
            promise_type* p;
            bool await_ready() noexcept { return false; }
            void await_suspend(std::coroutine_handle<>) noexcept
            {
                if (p->waiter)
                {
                    auto w = p->waiter;
                    p->waiter = nullptr;
                    w.resume();
                }
            }
            void await_resume() noexcept {}
        };
        FinalAwaiter final_suspend() noexcept { return FinalAwaiter{this}; }

        void return_value(T v) { value = std::move(v); }
        void unhandled_exception()
        {
            error = std::current_exception();
            // Detached (unawaited) tasks have no coroutine to propagate
            // to; route the error to the reactor like an upstream greenlet
            // throw reaching the run loop. Awaited tasks skip this: the
            // exception rethrows into the awaiter, which reports here only
            // if it goes uncaught.
            if (waiter == nullptr)
                if (auto* r = detail::t_currentReactor)
                    r->reportTaskError(error);
            if (std::getenv("HOMING_DEBUG"))
                std::fprintf(stderr,
                             "[task] unhandled_exception captured\n");
        }
    };

    using Handle = std::coroutine_handle<promise_type>;

    Task() = default;
    explicit Task(Handle handle) : m_handle(handle) {}
    Task(Task&& other) noexcept : m_handle(std::exchange(other.m_handle, {})) {}
    Task& operator=(Task&& other) noexcept
    {
        if (this != &other)
        {
            destroy();
            m_handle = std::exchange(other.m_handle, {});
        }
        return *this;
    }
    Task(const Task&) = delete;
    Task& operator=(const Task&) = delete;
    ~Task() { destroy(); }

    /// Release ownership without destroying a suspended coroutine.
    void detach() { m_handle = nullptr; }

    bool done() const { return !m_handle || m_handle.done(); }

    // Awaitable: co_await task yields T or rethrows the captured exception.
    bool await_ready() const { return done(); }
    bool await_suspend(std::coroutine_handle<> handle)
    {
        if (m_handle && !m_handle.done())
        {
            m_handle.promise().waiter = handle;
            return true;
        }
        return false;
    }
    T await_resume()
    {
        if (!m_handle)
            throw ReactorError("klipper master: awaiting an empty Task");
        if (m_handle.promise().error)
            std::rethrow_exception(m_handle.promise().error);
        return std::move(*m_handle.promise().value);
    }

private:
    void destroy()
    {
        if (m_handle)
        {
            if (std::getenv("HOMING_DEBUG") && !m_handle.done())
                std::fprintf(stderr,
                             "[task] destroying suspended coroutine %p\n",
                             (void*)m_handle.address());
            m_handle.destroy();
            m_handle = nullptr;
        }
    }

    Handle m_handle{};
};

template<>
struct Task<void> {
    struct promise_type {
        std::exception_ptr error;
        std::coroutine_handle<> waiter;

        Task get_return_object()
        {
            return Task{std::coroutine_handle<promise_type>::from_promise(*this)};
        }
        std::suspend_never initial_suspend() { return {}; }

        struct FinalAwaiter {
            promise_type* p;
            bool await_ready() noexcept { return false; }
            void await_suspend(std::coroutine_handle<>) noexcept
            {
                if (p->waiter)
                {
                    auto w = p->waiter;
                    p->waiter = nullptr;
                    w.resume();
                }
            }
            void await_resume() noexcept {}
        };
        FinalAwaiter final_suspend() noexcept { return FinalAwaiter{this}; }

        void return_void() {}
        void unhandled_exception()
        {
            error = std::current_exception();
            if (waiter == nullptr)
                if (auto* r = detail::t_currentReactor)
                    r->reportTaskError(error);
            if (std::getenv("HOMING_DEBUG")) {
                try {
                    std::rethrow_exception(error);
                } catch (const std::exception& e) {
                    std::fprintf(stderr,
                                 "[task<void>] unhandled_exception: %s\n",
                                 e.what());
                } catch (...) {
                    std::fprintf(stderr,
                                 "[task<void>] unhandled_exception captured\n");
                }
            }
        }
    };

    using Handle = std::coroutine_handle<promise_type>;

    Task() = default;
    explicit Task(Handle handle) : m_handle(handle) {}
    Task(Task&& other) noexcept : m_handle(std::exchange(other.m_handle, {})) {}
    Task& operator=(Task&& other) noexcept
    {
        if (this != &other)
        {
            destroy();
            m_handle = std::exchange(other.m_handle, {});
        }
        return *this;
    }
    Task(const Task&) = delete;
    Task& operator=(const Task&) = delete;
    ~Task() { destroy(); }

    void detach() { m_handle = nullptr; }

    bool done() const { return !m_handle || m_handle.done(); }

    bool await_ready() const { return done(); }
    bool await_suspend(std::coroutine_handle<> handle)
    {
        if (m_handle && !m_handle.done())
        {
            m_handle.promise().waiter = handle;
            return true;
        }
        return false;
    }
    void await_resume()
    {
        if (!m_handle)
            throw ReactorError("klipper master: awaiting an empty Task");
        if (m_handle.promise().error)
            std::rethrow_exception(m_handle.promise().error);
    }

private:
    void destroy()
    {
        if (m_handle)
        {
            if (std::getenv("HOMING_DEBUG") && !m_handle.done())
                std::fprintf(stderr,
                             "[task<void>] destroying suspended"
                             " coroutine %p\n",
                             (void*)m_handle.address());
            m_handle.destroy();
            m_handle = nullptr;
        }
    }

    Handle m_handle{};
};

namespace detail {

/// Installed by the host gcode layer; runs macro/script text as a Task.
extern std::function<Task<void>(std::string)> g_scriptRunner;

} // namespace detail

/// Register the coroutine factory used by runScript(). Master gcode installs
/// the real macro dispatcher here.
void setScriptRunner(std::function<Task<void>(std::string)> runner);

/// Upstream klippy `gcode.run_script` equivalent: render+dispatch script text
/// as a reactor coroutine.
Task<void> runScript(std::string script);

///
/// Coroutine delay equivalent to upstream `reactor.pause(delay)` /
/// `await reactor.sleep(delay)`: suspends the current coroutine until
/// `seconds` of reactor monotonic time have elapsed.
///
Task<void> reactorSleep(Reactor& reactor, double seconds);

} // namespace tether::klipper::host
