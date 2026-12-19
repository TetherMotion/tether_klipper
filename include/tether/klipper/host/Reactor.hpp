#pragma once

/**
 * @file Reactor.hpp
 * @brief Klipper master event reactor (timers, callbacks, fds, coroutine sync).
 *
 * Native C++ port of upstream klippy/reactor.py (SelectReactor/PollReactor
 * semantics) for the master Klipper compatibility layer. All callbacks run on
 * the reactor thread; cross-thread entry points are post(),
 * registerAsyncCallback() and Completion<T>::complete().
 */

#include <chrono>
#include <cstdint>
#include <coroutine>
#include <deque>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace tether::klipper::host {

class ReactorError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

struct TimerState;
struct FdState;

class Reactor;

/// Opaque timer registration handle. Copying shares the registration.
using TimerHandle = std::shared_ptr<TimerState>;

/// Opaque file-descriptor registration handle.
using FdHandle = std::shared_ptr<FdState>;

/**
 * Waiter slot tying a suspended coroutine handle to its awaiter object's
 * lifetime.  Waiter lists hold weak_ptrs to these slots: the awaiter
 * (a frame-local Completion/LockOperation/CallbackHandle or a temporary
 * materialized for the co_await expression) owns the slot, so when the
 * awaiting coroutine's frame is destroyed the slot is freed and the
 * stale handle is skipped instead of resumed.  This also covers the
 * window between complete()/fire() and the posted resume running.
 */
struct WaiterSlot {
    std::coroutine_handle<> handle;
};
using WaiterList = std::vector<std::weak_ptr<WaiterSlot>>;

/**
 * Awaitable one-shot callback registration returned by
 * Reactor::registerCallback() / Reactor::registerAsyncCallback().
 * test() reports whether the callback has fired; co_await suspends the
 * current coroutine until it does (resumed on the reactor thread).
 */
class CallbackHandle {
    struct State;

public:
    CallbackHandle() = default;

    bool test() const;
    explicit operator bool() const { return test(); }

    class Awaiter {
    public:
        explicit Awaiter(const CallbackHandle& handle) : m_state(handle.m_state) {}
        bool await_ready() const;
        bool await_suspend(std::coroutine_handle<> handle);
        void await_resume() const noexcept {}

    private:
        std::shared_ptr<State> m_state;
        std::shared_ptr<WaiterSlot> m_slot;
    };

    Awaiter operator co_await() const { return Awaiter(*this); }

    CallbackHandle(const CallbackHandle&) = default;
    CallbackHandle& operator=(const CallbackHandle&) = default;
    CallbackHandle(CallbackHandle&&) noexcept = default;
    CallbackHandle& operator=(CallbackHandle&&) noexcept = default;

private:
    std::shared_ptr<State> m_state;

    explicit CallbackHandle(std::shared_ptr<State> state) : m_state(std::move(state)) {}
    /// Mark fired and schedule waiter resumes on the reactor thread.
    /// Reactor-only (friend).
    void fire(Reactor& reactor);
    friend class Reactor;
};

/**
 * Cooperative FIFO mutex for coroutines running on the reactor thread.
 * Acquire with `auto guard = co_await mutex.lock();`; the guard releases the
 * mutex on destruction and hands ownership to the longest-waiting coroutine.
 */
class ReactorMutex {
    struct State;

public:
    ReactorMutex() = default;

    class Guard {
    public:
        Guard() = default;
        ~Guard();
        Guard(Guard&& other) noexcept;
        Guard& operator=(Guard&& other) noexcept;
        Guard(const Guard&) = delete;
        Guard& operator=(const Guard&) = delete;

        explicit operator bool() const { return m_state != nullptr; }

    private:
        std::shared_ptr<State> m_state;
        explicit Guard(std::shared_ptr<State> state) : m_state(std::move(state)) {}
        void release();
        friend class ReactorMutex;
    };

    /// Awaitable lock acquisition; await_resume() yields the Guard.
    class LockOperation {
    public:
        bool await_ready();
        bool await_suspend(std::coroutine_handle<> handle);
        Guard await_resume();

    private:
        friend class ReactorMutex;
        explicit LockOperation(std::shared_ptr<State> state) : m_state(std::move(state)) {}
        LockOperation(const LockOperation&) = delete;
        LockOperation& operator=(const LockOperation&) = delete;
        LockOperation(LockOperation&&) = default;
        LockOperation& operator=(LockOperation&&) = default;
        std::shared_ptr<State> m_state;
        /// Waiter slot owned while suspended; freed with the coroutine
        /// frame so dead waiters are skipped on handoff.
        std::shared_ptr<WaiterSlot> m_slot;
    };

    LockOperation lock() { return LockOperation(m_state); }

    /**
     * Non-suspending acquire for synchronous contexts that cannot
     * co_await (e.g. webhooks endpoint callbacks, which upstream runs
     * under `with gcode.get_mutex()`). Returns an empty optional when
     * the mutex is held; callers must not busy-wait on the reactor
     * thread (a held mutex implies a suspended coroutine that only the
     * reactor can resume).
     */
    std::optional<Guard> tryLock();

    /// True while the mutex is held.
    bool test() const;

private:
    std::shared_ptr<State> m_state;
    explicit ReactorMutex(std::shared_ptr<State> state) : m_state(std::move(state)) {}
    friend class Reactor;
};

/**
 * RAII guard returned by Reactor::assertNoPause(). While held, any attempt
 * to yield the reactor (coroutine suspension, mutex wait, pause()) raises
 * ReactorError, matching upstream ReactorPreventPause.
 */
class ReactorPreventPause {
public:
    ReactorPreventPause() = default;
    ~ReactorPreventPause();
    ReactorPreventPause(ReactorPreventPause&& other) noexcept;
    ReactorPreventPause& operator=(ReactorPreventPause&& other) noexcept;
    ReactorPreventPause(const ReactorPreventPause&) = delete;
    ReactorPreventPause& operator=(const ReactorPreventPause&) = delete;

private:
    Reactor* m_reactor = nullptr;
    explicit ReactorPreventPause(Reactor* reactor);
    friend class Reactor;
};

class Reactor {
public:
    static constexpr double NOW = 0.0;
    static constexpr double NEVER = 9999999999999999.0;

    /// Timer callback: return the next waketime, or NEVER for one-shot.
    using TimerCallback = std::function<double(double eventtime)>;
    /// Reactor-thread callback invoked with the current eventtime.
    using Callback = std::function<void(double eventtime)>;
    /// Invoked when a reactor callback throws. Default records the exception
    /// and stops the reactor.
    using ErrorHandler = std::function<void(std::exception_ptr)>;

    Reactor();
    ~Reactor();

    Reactor(const Reactor&) = delete;
    Reactor& operator=(const Reactor&) = delete;

    /// Seconds on the reactor's monotonic clock (upstream chelper monotonic).
    double monotonic() const;

    // -- Timers -----------------------------------------------------------
    TimerHandle registerTimer(TimerCallback cb, double waketime = NEVER);
    void updateTimer(TimerHandle handle, double waketime);
    void unregisterTimer(TimerHandle handle);

    // -- Callbacks --------------------------------------------------------
    /// One-shot callback scheduled at NOW; returns an awaitable handle.
    CallbackHandle registerCallback(Callback cb);
    /// Cross-thread one-shot callback scheduled at NOW.
    CallbackHandle registerAsyncCallback(Callback cb);
    /// Cross-thread fire-and-forget callback.
    void post(std::function<void()> fn);

    // -- File descriptors ---------------------------------------------------
    /// Level-triggered fd registration. readCb fires on POLLIN/POLLHUP/POLLERR,
    /// writeCb on POLLOUT. Partial reads/writes are handled by re-polling.
    FdHandle registerFd(int fd, Callback readCb, Callback writeCb = {});
    void unregisterFd(FdHandle handle);
    void setFdWake(FdHandle handle, bool readWake, bool writeWake);

    // -- Execution ----------------------------------------------------------
    /// Synchronous test helper: dispatch timers/callbacks/fds until the
    /// monotonic clock reaches waketime. Must not be called while run() is
    /// active or from a non-reactor thread concurrently with run().
    void pause(double waketime);
    /// Run the dispatch loop until stop() is called. Returns 0.
    int run();
    void stop();

    // -- Coroutine support --------------------------------------------------
    ReactorMutex mutex();
    ReactorPreventPause assertNoPause();
    /// True while any assertNoPause() guard is alive. Yield points
    /// (mutex lock waits, callback/completion waits, pause()) throw
    /// ReactorError when this is set, matching upstream _prevent_pause.
    bool pausePrevented() const;

    /// Replace the exception handler invoked when a callback throws.
    void setErrorHandler(ErrorHandler handler);
    /// The exception that stopped the reactor, if any.
    std::exception_ptr lastError() const;
    /**
     * Route an exception captured by an uncaught coroutine (Task) to the
     * reactor error path, matching upstream greenlet exceptions reaching
     * the reactor run loop. Deferred through the async queue because the
     * coroutine frame is still unwinding when unhandled_exception runs.
     */
    void reportTaskError(std::exception_ptr ep);

private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;

    void ensurePipe();
    bool dispatchCycle(int timeoutMs);
    void drainAsyncQueue();
    void reportError(std::exception_ptr ep);
    void wakeLoop();

    friend class CallbackHandle;
    friend class ReactorMutex;
    friend class ReactorPreventPause;
};

} // namespace tether::klipper::host
