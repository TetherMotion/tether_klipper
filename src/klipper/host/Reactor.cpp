/**
 * @file Reactor.cpp
 * @brief Master reactor implementation (port of upstream klippy/reactor.py).
 */

#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/ReactorTask.hpp"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <fcntl.h>
#include <mutex>
#include <poll.h>
#include <thread>
#include <unistd.h>
#include <utility>

namespace tether::klipper::host {

// -- Internal state ---------------------------------------------------------

struct TimerState {
    Reactor::TimerCallback callback;
    double waketime = Reactor::NEVER;
    bool running = false;
};

struct FdState {
    int fd = -1;
    Reactor::Callback readCb;
    Reactor::Callback writeCb;
    bool readWake = true;
    bool writeWake = false;
};

struct CallbackHandle::State {
    std::mutex mutex;
    bool fired = false;
    Reactor* reactor = nullptr;
    WaiterList waiters;
};

struct ReactorMutex::State {
    std::mutex mutex;
    bool locked = false;
    std::deque<std::weak_ptr<WaiterSlot>> waiters;
    Reactor* reactor = nullptr;
};

struct Reactor::Impl {
    // Timers (registration order preserved like upstream _timers list)
    std::vector<TimerHandle> timers;
    double nextTimer = Reactor::NEVER;

    // Async queue + wake pipe (cross-thread posts/callbacks/completions)
    std::mutex asyncMutex;
    std::deque<std::function<void()>> asyncQueue;
    int pipeReadFd = -1;
    int pipeWriteFd = -1;

    // Registered user fds keyed by fd number
    std::unordered_map<int, FdHandle> fds;

    // Shared coroutine mutex state (created lazily by mutex())
    std::shared_ptr<void> mutexState;

    // Run state
    std::atomic<bool> process{false};
    std::atomic<bool> fatalStop{false};
    std::exception_ptr fatalError;
    ErrorHandler errorHandler;
    int preventPauseCount = 0;
    bool dispatching = false;
};

namespace {

double nowSeconds()
{
    return std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

void setNonBlocking(int fd)
{
    int flags = fcntl(fd, F_GETFL, 0);
    if (flags >= 0)
        fcntl(fd, F_SETFL, flags | O_NONBLOCK);
}

/// Build the pollfd set for one dispatch iteration: user fds plus the
/// internal async-wake pipe.
std::vector<pollfd> buildPollSet(const std::unordered_map<int, FdHandle>& fds,
                                 int pipeReadFd)
{
    std::vector<pollfd> out;
    out.reserve(fds.size() + 1);
    for (const auto& [fd, state] : fds)
    {
        if (state->readWake)
            out.push_back({fd, POLLIN, 0});
        if (state->writeWake)
        {
            auto it = std::find_if(out.begin(), out.end(),
                                   [fd](const pollfd& p) { return p.fd == fd; });
            if (it != out.end())
                it->events |= POLLOUT;
            else
                out.push_back({fd, POLLOUT, 0});
        }
    }
    if (pipeReadFd >= 0)
        out.push_back({pipeReadFd, POLLIN, 0});
    return out;
}

/// Upstream _calc_sleep_time equivalent (without the idle notifier):
/// clamp(next_timer - eventtime, 1ms, 1s); zero while busy-draining.
int pollTimeoutMs(double nextTimer, double eventtime, bool busy)
{
    if (busy)
        return 0;
    if (nextTimer == Reactor::NEVER)
        return 1000;
    double dt = nextTimer - eventtime;
    if (dt <= 0.)
        return 1;
    long ms = static_cast<long>(std::ceil(dt * 1000.));
    return static_cast<int>(std::max(1L, std::min(1000L, ms)));
}

void sleepMs(int ms)
{
    struct timespec ts{ms / 1000, (ms % 1000) * 1000000L};
    nanosleep(&ts, nullptr);
}

} // namespace

// -- Reactor -----------------------------------------------------------------

Reactor::Reactor() : m_impl(std::make_unique<Impl>()) {}

Reactor::~Reactor()
{
    m_impl->process = false;
    wakeLoop();
    if (m_impl->pipeReadFd >= 0)
        ::close(m_impl->pipeReadFd);
    if (m_impl->pipeWriteFd >= 0)
        ::close(m_impl->pipeWriteFd);
}

double Reactor::monotonic() const
{
    return nowSeconds();
}

void Reactor::ensurePipe()
{
    if (m_impl->pipeReadFd >= 0)
        return;
    int fds[2];
    if (::pipe(fds) != 0)
        return;
    m_impl->pipeReadFd = fds[0];
    m_impl->pipeWriteFd = fds[1];
    setNonBlocking(m_impl->pipeReadFd);
    setNonBlocking(m_impl->pipeWriteFd);
}

// -- Timers ------------------------------------------------------------------

TimerHandle Reactor::registerTimer(TimerCallback cb, double waketime)
{
    auto state = std::make_shared<TimerState>();
    state->callback = std::move(cb);
    state->waketime = waketime;
    m_impl->timers.push_back(state);
    m_impl->nextTimer = std::min(m_impl->nextTimer, waketime);
    return state;
}

void Reactor::updateTimer(TimerHandle handle, double waketime)
{
    if (!handle || handle->running)
        return;
    handle->waketime = waketime;
    m_impl->nextTimer = std::min(m_impl->nextTimer, waketime);
}

void Reactor::unregisterTimer(TimerHandle handle)
{
    if (!handle)
        return;
    handle->waketime = NEVER;
    auto& timers = m_impl->timers;
    timers.erase(std::remove(timers.begin(), timers.end(), handle), timers.end());
    double next = NEVER;
    for (const auto& t : timers)
        next = std::min(next, t->waketime);
    m_impl->nextTimer = next;
}

// -- Callbacks ---------------------------------------------------------------

CallbackHandle Reactor::registerCallback(Callback cb)
{
    auto state = std::make_shared<CallbackHandle::State>();
    state->reactor = this;
    auto handle = CallbackHandle(state);
    auto timer = std::make_shared<TimerState>();
    timer->waketime = NOW;
    timer->callback = [this, timer, handle, cb = std::move(cb)](double eventtime) mutable {
        // One-shot: remove self from the timer list (dispatch iterates a
        // snapshot, so mutating the live vector here is safe).
        unregisterTimer(timer);
        try
        {
            cb(eventtime);
        }
        catch (...)
        {
            reportError(std::current_exception());
        }
        handle.fire(*this);
        return NEVER;
    };
    m_impl->timers.push_back(timer);
    m_impl->nextTimer = std::min(m_impl->nextTimer, NOW);
    return handle;
}

CallbackHandle Reactor::registerAsyncCallback(Callback cb)
{
    auto state = std::make_shared<CallbackHandle::State>();
    state->reactor = this;
    auto handle = CallbackHandle(state);
    post([this, handle, cb = std::move(cb)]() mutable {
        // Runs on the reactor thread inside drainAsyncQueue; registering a
        // NOW timer here lets it fire later in the same dispatch cycle.
        auto timer = std::make_shared<TimerState>();
        timer->waketime = NOW;
        timer->callback = [this, timer, handle, cb = std::move(cb)](double eventtime) mutable {
            unregisterTimer(timer);
            try
            {
                cb(eventtime);
            }
            catch (...)
            {
                reportError(std::current_exception());
            }
            handle.fire(*this);
            return NEVER;
        };
        m_impl->timers.push_back(timer);
        m_impl->nextTimer = std::min(m_impl->nextTimer, NOW);
    });
    return handle;
}

void Reactor::post(std::function<void()> fn)
{
    {
        std::lock_guard<std::mutex> lock(m_impl->asyncMutex);
        m_impl->asyncQueue.push_back(std::move(fn));
    }
    wakeLoop();
}

void Reactor::wakeLoop()
{
    ensurePipe();
    if (m_impl->pipeWriteFd >= 0)
    {
        char b = '.';
        ssize_t ignored = ::write(m_impl->pipeWriteFd, &b, 1);
        (void)ignored;
    }
}

void Reactor::drainAsyncQueue()
{
    std::deque<std::function<void()>> items;
    {
        std::lock_guard<std::mutex> lock(m_impl->asyncMutex);
        items.swap(m_impl->asyncQueue);
    }
    for (auto& fn : items)
    {
        try
        {
            fn();
        }
        catch (...)
        {
            reportError(std::current_exception());
        }
        if (m_impl->fatalStop)
            break;
    }
}

void Reactor::reportError(std::exception_ptr ep)
{
    if (!ep)
        return;
    if (std::getenv("HOMING_DEBUG")) {
        try {
            std::rethrow_exception(ep);
        } catch (const std::exception& e) {
            std::fprintf(stderr, "[reactor] reportError: %s\n",
                         e.what());
        } catch (...) {
            std::fprintf(stderr, "[reactor] reportError: unknown\n");
        }
    }
    {
        std::lock_guard<std::mutex> lock(m_impl->asyncMutex);
        if (!m_impl->fatalError)
            m_impl->fatalError = ep;
    }
    m_impl->fatalStop = true;
    if (m_impl->errorHandler)
    {
        try
        {
            m_impl->errorHandler(ep);
        }
        catch (...)
        {
        }
    }
    stop();
}

void Reactor::reportTaskError(std::exception_ptr ep)
{
    if (!ep)
        return;
    // Defer through the async queue: unhandled_exception runs while the
    // coroutine frame unwinds inside dispatch; reporting synchronously
    // would reenter shutdown handlers mid-unwind.
    post([this, ep = std::move(ep)]() mutable {
        reportError(std::move(ep));
    });
}

void Reactor::setErrorHandler(ErrorHandler handler)
{
    m_impl->errorHandler = std::move(handler);
}

std::exception_ptr Reactor::lastError() const
{
    return m_impl->fatalError;
}

// -- File descriptors ---------------------------------------------------------

FdHandle Reactor::registerFd(int fd, Callback readCb, Callback writeCb)
{
    auto state = std::make_shared<FdState>();
    state->fd = fd;
    state->readCb = std::move(readCb);
    state->writeCb = std::move(writeCb);
    m_impl->fds[fd] = state;
    return state;
}

void Reactor::unregisterFd(FdHandle handle)
{
    if (!handle)
        return;
    auto it = m_impl->fds.find(handle->fd);
    if (it != m_impl->fds.end() && it->second == handle)
        m_impl->fds.erase(it);
}

void Reactor::setFdWake(FdHandle handle, bool readWake, bool writeWake)
{
    if (!handle)
        return;
    handle->readWake = readWake;
    handle->writeWake = writeWake;
}

// -- Dispatch -----------------------------------------------------------------

/// One poll+dispatch cycle. Returns true when any callback ran.
bool Reactor::dispatchCycle(int timeoutMs)
{
    Impl& impl = *m_impl;
    // Mark this thread as the reactor dispatch context so coroutine
    // promises can route uncaught task exceptions to the error path.
    struct ReactorContextGuard {
        Reactor* prev;
        explicit ReactorContextGuard(Reactor* r)
            : prev(detail::t_currentReactor) { detail::t_currentReactor = r; }
        ~ReactorContextGuard() { detail::t_currentReactor = prev; }
    } contextGuard(this);
    auto pollFds = buildPollSet(impl.fds, impl.pipeReadFd);

    if (!pollFds.empty())
    {
        int rc = ::poll(pollFds.data(), pollFds.size(), timeoutMs);
        if (rc < 0 && errno != EINTR)
        {
            reportError(std::make_exception_ptr(ReactorError("reactor poll failed")));
            return false;
        }
    }
    else if (timeoutMs > 0)
    {
        sleepMs(timeoutMs);
    }

    const double now = monotonic();
    bool didWork = false;

    // Async wake pipe -> drain cross-thread queue on the reactor thread.
    for (const auto& p : pollFds)
    {
        if (p.fd == impl.pipeReadFd && (p.revents & (POLLIN | POLLHUP | POLLERR)))
        {
            char buf[256];
            while (::read(impl.pipeReadFd, buf, sizeof(buf)) > 0)
            {
            }
            drainAsyncQueue();
            didWork = true;
        }
    }
    if (impl.fatalStop)
        return didWork;

    // User fd events. Level-triggered poll: partial reads/writes re-fire.
    for (const auto& p : pollFds)
    {
        if (p.fd == impl.pipeReadFd || p.revents == 0)
            continue;
        auto it = impl.fds.find(p.fd);
        if (it == impl.fds.end())
            continue;
        FdHandle state = it->second;
        const bool readable = (p.revents & (POLLIN | POLLHUP | POLLERR)) != 0;
        const bool writable = (p.revents & POLLOUT) != 0;
        if (readable && state->readWake && state->readCb)
        {
            didWork = true;
            try
            {
                state->readCb(now);
            }
            catch (...)
            {
                reportError(std::current_exception());
                return didWork;
            }
        }
        if (impl.fatalStop)
            return didWork;
        if (writable && state->writeWake && state->writeCb)
        {
            didWork = true;
            try
            {
                state->writeCb(now);
            }
            catch (...)
            {
                reportError(std::current_exception());
                return didWork;
            }
        }
        if (impl.fatalStop)
            return didWork;
    }

    // Due timers in registration order (snapshot: callbacks may mutate
    // the live timer list; unregisterTimer marks waketime=NEVER first).
    if (now >= impl.nextTimer)
    {
        didWork = true;
        impl.nextTimer = NEVER;
        auto snapshot = impl.timers;
        for (const auto& t : snapshot)
        {
            if (!t || t->waketime == NEVER || now < t->waketime)
                continue;
            t->waketime = NEVER;
            t->running = true;
            double next;
            try
            {
                next = t->callback(now);
            }
            catch (...)
            {
                t->running = false;
                reportError(std::current_exception());
                return didWork;
            }
            t->running = false;
            t->waketime = next;
            impl.nextTimer = std::min(impl.nextTimer, next);
            if (impl.fatalStop)
                return didWork;
        }
        // Recompute in case unregisterTimer ran during callbacks.
        double next = NEVER;
        for (const auto& t : impl.timers)
            next = std::min(next, t->waketime);
        impl.nextTimer = std::min(impl.nextTimer, next);
    }

    return didWork;
}

// -- Execution ----------------------------------------------------------------

void Reactor::pause(double waketime)
{
    if (m_impl->preventPauseCount > 0)
        throw ReactorError("Internal error - reactor pause disabled");
    if (m_impl->process)
        throw ReactorError("reactor pause() is a synchronous test helper; "
                           "do not call it while run() is active");
    if (m_impl->dispatching)
        throw ReactorError("reactor pause() reentered from a reactor callback");

    ensurePipe();
    m_impl->dispatching = true;
    try
    {
        while (monotonic() < waketime && !m_impl->fatalStop && !m_impl->process)
        {
            double remainMs = std::ceil((waketime - monotonic()) * 1000.);
            int timeoutMs = pollTimeoutMs(m_impl->nextTimer, monotonic(), false);
            timeoutMs = static_cast<int>(std::min<double>(timeoutMs, std::max(1.0, remainMs)));
            dispatchCycle(timeoutMs);
        }
    }
    catch (...)
    {
        m_impl->dispatching = false;
        throw;
    }
    m_impl->dispatching = false;
}

int Reactor::run()
{
    ensurePipe();
    m_impl->process = true;
    m_impl->fatalStop = false;
    m_impl->dispatching = true;

    bool busy = true;
    while (m_impl->process && !m_impl->fatalStop)
    {
        // Mirror upstream _dispatch_loop: zero-timeout polls while busy,
        // bounded sleep otherwise.
        int timeoutMs = busy ? 0 : pollTimeoutMs(m_impl->nextTimer, monotonic(), false);
        busy = dispatchCycle(timeoutMs);
    }
    m_impl->process = false;
    m_impl->dispatching = false;
    return 0;
}

void Reactor::stop()
{
    m_impl->process = false;
    wakeLoop();
}

// -- Coroutine support ---------------------------------------------------------

ReactorMutex Reactor::mutex()
{
    if (!m_impl->mutexState)
        m_impl->mutexState = std::make_shared<ReactorMutex::State>();
    auto state = std::static_pointer_cast<ReactorMutex::State>(m_impl->mutexState);
    state->reactor = this;
    return ReactorMutex(state);
}

ReactorPreventPause Reactor::assertNoPause()
{
    return ReactorPreventPause(this);
}

bool Reactor::pausePrevented() const
{
    return m_impl->preventPauseCount > 0;
}

ReactorPreventPause::ReactorPreventPause(Reactor* reactor) : m_reactor(reactor)
{
    ++m_reactor->m_impl->preventPauseCount;
}

ReactorPreventPause::~ReactorPreventPause()
{
    if (m_reactor)
        --m_reactor->m_impl->preventPauseCount;
}

ReactorPreventPause::ReactorPreventPause(ReactorPreventPause&& other) noexcept
    : m_reactor(std::exchange(other.m_reactor, nullptr))
{
}

ReactorPreventPause& ReactorPreventPause::operator=(ReactorPreventPause&& other) noexcept
{
    if (this != &other)
    {
        if (m_reactor)
            --m_reactor->m_impl->preventPauseCount;
        m_reactor = std::exchange(other.m_reactor, nullptr);
    }
    return *this;
}

// -- CallbackHandle -------------------------------------------------------------

bool CallbackHandle::test() const
{
    if (!m_state)
        return true;
    std::lock_guard<std::mutex> lock(m_state->mutex);
    return m_state->fired;
}

bool CallbackHandle::Awaiter::await_ready() const
{
    if (!m_state)
        return true;
    std::lock_guard<std::mutex> lock(m_state->mutex);
    return m_state->fired;
}

bool CallbackHandle::Awaiter::await_suspend(std::coroutine_handle<> handle)
{
    if (!m_state)
        return false;
    std::lock_guard<std::mutex> lock(m_state->mutex);
    if (m_state->fired)
        return false;
    if (m_state->reactor && m_state->reactor->pausePrevented())
        throw ReactorError("Internal error - reactor pause disabled");
    m_slot = std::make_shared<WaiterSlot>(WaiterSlot{handle});
    m_state->waiters.push_back(m_slot);
    return true;
}

void CallbackHandle::fire(Reactor& reactor)
{
    WaiterList waiters;
    {
        std::lock_guard<std::mutex> lock(m_state->mutex);
        m_state->fired = true;
        waiters = std::move(m_state->waiters);
        m_state->waiters.clear();
    }
    if (!waiters.empty())
    {
        reactor.post([waiters = std::move(waiters)]() mutable {
            for (auto& w : waiters)
                if (auto s = w.lock())
                    s->handle.resume();
        });
    }
}

// -- ReactorMutex ---------------------------------------------------------------

void ReactorMutex::Guard::release()
{
    if (!m_state)
        return;
    std::weak_ptr<WaiterSlot> head;
    {
        std::lock_guard<std::mutex> lock(m_state->mutex);
        // FIFO handoff: skip waiters whose coroutine frame is gone.
        while (!m_state->waiters.empty()) {
            auto cand = m_state->waiters.front();
            m_state->waiters.pop_front();
            if (!cand.expired()) {
                head = std::move(cand);
                break;
            }
        }
        if (head.expired())
            m_state->locked = false;
    }
    if (!head.expired() && m_state->reactor)
        m_state->reactor->post(
            [head]() {
                if (auto s = head.lock())
                    s->handle.resume();
            });
}

ReactorMutex::Guard::~Guard()
{
    release();
}

ReactorMutex::Guard::Guard(ReactorMutex::Guard&& other) noexcept
    : m_state(std::exchange(other.m_state, nullptr))
{
}

ReactorMutex::Guard& ReactorMutex::Guard::operator=(ReactorMutex::Guard&& other) noexcept
{
    if (this != &other)
    {
        release();
        m_state = std::exchange(other.m_state, nullptr);
    }
    return *this;
}

bool ReactorMutex::test() const
{
    if (!m_state)
        return false;
    std::lock_guard<std::mutex> lock(m_state->mutex);
    return m_state->locked;
}

std::optional<ReactorMutex::Guard> ReactorMutex::tryLock()
{
    if (!m_state)
        return Guard{};
    std::lock_guard<std::mutex> lock(m_state->mutex);
    if (m_state->locked)
        return std::nullopt;
    m_state->locked = true;
    return Guard(m_state);
}

bool ReactorMutex::LockOperation::await_ready()
{
    std::lock_guard<std::mutex> lock(m_state->mutex);
    if (!m_state->locked)
    {
        m_state->locked = true;
        return true;
    }
    return false;
}

bool ReactorMutex::LockOperation::await_suspend(std::coroutine_handle<> handle)
{
    std::lock_guard<std::mutex> lock(m_state->mutex);
    if (!m_state->locked)
    {
        // Acquired between await_ready() and await_suspend(): don't suspend.
        m_state->locked = true;
        return false;
    }
    if (m_state->reactor && m_state->reactor->pausePrevented())
        throw ReactorError("Internal error - reactor pause disabled");
    m_slot = std::make_shared<WaiterSlot>(WaiterSlot{handle});
    m_state->waiters.push_back(m_slot);
    return true;
}

ReactorMutex::Guard ReactorMutex::LockOperation::await_resume()
{
    return Guard(m_state);
}

} // namespace tether::klipper::host
