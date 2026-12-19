/**
 * @file test_klipper_master_reactor.cpp
 * @brief Tests for the master reactor (KLIPPY-003).
 *
 * Covers timer ordering/rescheduling/cancellation, cross-thread post and
 * async callbacks, level-triggered fd wakeup with partial-write rearm and
 * unregistration, coroutine Completion/Task waits, FIFO ReactorMutex,
 * noPause violation detection, and exception-to-shutdown handling.
 */

#include <gtest/gtest.h>

#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/ReactorTask.hpp"

#include <atomic>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

namespace tether::klipper::host {
namespace {

/// Advance the reactor's monotonic clock by dispatching real time.
void pump(Reactor& reactor, double seconds)
{
    reactor.pause(reactor.monotonic() + seconds);
}

// -- Coroutine helpers --------------------------------------------------------

/// Suspend on a Completion<int> and record the value.
Task<void> awaitCompletionValue(Reactor& /*reactor*/, Completion<int>& comp,
                                std::vector<int>& out)
{
    int v = co_await comp;
    out.push_back(v);
    co_return;
}

/// Suspend on a Completion<void> and count each independent resumption.
Task<void> awaitCompletionCount(Completion<void>& comp, int& count)
{
    co_await comp;
    ++count;
    co_return;
}

/// Suspend on a callback handle and count each independent resumption.
Task<void> awaitCallbackCount(CallbackHandle& handle, int& count)
{
    co_await handle;
    ++count;
    co_return;
}

/// Hold the mutex across a Completion<void> gate, logging critical-section
/// entry/exit.
Task<void> mutexHolder(ReactorMutex& mutex, Completion<void>& gate,
                       std::vector<std::string>& log)
{
    {
        auto guard = co_await mutex.lock();
        log.push_back("holder-in");
        co_await gate;
        log.push_back("holder-out");
    }
    co_return;
}

/// Briefly take the mutex and log acquisition (FIFO ordering probe).
Task<void> mutexWaiter(ReactorMutex& mutex, int id,
                       std::vector<std::string>& log)
{
    {
        auto guard = co_await mutex.lock();
        log.push_back("waiter" + std::to_string(id));
    }
    co_return;
}

/// Await a Task<void> and record whether it threw ReactorError.
Task<void> scriptErrorChecker(Task<void>* task, bool& caught)
{
    try
    {
        co_await *task;
    }
    catch (const ReactorError&)
    {
        caught = true;
    }
    co_return;
}

/// Attempt a mutex wait while a noPause guard is held; record ReactorError.
Task<void> mutexWaitUnderNoPause(Reactor& reactor, ReactorMutex& mutex,
                                 bool& violated)
{
    auto guard = reactor.assertNoPause();
    try
    {
        auto g = co_await mutex.lock();
        (void)g;
    }
    catch (const ReactorError&)
    {
        violated = true;
    }
    co_return;
}

} // namespace

// -- Timers -------------------------------------------------------------------

TEST(ReactorMasterTest, TimerOrderingAndRegistrationOrder)
{
    Reactor reactor;
    const double base = reactor.monotonic();
    std::vector<std::string> order;

    reactor.registerTimer([&](double) { order.push_back("A"); return Reactor::NEVER; },
                          base + 0.05);
    reactor.registerTimer([&](double) { order.push_back("B"); return Reactor::NEVER; },
                          base + 0.01);
    reactor.registerTimer([&](double) { order.push_back("C"); return Reactor::NEVER; },
                          base + 0.05);

    pump(reactor, 0.12);
    ASSERT_EQ(order.size(), 3u);
    // B has the earliest waketime; A and C share one and fire in
    // registration order, matching upstream _check_timers.
    EXPECT_EQ(order[0], "B");
    EXPECT_EQ(order[1], "A");
    EXPECT_EQ(order[2], "C");
}

TEST(ReactorMasterTest, TimerRescheduleAndCancellation)
{
    Reactor reactor;
    const double base = reactor.monotonic();
    int count = 0;
    bool cancelledRan = false;

    // Periodic-style timer: reschedule twice, then go quiet.
    reactor.registerTimer(
        [&](double eventtime) {
            ++count;
            return count < 3 ? eventtime + 0.02 : Reactor::NEVER;
        },
        base + 0.01);

    // Cancelled before it ever becomes due.
    auto dead = reactor.registerTimer(
        [&](double) { cancelledRan = true; return Reactor::NEVER; }, base + 0.03);
    reactor.unregisterTimer(dead);

    // Rescheduled earlier via updateTimer.
    int early = 0;
    auto movable = reactor.registerTimer(
        [&](double) { ++early; return Reactor::NEVER; }, base + 0.09);
    reactor.updateTimer(movable, base + 0.015);

    pump(reactor, 0.15);
    EXPECT_EQ(count, 3);
    EXPECT_FALSE(cancelledRan);
    EXPECT_EQ(early, 1);
}

// -- Callbacks / post -----------------------------------------------------------

TEST(ReactorMasterTest, PostFromThreadPreservesFifoOrder)
{
    Reactor reactor;
    std::vector<int> seq;

    std::thread producer([&] {
        for (int i = 0; i < 8; ++i)
            reactor.post([&, i] { seq.push_back(i); });
    });
    producer.join();

    pump(reactor, 0.05);
    ASSERT_EQ(seq.size(), 8u);
    for (int i = 0; i < 8; ++i)
        EXPECT_EQ(seq[i], i);
}

TEST(ReactorMasterTest, AsyncCallbackRunsOnReactorThread)
{
    Reactor reactor;
    std::vector<std::string> events;
    std::thread::id reactorThread;

    auto handle = reactor.registerAsyncCallback([&](double) {
        reactorThread = std::this_thread::get_id();
        events.push_back("async");
    });

    pump(reactor, 0.05);
    ASSERT_TRUE(handle.test());
    ASSERT_EQ(events.size(), 1u);
    EXPECT_EQ(events[0], "async");
    EXPECT_EQ(reactorThread, std::this_thread::get_id());
}

TEST(ReactorMasterTest, RegisterCallbackAwaitableFiresOnce)
{
    Reactor reactor;
    int calls = 0;
    auto handle = reactor.registerCallback([&](double) { ++calls; });

    EXPECT_FALSE(handle.test());
    pump(reactor, 0.03);
    EXPECT_TRUE(handle.test());
    EXPECT_EQ(calls, 1);
    // One-shot: further pumping must not refire.
    pump(reactor, 0.03);
    EXPECT_EQ(calls, 1);
}

// -- File descriptors -----------------------------------------------------------

TEST(ReactorMasterTest, FdWriteWakeRearmsAndUnregisterStops)
{
    Reactor reactor;
    int fds[2];
    ASSERT_EQ(pipe(fds), 0);

    int writes = 0;
    FdHandle handle;
    handle = reactor.registerFd(fds[1], {},
                                [&](double) {
                                    ++writes;
                                    // Partial progress: one byte per wake.
                                    char b = 'x';
                                    ssize_t ignored = ::write(fds[1], &b, 1);
                                    (void)ignored;
                                    if (writes >= 3)
                                        reactor.unregisterFd(handle);
                                });
    reactor.setFdWake(handle, false, true);

    pump(reactor, 0.1);
    // Level-triggered POLLOUT re-fires while the pipe stays writable; the
    // callback self-unregisters after three partial writes.
    EXPECT_EQ(writes, 3);

    pump(reactor, 0.05);
    EXPECT_EQ(writes, 3);

    ::close(fds[0]);
    ::close(fds[1]);
}

TEST(ReactorMasterTest, FdReadWakeDeliversPipeData)
{
    Reactor reactor;
    int fds[2];
    ASSERT_EQ(pipe(fds), 0);

    std::string received;
    auto handle = reactor.registerFd(fds[0], [&](double) {
        char buf[64];
        ssize_t n = ::read(fds[0], buf, sizeof(buf));
        if (n > 0)
            received.append(buf, static_cast<size_t>(n));
    });

    const char msg[] = "hello reactor";
    ASSERT_EQ(::write(fds[1], msg, sizeof(msg) - 1),
              static_cast<ssize_t>(sizeof(msg) - 1));

    pump(reactor, 0.05);
    EXPECT_EQ(received, "hello reactor");

    reactor.unregisterFd(handle);
    ::close(fds[0]);
    ::close(fds[1]);
}

// -- Coroutine Completion ---------------------------------------------------------

TEST(ReactorMasterTest, CompletionWaitWakesAcrossThreads)
{
    Reactor reactor;
    Completion<int> comp(reactor);
    std::vector<int> out;
    Task<void> task;

    reactor.registerCallback([&](double) {
        task = awaitCompletionValue(reactor, comp, out);
    });
    pump(reactor, 0.02);

    ASSERT_FALSE(comp.test());
    ASSERT_TRUE(task.done() == false);

    // Complete from a foreign thread: the waiter must resume on the
    // reactor thread during the next pump.
    std::thread completer([&] { comp.complete(42); });
    completer.join();

    pump(reactor, 0.05);
    ASSERT_EQ(out.size(), 1u);
    EXPECT_EQ(out[0], 42);
    EXPECT_TRUE(comp.test());
    EXPECT_TRUE(task.done());
}

TEST(ReactorMasterTest, CompletionValueReadyDoesNotSuspend)
{
    Reactor reactor;
    Completion<int> comp(reactor, 7);
    std::vector<int> out;
    Task<void> task;

    reactor.registerCallback([&](double) {
        task = awaitCompletionValue(reactor, comp, out);
    });
    pump(reactor, 0.02);

    // Already ready: the coroutine never suspended.
    ASSERT_EQ(out.size(), 1u);
    EXPECT_EQ(out[0], 7);
    EXPECT_TRUE(task.done());
}

TEST(ReactorMasterTest, CompletionMultipleWaitersAllResume)
{
    Reactor reactor;
    Completion<int> comp(reactor);
    std::vector<int> out;
    Task<void> first;
    Task<void> second;

    reactor.registerCallback([&](double) {
        first = awaitCompletionValue(reactor, comp, out);
        second = awaitCompletionValue(reactor, comp, out);
    });
    pump(reactor, 0.02);
    ASSERT_FALSE(comp.test());

    comp.complete(42);
    pump(reactor, 0.05);

    ASSERT_EQ(out.size(), 2u);
    EXPECT_EQ(out[0], 42);
    EXPECT_EQ(out[1], 42);
    EXPECT_TRUE(first.done());
    EXPECT_TRUE(second.done());
}

TEST(ReactorMasterTest, CompletionWaiterDestroyedBeforeResumeIsSkipped)
{
    Reactor reactor;
    Completion<void> comp(reactor);
    int count = 0;
    Task<void> waiter;

    reactor.registerCallback([&](double) {
        waiter = awaitCompletionCount(comp, count);
    });
    pump(reactor, 0.02);
    ASSERT_FALSE(comp.test());

    comp.complete();
    waiter = Task<void>{};
    pump(reactor, 0.05);

    EXPECT_EQ(count, 0);
    EXPECT_TRUE(comp.test());
}

TEST(ReactorMasterTest, CallbackCompletionMultipleWaitersAllResume)
{
    Reactor reactor;
    int count = 0;
    auto callback = reactor.registerCallback([](double) {});
    Task<void> first = awaitCallbackCount(callback, count);
    Task<void> second = awaitCallbackCount(callback, count);

    pump(reactor, 0.03);

    EXPECT_EQ(count, 2);
    EXPECT_TRUE(first.done());
    EXPECT_TRUE(second.done());
}

// -- ReactorMutex -----------------------------------------------------------------

TEST(ReactorMasterTest, MutexHandsOffInFifoOrder)
{
    Reactor reactor;
    auto mutex = reactor.mutex();
    Completion<void> gate(reactor);
    std::vector<std::string> log;
    Task<void> holder;
    Task<void> w1;
    Task<void> w2;

    reactor.registerCallback([&](double) {
        holder = mutexHolder(mutex, gate, log);   // acquires immediately
        w1 = mutexWaiter(mutex, 1, log);          // queues
        w2 = mutexWaiter(mutex, 2, log);          // queues behind w1
    });
    pump(reactor, 0.02);

    ASSERT_EQ(log.size(), 1u);
    EXPECT_EQ(log[0], "holder-in");

    // Release the holder from a foreign thread.
    std::thread releaser([&] { gate.complete(); });
    releaser.join();

    pump(reactor, 0.1);
    ASSERT_EQ(log.size(), 4u);
    EXPECT_EQ(log[1], "holder-out");
    EXPECT_EQ(log[2], "waiter1");
    EXPECT_EQ(log[3], "waiter2");
    EXPECT_FALSE(mutex.test());
}

TEST(ReactorMasterTest, DestroyingSuspendedTaskReleasesHeldMutex)
{
    Reactor reactor;
    auto mutex = reactor.mutex();
    Completion<void> gate(reactor);
    std::vector<std::string> log;
    Task<void> holder;

    reactor.registerCallback([&](double) {
        holder = mutexHolder(mutex, gate, log);
    });
    pump(reactor, 0.02);
    ASSERT_TRUE(mutex.test());
    ASSERT_EQ(log.size(), 1u);

    holder = Task<void>{};
    EXPECT_FALSE(mutex.test());

    gate.complete();
    pump(reactor, 0.02);
    EXPECT_EQ(log.size(), 1u);
}

// -- noPause ----------------------------------------------------------------------

TEST(ReactorMasterTest, PauseThrowsWhileNoPauseGuardHeld)
{
    Reactor reactor;
    bool threw = false;
    reactor.registerCallback([&](double) {
        auto guard = reactor.assertNoPause();
        try
        {
            reactor.pause(reactor.monotonic() + 0.01);
        }
        catch (const ReactorError&)
        {
            threw = true;
        }
    });
    pump(reactor, 0.03);
    EXPECT_TRUE(threw);
}

TEST(ReactorMasterTest, MutexWaitThrowsWhileNoPauseGuardHeld)
{
    Reactor reactor;
    auto mutex = reactor.mutex();
    Completion<void> gate(reactor);
    std::vector<std::string> log;
    bool violated = false;
    Task<void> holder;
    Task<void> violator;

    reactor.registerCallback([&](double) {
        holder = mutexHolder(mutex, gate, log);
        violator = mutexWaitUnderNoPause(reactor, mutex, violated);
    });
    pump(reactor, 0.02);
    pump(reactor, 0.05);

    EXPECT_TRUE(violated);
    gate.complete();
    pump(reactor, 0.02);
}

// -- Error handling -----------------------------------------------------------------

TEST(ReactorMasterTest, CallbackExceptionStopsReactorWithError)
{
    Reactor reactor;
    bool handlerCalled = false;
    reactor.setErrorHandler([&](std::exception_ptr) { handlerCalled = true; });

    bool laterTimerRan = false;
    reactor.registerTimer(
        [&](double) -> double { throw std::runtime_error("boom"); },
        reactor.monotonic() + 0.01);
    reactor.registerTimer(
        [&](double) { laterTimerRan = true; return Reactor::NEVER; },
        reactor.monotonic() + 0.03);

    pump(reactor, 0.1);
    EXPECT_TRUE(handlerCalled);
    EXPECT_NE(reactor.lastError(), nullptr);
    EXPECT_FALSE(laterTimerRan);
}

TEST(ReactorMasterTest, PostExceptionStopsReactor)
{
    Reactor reactor;
    bool handlerCalled = false;
    reactor.setErrorHandler([&](std::exception_ptr) { handlerCalled = true; });

    reactor.post([] { throw std::runtime_error("post boom"); });
    pump(reactor, 0.05);

    EXPECT_TRUE(handlerCalled);
    EXPECT_NE(reactor.lastError(), nullptr);
}

// -- Detached coroutine error reporting -----------------------------------------

/// Throws immediately when the coroutine body first runs (no suspension).
Task<void> syncThrower()
{
    throw std::runtime_error("detached boom");
    co_return;
}

/// Suspends on gate, then throws when resumed.
Task<void> gatedThrower(Completion<void>& gate)
{
    co_await gate;
    throw std::runtime_error("gated boom");
    co_return;
}

/// Awaits gatedThrower and catches its exception.
Task<void> catchingAwaiter(Completion<void>& gate, bool& caught)
{
    try
    {
        co_await gatedThrower(gate);
    }
    catch (const std::exception&)
    {
        caught = true;
    }
}

TEST(ReactorMasterTest, DetachedTaskExceptionStopsReactorWithError)
{
    Reactor reactor;
    bool handlerCalled = false;
    reactor.setErrorHandler([&](std::exception_ptr) { handlerCalled = true; });

    bool laterTimerRan = false;
    reactor.registerCallback([&](double) {
        // Unawaited task: exception has no coroutine to propagate to, so it
        // must reach the reactor error path like an upstream greenlet throw.
        Task<void> detached = syncThrower();
        (void)detached;
    });
    reactor.registerTimer(
        [&](double) { laterTimerRan = true; return Reactor::NEVER; },
        reactor.monotonic() + 0.03);

    pump(reactor, 0.1);
    EXPECT_TRUE(handlerCalled);
    EXPECT_NE(reactor.lastError(), nullptr);
    EXPECT_FALSE(laterTimerRan);
}

TEST(ReactorMasterTest, SuspendedDetachedTaskExceptionStopsReactor)
{
    Reactor reactor;
    bool handlerCalled = false;
    reactor.setErrorHandler([&](std::exception_ptr) { handlerCalled = true; });

    Completion<void> gate{reactor};
    reactor.registerCallback([&](double) {
        Task<void> detached = gatedThrower(gate);
        detached.detach();  // fire-and-forget, like GCodeHelper scriptTasks_
        gate.complete();
    });
    pump(reactor, 0.05);

    EXPECT_TRUE(handlerCalled);
    EXPECT_NE(reactor.lastError(), nullptr);
}

TEST(ReactorMasterTest, AwaitedTaskExceptionCaughtByAwaiterKeepsReactorAlive)
{
    Reactor reactor;
    bool handlerCalled = false;
    reactor.setErrorHandler([&](std::exception_ptr) { handlerCalled = true; });

    Completion<void> gate{reactor};
    bool caught = false;
    Task<void> outer;
    reactor.registerCallback([&](double) {
        outer = catchingAwaiter(gate, caught);
        gate.complete();
    });
    bool laterTimerRan = false;
    reactor.registerTimer(
        [&](double) { laterTimerRan = true; return Reactor::NEVER; },
        reactor.monotonic() + 0.03);

    pump(reactor, 0.1);
    EXPECT_TRUE(caught);
    EXPECT_FALSE(handlerCalled);
    EXPECT_TRUE(laterTimerRan);
}

// -- runScript glue -----------------------------------------------------------------

TEST(ReactorMasterTest, RunScriptWithoutRunnerThrowsCaptured)
{
    Reactor reactor;
    bool caught = false;
    Task<void> task;
    Task<void> checker;

    reactor.registerCallback([&](double) {
        task = runScript("M104 S200");
        checker = scriptErrorChecker(&task, caught);
    });
    pump(reactor, 0.02);

    // runScript throws inside the coroutine -> captured in the Task and
    // rethrown to the awaiting checker.
    EXPECT_TRUE(caught);
    EXPECT_TRUE(task.done());
}

} // namespace tether::klipper::host
