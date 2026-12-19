/**
 * @file ReactorTask.cpp
 * @brief Non-template parts of the reactor coroutine support.
 */

#include "tether/klipper/host/ReactorTask.hpp"

namespace tether::klipper::host {
namespace detail {

std::function<Task<void>(std::string)> g_scriptRunner;

} // namespace detail

void setScriptRunner(std::function<Task<void>(std::string)> runner)
{
    detail::g_scriptRunner = std::move(runner);
}

Task<void> runScript(std::string script)
{
    auto runner = detail::g_scriptRunner;
    if (!runner)
        throw ReactorError("klipper master: no script runner registered");
    co_await runner(std::move(script));
    co_return;
}

} // namespace tether::klipper::host


namespace tether::klipper::host {

Task<void> reactorSleep(Reactor& reactor, double seconds)
{
    if (seconds <= 0.)
        co_return;
    // One-shot timer completing a shared Completion; the timer handle is
    // dropped immediately (the reactor keeps TimerState alive while
    // scheduled; returning NEVER makes it one-shot).
    auto comp = std::make_shared<Completion<void>>(reactor);
    const double waketime = reactor.monotonic() + seconds;
    reactor.registerTimer(
        [comp](double) {
            comp->complete();
            return Reactor::NEVER;
        },
        waketime);
    co_await *comp;
    co_return;
}

} // namespace tether::klipper::host
