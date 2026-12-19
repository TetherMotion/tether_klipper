#pragma once

/**
 * @file AioExecutor.hpp
 * @brief Master aio_executor — reactor-native port of
 * klippy/extras/aio_executor.py (KLIPPY-037).
 *
 * Upstream wraps blocking file I/O in a dedicated thread per executor.
 * The master port keeps the same object graph (an 'aio_executor'
 * dispatcher object plus per-name executors with submit()) but executes
 * submissions inline on the reactor thread: host-side file reads used by
 * virtual_sdcard are bounded (8 KiB chunks on a local filesystem), so a
 * thread hop would add latency without meaningful reactor stall.  No
 * thread pool is created; see VirtualSdcard.cpp for the rationale.
 */

#include <functional>
#include <memory>
#include <string>
#include <utility>

#include "tether/klipper/host/PrinterObject.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class ModuleRegistry;
class Printer;

/// Upstream Executor — submit() runs the callable inline and returns
/// its result.  Exceptions propagate to the caller (upstream re-raises
/// the worker exception after completion.wait()).
class AioExecutor {
public:
    explicit AioExecutor(std::string name = {}) : name_(std::move(name)) {}

    /// Upstream submit(fn, *args, **kwargs) — synchronous in this port.
    template<typename F, typename... Args>
    decltype(auto) submit(F&& fn, Args&&... args)
    {
        return std::forward<F>(fn)(std::forward<Args>(args)...);
    }

    const std::string& name() const { return name_; }

private:
    std::string name_;
};

/// Upstream Dispatcher — the 'aio_executor' printer object.
/// allocate_executor(name) hands out per-name executors; upstream joins
/// them on klippy:disconnect (no-op here — nothing is threaded).
class AioExecutorDispatcher : public PrinterObject {
public:
    explicit AioExecutorDispatcher(Printer* printer);

    /// Upstream allocate_executor(name="").
    std::shared_ptr<AioExecutor> allocateExecutor(const std::string& name);

private:
    Printer* printer_ = nullptr;
};

/// Register the 'aio_executor' module (load_config singleton).
void registerAioExecutorModule(ModuleRegistry& registry);

} // namespace tether::klipper::host
