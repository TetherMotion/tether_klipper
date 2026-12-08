#include "tether/klipper/host/AioExecutor.hpp"

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/Printer.hpp"

namespace tether::klipper::host {

AioExecutorDispatcher::AioExecutorDispatcher(Printer* printer)
    : PrinterObject(printer), printer_(printer)
{
}

std::shared_ptr<AioExecutor>
AioExecutorDispatcher::allocateExecutor(const std::string& name)
{
    return std::make_shared<AioExecutor>(name);
}

void registerAioExecutorModule(ModuleRegistry& registry)
{
    registry.registerModule(
        "aio_executor", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<AioExecutorDispatcher>(
                config.getPrinter());
        });
}

} // namespace tether::klipper::host
