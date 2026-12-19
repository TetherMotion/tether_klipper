#include "tether/klipper/host/DisplayStatus.hpp"

#include <algorithm>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/VirtualSdcard.hpp"

namespace tether::klipper::host {

namespace {

/// Upstream M73_TIMEOUT.
constexpr double kM73Timeout = 5.;

/// Extract a string field from a StatusMap (for idle_timeout 'state').
std::optional<std::string> statusStringField(const StatusMap& status,
                                             const std::string& key)
{
    auto it = status.items.find(key);
    if (it == status.items.end())
        return std::nullopt;
    if (const auto* s = std::get_if<std::string>(&it->second.data))
        return *s;
    return std::nullopt;
}

} // namespace

DisplayStatus::DisplayStatus(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
{
    printer_ = config.getPrinter();
    auto gcode = dynamic_cast<GcodeDispatch*>(
        printer_->lookupObject("gcode", nullptr).get());
    if (!gcode)
        throw ConfigError("display_status requires the 'gcode' object");
    gcode->registerCommand(
        "M73", [this](GcodeCommand& g) { cmdM73(g); });
    gcode->registerCommand(
        "M117", [this](GcodeCommand& g) { cmdM117(g); });
    gcode->registerCommand(
        "SET_DISPLAY_TEXT", [this](GcodeCommand& g) { cmdSetDisplayText(g); },
        false, "Set or clear the display message");
}

StatusMap DisplayStatus::getStatus(double eventtime)
{
    double progress = 0.;
    if (progress_.has_value() && eventtime > expireProgress_) {
        // Upstream: clear expired M73 progress once idle_timeout reports
        // a non-Printing state.  A missing idle_timeout object leaves
        // the progress untouched (upstream would raise; master has no
        // guaranteed idle_timeout yet).
        auto obj = printer_->lookupObject("idle_timeout", nullptr);
        if (obj) {
            const auto state =
                statusStringField(obj->getStatus(eventtime), "state");
            if (state && *state != "Printing")
                progress_.reset();
        }
    }
    if (!progress_.has_value()) {
        progress = 0.;
        auto obj = printer_->lookupObject("virtual_sdcard", nullptr);
        if (obj) {
            const auto& sdStatus = obj->getStatus(eventtime);
            auto it = sdStatus.items.find("progress");
            if (it != sdStatus.items.end()) {
                if (const auto* d = std::get_if<double>(&it->second.data))
                    progress = *d;
                else if (const auto* i =
                             std::get_if<int64_t>(&it->second.data))
                    progress = static_cast<double>(*i);
            }
        }
    } else {
        progress = *progress_;
    }

    StatusMap out;
    out.items["progress"] = statusDouble(progress);
    out.items["message"] =
        message_.has_value() ? statusString(*message_) : statusNull();
    return out;
}

void DisplayStatus::cmdM73(GcodeCommand& gcmd)
{
    // Upstream: progress = gcmd.get_float('P', None); P/100 clamped [0,1]
    if (gcmd.params().find("P") != nullptr) {
        const double p = gcmd.getFloat("P");
        progress_ = std::clamp(p / 100., 0., 1.);
        expireProgress_ =
            printer_->reactor().monotonic() + kM73Timeout;
    }
}

void DisplayStatus::cmdM117(GcodeCommand& gcmd)
{
    // Upstream: msg = gcmd.get_raw_command_parameters() or None
    std::string msg = gcmd.rawParams();
    const auto first = msg.find_first_not_of(" \t\r\n");
    if (first == std::string::npos)
        message_.reset();
    else
        message_ = msg.substr(first);
}

void DisplayStatus::cmdSetDisplayText(GcodeCommand& gcmd)
{
    // Upstream: self.message = gcmd.get("MSG", None)
    if (const std::string* msg = gcmd.params().find("MSG"))
        message_ = *msg;
    else
        message_.reset();
}

void registerDisplayStatusModule(ModuleRegistry& registry)
{
    registry.registerModule(
        "display_status", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<DisplayStatus>(config);
        });
}

} // namespace tether::klipper::host
