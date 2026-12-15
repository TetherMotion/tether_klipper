#ifndef TETHER_KLIPPER_HOST_QUERY_ENDSTOPS_HPP
#define TETHER_KLIPPER_HOST_QUERY_ENDSTOPS_HPP

// query_endstops — port of upstream klippy/extras/query_endstops.py
// (pinned Klipper commit).

#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "tether/klipper/host/McuEndstop.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/Rail.hpp" // EndstopRegistrar
#include "tether/klipper/host/StatusTypes.hpp"
#include "tether/klipper/host/Webhooks.hpp"

namespace tether::klipper::host {

class GcodeCommand;
class IGcodeResponder;

class QueryEndstops : public PrinterObject, public EndstopRegistrar {
public:
    explicit QueryEndstops(ConfigWrapper& config);

    void registerEndstop(IEndstop* endstop,
                         const std::string& name) override;

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

private:
    void cmdQueryEndstops(GcodeCommand& gcmd);
    /// Upstream _handle_web_request for "query_endstops/status".
    void handleWebRequest(Webhooks& webhooks, WebRequest& req);
    Task<void> collectState(double printTime);
    Task<void> queryAll(double printTime, IGcodeResponder* responder);
    Task<void> queryAllWeb(double printTime, Webhooks& webhooks,
                           std::shared_ptr<WebhookClient> client,
                           std::optional<StatusValue> id);
    std::string stateMessage() const;

    Printer* printer_ = nullptr;
    std::vector<std::pair<IEndstop*, std::string>> endstops_;
    std::vector<std::pair<std::string, int>> lastState_;
    std::deque<host::Task<void>> pendingQueries_;
};

} // namespace tether::klipper::host

#endif // TETHER_KLIPPER_HOST_QUERY_ENDSTOPS_HPP
