/**
 * @file McuCommands.cpp
 * @brief KLIPPY-023 — CommandWrapper / CommandQueryWrapper /
 * AsyncResponseWrapper ports.
 */

#include "tether/klipper/host/McuCommands.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/Errors.hpp"

#include <algorithm>

namespace tether::klipper::host {

// ---------------------------------------------------------------------------
// McuQueryCommand
// ---------------------------------------------------------------------------

McuQueryCommand::McuQueryCommand(McuSerial& serial, Mcu& mcu,
                                 std::string cmdFormat,
                                 std::string respFormat,
                                 std::optional<uint8_t> oid,
                                 uint32_t cmdQueue, bool isAsync)
    : serial_(&serial)
    , mcu_(&mcu)
    , cmdFormat_(std::move(cmdFormat))
    , respFormat_(std::move(respFormat))
    , oid_(oid)
    , cq_(cmdQueue)
    , isAsync_(isAsync)
{
    if (!serial_->dict().lookupCommand(cmdFormat_))
        throw McuCommandError("Unknown command '" + cmdFormat_ + "'");
    if (!serial_->dict().lookupResponse(respFormat_))
        throw McuCommandError("Unknown response '" + respFormat_ + "'");
    responseName_ = respFormat_.substr(0, respFormat_.find(' '));
}

namespace {

/// Upstream DummyResponse.get_response: zeroed params + sent/receive times.
ResponseParams dummyResponse(std::optional<uint8_t> oid)
{
    ResponseParams p;
    if (oid)
        p.items["oid"] = statusInt(*oid);
    p.items["#sent_time"] = statusDouble(0.);
    p.items["#receive_time"] = statusDouble(0.);
    return p;
}

} // namespace

Task<ResponseParams> McuQueryCommand::send(
    const std::vector<protocol::ParamValue>& params, int64_t minClock,
    int64_t reqClock, bool retry) const
{
    if (mcu_->isFileoutput())
        co_return dummyResponse(oid_);
    // Upstream _do_send: reqclock = max(minclock, reqclock).
    reqClock = std::max(minClock, reqClock);
    OutboundMessage msg{serial_->encodeMessage(cmdFormat_, params),
                        minClock, reqClock, cq_};
    // GCC 11 ICEs when an initializer_list of class-type elements is
    // materialized inside a co_await expression — hoist it out.
    std::vector<OutboundMessage> msgs;
    msgs.push_back(std::move(msg));
    // The caller's McuQueryCommand may be destroyed while this Task is
    // still suspended — copy members needed after the co_await.
    const std::string responseName = responseName_;
    auto result = co_await serial_->sendWithResponseBatch(
        std::move(msgs), responseName, oid_, retry ? 5 : 0);
    if (!result)
        throw CommandError("Unable to obtain '" + responseName +
                           "' response");
    co_return std::move(*result);
}

Task<ResponseParams> McuQueryCommand::sendWithPreface(
    const McuCommand& prefaceCmd,
    const std::vector<protocol::ParamValue>& prefaceParams,
    const std::vector<protocol::ParamValue>& params, int64_t minClock,
    int64_t reqClock, bool retry) const
{
    if (mcu_->isFileoutput())
        co_return dummyResponse(oid_);
    reqClock = std::max(minClock, reqClock);
    // Upstream sends preface commands via raw_send (fire-and-forget) and
    // only the last command via raw_send_wait_ack; batching preserves
    // order and the response wait covers the whole set.
    std::vector<OutboundMessage> msgs;
    msgs.push_back({serial_->encodeMessage(prefaceCmd.format(),
                                           prefaceParams),
                    minClock, reqClock, prefaceCmd.commandQueue()});
    msgs.push_back({serial_->encodeMessage(cmdFormat_, params),
                    minClock, reqClock, cq_});
    const std::string responseName = responseName_;
    auto result = co_await serial_->sendWithResponseBatch(
        std::move(msgs), responseName, oid_, retry ? 5 : 0);
    if (!result)
        throw CommandError("Unable to obtain '" + responseName +
                           "' response");
    co_return std::move(*result);
}

// ---------------------------------------------------------------------------
// AsyncResponseHandle
// ---------------------------------------------------------------------------

struct AsyncResponseHandle::Impl {
    McuSerial* serial;
    Mcu* mcu;
    ResponseCallback callback;
    std::string msgFormat;
    std::string name;
    std::optional<uint8_t> oid;
    std::weak_ptr<bool> alive;
    bool registered = false;
};

AsyncResponseHandle::AsyncResponseHandle(McuSerial& serial, Mcu& mcu,
                                         ResponseCallback callback,
                                         std::string msgFormat,
                                         std::optional<uint8_t> oid)
    : impl_(std::make_shared<Impl>())
{
    impl_->serial = &serial;
    impl_->mcu = &mcu;
    impl_->callback = std::move(callback);
    impl_->msgFormat = std::move(msgFormat);
    impl_->oid = oid;
    impl_->alive = serial.livenessToken();
    impl_->name = impl_->msgFormat.substr(0, impl_->msgFormat.find(' '));

    auto registerReal = [weak = std::weak_ptr<Impl>(impl_)]() {
        auto self = weak.lock();
        if (!self)
            return;
        // Upstream _register validates the format before subscribing.
        if (!self->serial->dict().lookupCommand(self->msgFormat) &&
            !self->serial->dict().lookupResponse(self->msgFormat))
            throw McuCommandError("Unknown message '" + self->msgFormat +
                                  "'");
        self->serial->registerResponse(self->callback, self->name, self->oid);
        self->registered = true;
    };

    if (mcu.isConfigFinalized()) {
        registerReal();
    } else {
        // Pre-finalize: upstream installs a no-op placeholder (responses
        // are consumed silently) and defers real registration to a
        // post-init callback.
        serial.registerResponse(
            [](const ResponseParams&) {}, impl_->name, impl_->oid);
        mcu.registerPostInitCallback(std::move(registerReal));
    }
}

AsyncResponseHandle::~AsyncResponseHandle() { unregister(); }

void AsyncResponseHandle::unregister()
{
    if (!impl_->registered)
        return;
    impl_->registered = false;
    // The serial may already be gone during teardown (printer objects
    // can outlive the MCU); the liveness token expires with it.
    if (impl_->alive.lock())
        impl_->serial->registerResponse({}, impl_->name, impl_->oid);
}

} // namespace tether::klipper::host
