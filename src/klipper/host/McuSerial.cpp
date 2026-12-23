/**
 * @file McuSerial.cpp
 * @brief KLIPPY-021 — serialhdl.SerialReader port onto the reactor.
 */

#include "tether/klipper/host/McuSerial.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/SerialLineControl.hpp"

#include <chrono>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <map>
#include <cstring>

namespace tether::klipper::host {

namespace {

constexpr double kOpenRetryInterval = 5.0;
constexpr double kOpenTimeout = 90.0;
constexpr double kIdentifyTimeout = 5.0;
constexpr double kPumpInterval = 0.005;   // 5 ms housekeeping tick
constexpr double kRetryBaseDelay = 0.010; // upstream SerialRetryCommand

StatusValue paramToStatus(const protocol::ParamValue& v)
{
    if (v.isInteger)
        return statusInt(static_cast<int64_t>(v.integer));
    // Wire strings are latin-1-ish byte payloads; keep bytes verbatim.
    return statusString(std::string(v.bytes.begin(), v.bytes.end()));
}

} // namespace

McuSerial::McuSerial(
    Reactor& reactor,
    std::shared_ptr<transport::IByteStreamTransport> transport,
    std::string mcuName)
    : reactor_(reactor)
    , transport_(std::move(transport))
    , mcuName_(std::move(mcuName))
    , serialQueue_(*transport_)
    , blockReader_(*transport_)
    , warnPrefix_(mcuName_.empty() ? "" : "mcu '" + mcuName_ + "': ")
{
    // Register the default handlers (upstream _handle_unknown_init /
    // handle_output / handle_unknown slots are filled by Mcu).
    pumpTimer_ = reactor_.registerTimer(
        [this](double t) {
            pump();
            return t + kPumpInterval;
        },
        reactor_.monotonic());
}

McuSerial::~McuSerial() { disconnect(); }

// ---------------------------------------------------------------------------
// Connection
// ---------------------------------------------------------------------------

void McuSerial::connect()
{
    connectRequested_ = true;
    disconnecting_ = false;
    if (transport_->isOpen()) {
        if (!connected_ && !identifying_)
            startSession();
        return;
    }
    openDeadline_ = reactor_.monotonic() + kOpenTimeout;
    // Upstream connect_uart runs stk500v2_leave on the freshly opened UART
    // before starting the session. The transport owns the session handle,
    // so the leave-programmer sequence runs on a transient handle here;
    // non-UART transports (pipes, loopback, CAN) return nullptr and skip.
    if (auto* devPath = transport_->serialDevicePath())
        SerialLineControl::stk500v2Leave(*devPath, transport_->serialBaud());
    // Attempt open now; pump() retries on failure until the deadline.
    if (!transport_->open())
        return;
    startSession();
}

void McuSerial::startSession()
{
    // Register fd-driven reads when possible; otherwise the pump timer
    // polls available() every tick.
    int fd = transport_->nativeReadFd();
    useFd_ = fd >= 0;
    if (useFd_) {
        fdHandle_ = reactor_.registerFd(fd, [this](double) { pump(); });
    }
    identifying_ = true;
    identifyDeadline_ = reactor_.monotonic() + kIdentifyTimeout;
    sendIdentifyRequest();
}

void McuSerial::connectFileOutput(std::string_view dictJson)
{
    if (disconnecting_)
        return;
    connectRequested_ = false;
    disconnecting_ = false;
    if (!transport_->open())
        throw McuError(warnPrefix_ +
                       "Unable to open debugoutput file");
#ifdef TETHER_ENABLE_KLIPPER_JSON
    protocol::DataDictionary dict;
    if (!dict.fromJson(dictJson))
        throw McuError(warnPrefix_ +
                       "Failed to decode data dictionary file");
    dict_ = std::move(dict);
    commandTable_ = std::make_unique<protocol::CommandTable>(dict_);
#else
    (void)dictJson;
    throw McuError(warnPrefix_ +
                   "Data dictionary file requires JSON support");
#endif
    identifying_ = false;
    connected_ = true;
    if (onConnect_)
        onConnect_();
}

void McuSerial::sendIdentifyRequest()
{
    auto content = identifyClient_.buildRequestContent();
    upcomingQueues_[0].push_back({std::move(content)});
    flushOutgoing();
}

void McuSerial::connectCanbus(const std::string& canbusUuid, int nodeid,
                              const std::string& iface)
{
    // Upstream serialhdl.connect_canbus UUID validation:
    // int(uuid, 16) must succeed and fit in 48 bits.
    std::string hex = canbusUuid;
    if (hex.rfind("0x", 0) == 0 || hex.rfind("0X", 0) == 0)
        hex = hex.substr(2);
    if (hex.empty() ||
        !std::all_of(hex.begin(), hex.end(), [](char c) {
            return std::isxdigit(static_cast<unsigned char>(c));
        }))
        throw McuError("Invalid CAN uuid");
    // Python int(x, 16) also accepts '_' separators; reject anything
    // beyond 12 hex digits outright (48-bit range check below covers
    // the value, the digit count bounds the parse).
    if (hex.size() > 12)
        throw McuError("Invalid CAN uuid");
    uint64_t uuid = 0;
    for (char c : hex) {
        const int d = c <= '9' ? c - '0'
                               : (c | 32) - 'a' + 10;
        uuid = uuid * 16 + static_cast<uint64_t>(d);
    }
    if (uuid > 0xffffffffffffULL)
        throw McuError("Invalid CAN uuid");
    (void)uuid;
    (void)nodeid;
    (void)iface;
    canSession_ = true;
    // The CAN transport (CanTransport) was already configured by Mcu at
    // construction time — nodeid-derived txid/rxid plus the SET_NODEID
    // admin frame sent on bus open. The remaining upstream steps map
    // onto the regular session path: bus-open retries run in pump()
    // (90 s deadline), identify uses the shared request/response flow,
    // and the canbus_uuid check happens in Mcu::onSerialConnected.
    // connect() skips the UART stk500v2 leave because CanTransport has
    // no serialDevicePath.
    connect();
}

void McuSerial::disconnect()
{
    if (disconnecting_)
        return;
    disconnecting_ = true;
    if (fdHandle_) {
        reactor_.unregisterFd(fdHandle_);
        fdHandle_.reset();
    }
    if (pumpTimer_) {
        reactor_.unregisterTimer(pumpTimer_);
        pumpTimer_.reset();
    }
    if (retryTimer_) {
        reactor_.unregisterTimer(retryTimer_);
        retryTimer_.reset();
    }
    transport_->close();
    serialQueue_.reset();
    blockReader_.reset();
    canSession_ = false;
    upcomingQueues_.clear();
    readyQueues_.clear();
    connected_ = false;
    identifying_ = false;
    // Fail all pending waiters (upstream completes them with None).
    for (auto& w : waiters_)
        w->completion.complete(std::nullopt);
    waiters_.clear();
    retryOwners_.clear();
    if (onDisconnect_)
        onDisconnect_();
}

// ---------------------------------------------------------------------------
// Incoming data
// ---------------------------------------------------------------------------

void McuSerial::pump()
{
    const double now = reactor_.monotonic();

    // Transport open retry (upstream connect_pipe/connect_uart loop).
    if (connectRequested_ && !transport_->isOpen() && !connected_ &&
        !disconnecting_) {
        if (now > openDeadline_) {
            throw McuError(warnPrefix_ + "Unable to connect");
        }
        if (now >= nextOpenRetry_) {
            nextOpenRetry_ = now + kOpenRetryInterval;
            if (transport_->open())
                startSession();
        }
        return;
    }
    if (!transport_->isOpen())
        return;

    // Identify chunk timeout -> resend request.
    if (identifying_ && now > identifyDeadline_) {
        identifyDeadline_ = now + kIdentifyTimeout;
        sendIdentifyRequest();
    }

    // Drain transport bytes through the block reader.
    protocol::MessageBlock block;
    while (blockReader_.readNext(block)) {
        handleBlock(block);
    }

    // Serial reliability housekeeping.
    serialQueue_.checkTimeouts();
    flushOutgoing();

    // Response-waiter retry/backoff (upstream SerialRetryCommand: resend
    // the full command set, exponential backoff from 10ms, max retries).
    for (auto it = waiters_.begin(); it != waiters_.end();) {
        auto& w = **it;
        // wait_ack: upstream raw_send_wait_ack blocks until the tail
        // command is transmitted before the response is polled and any
        // retry may resend. While the tail is still queued (e.g. held
        // by min/req clock gating) the waiter simply waits — retryTime
        // stays stale so the check fires immediately once transmitted.
        if (!w.tailSent) {
            ++it;
            continue;
        }
        if (now < w.retryTime) {
            ++it;
            continue;
        }
        if (w.retriesLeft <= 0) {
            retryOwners_.erase(w.ownerId);
            if (w.cb) {
                // Upstream raises "Unable to obtain '<name>' response";
                // surface an empty params map to the callback instead.
                w.cb({});
            } else {
                w.completion.complete(std::nullopt);
            }
            it = waiters_.erase(it);
            continue;
        }
        enqueueWaiterAttempt(w);
        flushOutgoing();
        // sendTime/retryTime were anchored at transmission inside
        // flushOutgoing (upstream wait_ack return). When this was the
        // last allowed attempt upstream raises immediately after the
        // wait_ack — complete on the next pump, no extra grace pause.
        --w.retriesLeft;
        w.retryDelay *= 2.0;
        if (w.retriesLeft <= 0)
            w.retryTime = reactor_.monotonic();
        ++it;
    }
}

void McuSerial::handleBlock(const protocol::MessageBlock& block)
{
    if (block.content.empty()) {
        serialQueue_.processAck(block);
        return;
    }
    if (identifying_) {
        if (!identifyClient_.consumeResponseContent(block.content)) {
            // Offset mismatch: upstream send_with_response would retry;
            // resend the request on the next identify timeout.
            return;
        }
        if (!identifyClient_.complete()) {
            sendIdentifyRequest();
            return;
        }
        auto opt = identifyClient_.decodeDictionary();
        if (!opt) {
            throw McuError(warnPrefix_ +
                           "Failed to decode data dictionary");
        }
        dict_ = std::move(*opt);
        commandTable_ = std::make_unique<protocol::CommandTable>(dict_);
        identifying_ = false;
        connected_ = true;
        // Upstream _start_session(fd_type='c'): wire_freq comes from
        // CANBUS_FREQUENCY (not SERIAL_BAUD) and switches serialqueue
        // to CAN bit-time accounting (8-byte frame overhead).
        if (canSession_) {
            auto it = dict_.constants().find("CANBUS_FREQUENCY");
            if (it != dict_.constants().end()) {
                if (auto v = std::get_if<int64_t>(&it->second))
                    serialQueue_.setWireFrequency(
                        static_cast<double>(*v), true);
                else if (const auto* s =
                             std::get_if<std::string>(&it->second))
                    serialQueue_.setWireFrequency(
                        std::stod(*s), true);
            }
        }
        if (onConnect_)
            onConnect_();
        return;
    }
    handleContent(block.content);
}

void McuSerial::handleContent(const std::vector<uint8_t>& content)
{
    auto msgs = protocol::decodeMessages(dict_, content,
                                         {protocol::MessageDirection::Response,
                                          protocol::MessageDirection::Output});
    const double receiveTime = reactor_.monotonic();
    for (const auto& msg : msgs)
        dispatchDecoded(msg, content, receiveTime);
}

void McuSerial::dispatchDecoded(const protocol::DecodedMessage& msg,
                                std::span<const uint8_t> rawContent,
                                double receiveTime)
{
    const auto* entry =
        dict_.lookupMsgid(msg.msgid, protocol::MessageDirection::Response);
    if (!entry)
        entry = dict_.lookupMsgid(msg.msgid,
                                  protocol::MessageDirection::Output);
    ResponseParams params;
    // Upstream '#msgid' reports the signed wire value; ids >= 0x8000 are
    // the wrapped form of negative firmware msgids.
    params.items["#msgid"] = statusInt(
        msg.msgid & 0x8000
            ? static_cast<int32_t>(static_cast<int16_t>(msg.msgid))
            : static_cast<int32_t>(msg.msgid));
    params.items["#receive_time"] = statusDouble(receiveTime);

    std::string name;
    std::optional<uint8_t> oid;
    if (entry &&
        (entry->direction == protocol::MessageDirection::Response ||
         entry->direction == protocol::MessageDirection::Output)) {
        name = entry->format.name;
        params.items["#name"] = statusString(name);
        const auto& specs = entry->format.params;
        const size_t n = std::min(specs.size(), msg.params.size());
        for (size_t i = 0; i < n; ++i) {
            // msgproto.lookup_params wraps any param whose name equals
            // an enumeration name (or ends with '_<enum>') in an
            // Enumeration: the wire carries the integer and parse()
            // reverse-maps it to the key string.  Mirror that here so
            // response consumers (e.g. i2c_bus_status == "SUCCESS")
            // see upstream semantics.
            const protocol::Enumeration* matchedEnum = nullptr;
            for (const auto& en : dict_.enumerations()) {
                if (specs[i].name == en.name ||
                    (specs[i].name.size() >= en.name.size() + 1 &&
                     specs[i].name.compare(
                         specs[i].name.size() - en.name.size() - 1,
                         en.name.size() + 1,
                         "_" + en.name) == 0)) {
                    matchedEnum = &en;
                    break;
                }
            }
            if (matchedEnum && msg.params[i].isInteger) {
                const uint32_t v = static_cast<uint32_t>(
                    msg.params[i].integer & 0xffffffffu);
                if (auto key = dict_.reverseEnum(matchedEnum->name, v))
                    params.items[specs[i].name] = statusString(*key);
                else
                    // Upstream Enumeration.parse emits "?<value>".
                    params.items[specs[i].name] = statusString(
                        "?" + std::to_string(v));
            } else {
                params.items[specs[i].name] =
                    paramToStatus(msg.params[i]);
            }
            if (specs[i].name == "oid" && msg.params[i].isInteger)
                oid = static_cast<uint8_t>(msg.params[i].integer & 0xff);
        }
    } else {
        // Upstream '#unknown' message.
        name = "#unknown";
        params.items["#name"] = statusString(name);
        StatusList raw;
        for (uint8_t b : rawContent)
            raw.items.push_back(statusInt(b));
        params.items["#msg"] = statusArray(std::move(raw));
    }

    // '#sent_time': tagged FIFO first (clocksync), else per-waiter times.
    auto tagIt = taggedSendTimes_.find(name);
    double taggedTime = 0.0;
    bool haveTag = false;
    if (tagIt != taggedSendTimes_.end() && !tagIt->second.empty()) {
        taggedTime = tagIt->second.front();
        tagIt->second.pop_front();
        if (tagIt->second.empty())
            taggedSendTimes_.erase(tagIt);
        haveTag = true;
    }

    // Snapshot all currently-matching waiters BEFORE invoking callbacks:
    // a callback may register a new waiter for the same response name
    // (klippy:connect chains get_config), which must not see the
    // in-flight response.
    std::vector<std::unique_ptr<ResponseWaiter>> matched;
    for (auto it = waiters_.begin(); it != waiters_.end();) {
        auto& w = **it;
        // Upstream handlers key on (name, params.get('oid')) — exact
        // match only: an oid-carrying response never satisfies an
        // oid-less waiter and vice versa.
        const bool nameMatch = w.name == name;
        const bool oidMatch = w.oid == oid;
        if (nameMatch && oidMatch) {
            retryOwners_.erase(w.ownerId);
            matched.push_back(std::move(*it));
            it = waiters_.erase(it);
        } else {
            ++it;
        }
    }
    for (auto& w : matched) {
        ResponseParams p = cloneStatusMap(params);
        p.items["#sent_time"] = statusDouble(w->sendTime);
        if (w->cb)
            w->cb(std::move(p));
        else
            w->completion.complete(std::move(p));
    }

    // Deliver to the registered handler. Upstream looks up exactly
    // handlers[(name, params.get('oid'))] — no fallback from an
    // oid-carrying response to the oid-less handler.
    ResponseCallback cb;
    auto exact = handlers_.find({name, oid});
    if (exact != handlers_.end())
        cb = exact->second;
    if (cb) {
        ResponseParams p = cloneStatusMap(params);
        p.items["#sent_time"] = statusDouble(haveTag ? taggedTime : 0.0);
        if (getenv("HOMING_DEBUG") && name == "clock")
            std::fprintf(stderr,
                         "[serial] clock resp: haveTag=%d tag=%.4f"
                         " matched=%zu\n",
                         (int)haveTag, taggedTime, matched.size());
        cb(p);
    } else if (getenv("HOMING_DEBUG") && name == "clock") {
        std::fprintf(stderr, "[serial] clock resp: NO HANDLER\n");
    }
}

// ---------------------------------------------------------------------------
// Sending
// ---------------------------------------------------------------------------

std::vector<uint8_t> McuSerial::encodeMessage(
    const std::string& formatStr,
    const std::vector<protocol::ParamValue>& params)
{
    auto msgid = dict_.lookupCommand(formatStr);
    if (!msgid)
        throw McuError(warnPrefix_ + "Unknown command '" + formatStr + "'");
    std::vector<uint8_t> content;
    if (!protocol::encodeMessage(dict_, *msgid, params, content))
        throw McuError(warnPrefix_ + "Failed to encode '" + formatStr + "'");
    return content;
}

void McuSerial::send(const std::string& formatStr,
                     const std::vector<protocol::ParamValue>& params,
                     int64_t minClock, int64_t reqClock, uint32_t cmdQueue)
{
    rawSend({encodeMessage(formatStr, params), minClock, reqClock, cmdQueue});
}

namespace {

/// serialqueue.c BACKGROUND_PRIORITY_CLOCK: low-priority background traffic
/// released ~MIN_REQTIME_DELTA+MIN_BACKGROUND_DELTA after enqueue.
constexpr int64_t kBackgroundPriorityClock = int64_t{0x7fffffff} << 32;

/// serialqueue_send_batch: clamp min_clock to req_clock - (3<<29) to avoid
/// 31-bit MCU clock comparison overflow.
int64_t clampMinClock(int64_t minClock, int64_t reqClock)
{
    if (reqClock != kBackgroundPriorityClock &&
        minClock + (int64_t{3} << 29) < reqClock)
        minClock = reqClock - (int64_t{3} << 29);
    return minClock;
}

} // namespace

void McuSerial::rawSend(const std::vector<uint8_t>& content,
                        int64_t minClock, int64_t reqClock, uint32_t cmdQueue)
{
    minClock = clampMinClock(minClock, reqClock);
    upcomingQueues_[cmdQueue].push_back(
        {content, minClock, reqClock, cmdQueue});
    flushOutgoing();
}

void McuSerial::rawSend(const OutboundMessage& msg)
{
    OutboundMessage m = msg;
    m.minClock = clampMinClock(m.minClock, m.reqClock);
    upcomingQueues_[m.cmdQueue].push_back(std::move(m));
    flushOutgoing();
}

uint32_t McuSerial::commandTag(const std::string& formatStr) const
{
    auto msgid = dict_.lookupCommand(formatStr);
    return msgid ? static_cast<uint32_t>(*msgid) : 0;
}

void McuSerial::sendCommandLine(const std::string& cmdline)
{
    // Tokenize on whitespace: "name k=v k=v ..." (upstream create_command).
    std::vector<std::string> tokens;
    size_t i = 0;
    while (i < cmdline.size()) {
        while (i < cmdline.size() &&
               std::isspace(static_cast<unsigned char>(cmdline[i])))
            ++i;
        size_t start = i;
        while (i < cmdline.size() &&
               !std::isspace(static_cast<unsigned char>(cmdline[i])))
            ++i;
        if (i > start)
            tokens.push_back(cmdline.substr(start, i - start));
    }
    if (tokens.empty())
        throw McuError(warnPrefix_ + "Empty command line");
    const std::string& name = tokens.front();

    // Find the command entry by message name.
    const protocol::MessageEntry* entry = nullptr;
    for (const auto& [key, e] : dict_.messages()) {
        (void)key;
        if (e.direction == protocol::MessageDirection::Command &&
            e.format.name == name) {
            entry = &e;
            break;
        }
    }
    if (!entry)
        throw McuError(warnPrefix_ + "Unknown command '" + name + "'");

    std::map<std::string, std::string> kv;
    for (size_t t = 1; t < tokens.size(); ++t) {
        const auto eq = tokens[t].find('=');
        if (eq == std::string::npos)
            throw McuError(warnPrefix_ + "Malformed parameter '" +
                           tokens[t] + "' in '" + cmdline + "'");
        kv[tokens[t].substr(0, eq)] = tokens[t].substr(eq + 1);
    }

    std::vector<protocol::ParamValue> params;
    params.reserve(entry->format.params.size());
    for (const auto& spec : entry->format.params) {
        auto it = kv.find(spec.name);
        if (it == kv.end())
            throw McuError(warnPrefix_ + "Missing parameter '" + spec.name +
                           "' in '" + cmdline + "'");
        protocol::ParamValue pv;
        // msgproto.lookup_params: a param whose name equals an enumeration
        // name (or ends with '_<enum>') is wrapped in that enumeration —
        // its wire value is the resolved integer, looked up by key name.
        const protocol::Enumeration* matchedEnum = nullptr;
        for (const auto& en : dict_.enumerations()) {
            if (spec.name == en.name ||
                (spec.name.size() >= en.name.size() + 1 &&
                 spec.name.compare(spec.name.size() - en.name.size() - 1,
                                   en.name.size() + 1,
                                   "_" + en.name) == 0)) {
                matchedEnum = &en;
                break;
            }
        }
        if (matchedEnum) {
            auto resolved =
                dict_.resolveEnum(matchedEnum->name, it->second);
            if (!resolved)
                throw EnumerationError(matchedEnum->name, it->second);
            pv.integer = static_cast<int32_t>(*resolved);
            pv.isInteger = true;
        } else if (protocol::isIntegerType(spec.type)) {
            try {
                pv.integer = static_cast<int32_t>(
                    std::stoll(it->second, nullptr, 0));
            } catch (...) {
                throw McuError(warnPrefix_ + "Bad integer '" + it->second +
                               "' for " + spec.name);
            }
            pv.isInteger = true;
        } else {
            pv.bytes.assign(it->second.begin(), it->second.end());
            pv.isInteger = false;
        }
        params.push_back(std::move(pv));
    }
    if (kv.size() != entry->format.params.size()) {
        // Extra/duplicate params: upstream raises "unknown parameter".
        throw McuError(warnPrefix_ + "Unexpected parameter in '" +
                       cmdline + "'");
    }

    std::vector<uint8_t> content;
    if (!protocol::encodeMessage(dict_, entry->msgid, params, content))
        throw McuError(warnPrefix_ + "Failed to encode '" + cmdline + "'");
    rawSend(content);
}

void McuSerial::flushOutgoing()
{
    // serialqueue.c check_send_command + build_and_send_command: promote
    // upcoming->ready per command queue once ack_clock >= min_clock, then
    // repeatedly send the ready queue head with the lowest req_clock once
    // it is within MIN_REQTIME_DELTA of the estimated MCU clock.
    // upstream MIN_REQTIME_DELTA is 0.100; widened to 0.150 so the
    // trsync expire-extension chain (report_ticks = 0.3*timeout =
    // ~75ms) keeps a comfortable margin over the old expire when the
    // host pump batches serial work.
    constexpr double kReqTimeDelta = 0.150;
    // upstream serialqueue.c: bgoffset = MIN_REQTIME_DELTA +
    // MIN_BACKGROUND_DELTA (0.100 + 0.005) — tied to the upstream
    // constant, not the widened kReqTimeDelta above.
    constexpr double kBackgroundDelta = 0.105;
    // Unknown clock estimate (est_freq == 0): send immediately
    // (upstream check_send_command returns PR_NOW when !ce.est_freq).
    const bool clockKnown = clockEst_.estFreq > 0.;
    while (serialQueue_.canSend()) {
        const double now = reactor_.monotonic();
        const int64_t nowClock =
            clockKnown ? clockFromTime(clockEst_, now) : 0;
        const int64_t reqDelta =
            static_cast<int64_t>(kReqTimeDelta * clockEst_.estFreq);
        // upcoming -> ready: per-queue FIFO, head-of-line min_clock block.
        std::vector<uint32_t> drained;
        for (auto& [cq, q] : upcomingQueues_) {
            auto& ready = readyQueues_[cq];
            while (!q.empty() &&
                   (!clockKnown || q.front().minClock <= nowClock)) {
                ready.push_back(std::move(q.front()));
                q.pop_front();
            }
            if (q.empty())
                drained.push_back(cq);
        }
        for (uint32_t cq : drained)
            upcomingQueues_.erase(cq);
        // Pick the ready queue head with the lowest req_clock.
        uint32_t bestCq = 0;
        int64_t bestReq = std::numeric_limits<int64_t>::max();
        bool found = false;
        for (auto& [cq, q] : readyQueues_) {
            if (q.empty())
                continue;
            int64_t req = q.front().reqClock;
            if (req == kBackgroundPriorityClock)
                req = clockFromTime(clockEst_, now + kBackgroundDelta);
            if (req < bestReq) {
                bestReq = req;
                bestCq = cq;
                found = true;
            }
        }
        if (!found)
            break;
        if (clockKnown && bestReq > nowClock + reqDelta) {
            if (getenv("HOMING_DEBUG"))
                std::fprintf(stderr,
                             "[serial] flush blocked: bestReq=%lld"
                             " nowClock=%lld reqDelta=%lld canSend=%d\n",
                             (long long)bestReq, (long long)nowClock,
                             (long long)reqDelta,
                             (int)serialQueue_.canSend());
            break;
        }
        auto& q = readyQueues_[bestCq];
        // wait_ack: mark the owning waiter's attempt tail as transmitted
        // (upstream raw_send_wait_ack notify fires at this point).
        auto& m = q.front();
        if (m.retryOwner) {
            auto oit = retryOwners_.find(m.retryOwner);
            if (oit != retryOwners_.end() &&
                m.retrySeq == oit->second->tailSeq) {
                auto& w = *oit->second;
                w.tailSent = true;
                // Upstream anchors everything at raw_send_wait_ack
                // return (transmission): '#sent_time' is the serialqueue
                // send timestamp, and the retry delay pause starts only
                // after the wait_ack completes — a clock-gated message
                // must not become retry-eligible the instant it clears
                // the gate.
                const double txTime = reactor_.monotonic();
                w.sendTime = txTime;
                w.retryTime = txTime + w.retryDelay;
            }
        }
        serialQueue_.send(m.content);
        q.pop_front();
        if (q.empty())
            readyQueues_.erase(bestCq);
    }
}

Completion<std::optional<ResponseParams>> McuSerial::sendWithResponse(
    const std::string& formatStr, const std::string& responseName,
    const std::vector<protocol::ParamValue>& params, int retries,
    bool waitAck, std::optional<uint8_t> oid, int64_t minClock,
    int64_t reqClock, uint32_t cmdQueue)
{
    OutboundMessage msg{encodeMessage(formatStr, params),
                        minClock, reqClock, cmdQueue};
    return sendWithResponseBatch({std::move(msg)}, responseName, oid,
                                 retries);
}

void McuSerial::enqueueWaiterAttempt(ResponseWaiter& w)
{
    // Tag each queued copy so flushOutgoing can recognize the attempt's
    // tail (lastContents.back(), upstream cmds[-1] / raw_send_wait_ack).
    w.tailSent = false;
    for (const auto& m : w.lastContents) {
        OutboundMessage q = m;
        q.retryOwner = w.ownerId;
        q.retrySeq = ++w.nextSeq;
        w.tailSeq = q.retrySeq;
        upcomingQueues_[q.cmdQueue].push_back(std::move(q));
    }
}

Completion<std::optional<ResponseParams>> McuSerial::sendWithResponseBatch(
    std::vector<OutboundMessage> messages, const std::string& responseName,
    std::optional<uint8_t> oid, int retries)
{
    auto waiter = std::make_unique<ResponseWaiter>(reactor_);
    waiter->name = responseName;
    waiter->oid = oid;
    waiter->retriesLeft = retries;
    waiter->lastContents = messages;
    waiter->sendTime = reactor_.monotonic();
    waiter->retryTime = waiter->sendTime + kRetryBaseDelay;
    waiter->ownerId = nextOwnerId_++;
    retryOwners_[waiter->ownerId] = waiter.get();
    auto completion = waiter->completion;

    auto it = waiters_.insert(waiters_.end(), std::move(waiter));
    enqueueWaiterAttempt(**it);
    flushOutgoing();
    return completion;
}

void McuSerial::sendWithResponseCb(
    const std::string& formatStr, const std::string& responseName,
    ResponseCallback cb,
    const std::vector<protocol::ParamValue>& params, int retries)
{
    auto content = encodeMessage(formatStr, params);

    auto waiter = std::make_unique<ResponseWaiter>(reactor_);
    waiter->name = responseName;
    waiter->retriesLeft = retries;
    waiter->sendTime = reactor_.monotonic();
    waiter->retryTime = waiter->sendTime + kRetryBaseDelay;
    waiter->lastContents.push_back({std::move(content)});
    waiter->cb = std::move(cb);
    waiter->ownerId = nextOwnerId_++;
    retryOwners_[waiter->ownerId] = waiter.get();
    waiters_.push_back(std::move(waiter));
    enqueueWaiterAttempt(*waiters_.back());
    flushOutgoing();
}

void McuSerial::tagNextResponse(const std::string& responseName)
{
    taggedSendTimes_[responseName].push_back(reactor_.monotonic());
}

// ---------------------------------------------------------------------------
// Response handlers / stats
// ---------------------------------------------------------------------------

void McuSerial::registerResponse(ResponseCallback cb,
                                 const std::string& name,
                                 std::optional<uint8_t> oid)
{
    if (cb)
        handlers_[{name, oid}] = std::move(cb);
    else
        handlers_.erase({name, oid});
}

void McuSerial::setClockEst(double freq, double convTime, int64_t convClock)
{
    // serialqueue_set_clock_est -> clock_fill.
    clockEst_.estFreq = freq;
    clockEst_.convTime = convTime;
    clockEst_.convClock = convClock;
}

std::string McuSerial::stats() const
{
    if (!connected_)
        return "";
    return "pending=" + std::to_string(serialQueue_.pendingCount());
}

std::string McuSerial::dumpDebug() const
{
    if (!connected_)
        return "";
    return "serial stats: " + stats();
}

double McuSerial::getConstantFloat(const std::string& name) const
{
    auto it = dict_.constants().find(name);
    if (it == dict_.constants().end())
        throw McuError(warnPrefix_ + "Missing MCU constant '" + name + "'");
    if (auto i = std::get_if<int64_t>(&it->second))
        return static_cast<double>(*i);
    if (const auto* s = std::get_if<std::string>(&it->second)) {
        try {
            return std::stod(*s);
        } catch (...) {
        }
    }
    throw McuError(warnPrefix_ + "Non-numeric MCU constant '" + name + "'");
}

int64_t McuSerial::getConstantInt(const std::string& name) const
{
    auto it = dict_.constants().find(name);
    if (it == dict_.constants().end())
        throw McuError(warnPrefix_ + "Missing MCU constant '" + name + "'");
    if (auto i = std::get_if<int64_t>(&it->second))
        return *i;
    if (const auto* s = std::get_if<std::string>(&it->second)) {
        try {
            return std::stoll(*s);
        } catch (...) {
        }
    }
    throw McuError(warnPrefix_ + "Non-integer MCU constant '" + name + "'");
}


} // namespace tether::klipper::host
