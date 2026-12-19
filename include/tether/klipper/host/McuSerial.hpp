#pragma once

/**
 * @file McuSerial.hpp
 * @brief Host-side serial reader (KLIPPY-021), porting klippy/serialhdl.py
 * SerialReader onto the reactor: transport pump, identify/data-dictionary
 * download, reliable command sending via SerialQueue, named response
 * dispatch, and send-with-response retry.
 *
 * Upstream runs a C serialqueue thread; here the reactor drives the
 * transport (registerFd when the transport exposes a native fd, otherwise
 * a periodic poll timer) and SerialQueue provides ack/RTO retransmit.
 */

#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/StatusTypes.hpp"
#include "tether/klipper/host/McuClockSync.hpp"
#include "tether/klipper/transport/IByteStreamTransport.hpp"
#include "tether/klipper/reliability/SerialQueue.hpp"
#include "tether/klipper/protocol/DataDictionary.hpp"
#include "tether/klipper/protocol/CommandTable.hpp"
#include "tether/klipper/protocol/BlockReader.hpp"
#include "tether/klipper/protocol/IdentifyProtocol.hpp"

#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace tether::klipper::host {

/// Decoded response parameters: named values plus '#'-prefixed metadata
/// ('#name', '#msgid', '#sent_time', '#receive_time'), matching the dict
/// upstream handlers consume.
using ResponseParams = StatusMap;
using ResponseCallback = std::function<void(const ResponseParams&)>;

/**
 * @brief One queued outbound message (KLIPPY-023), the C++ counterpart of
 * upstream serialqueue_send(min_clock, req_clock, cmd_queue): minClock
 * holds the message until the device has acknowledged all traffic
 * scheduled before that MCU clock; reqClock is the target MCU clock at
 * which the message should reach the device (sent up to
 * MIN_REQTIME_DELTA early, matching serialqueue.c).
 */
struct OutboundMessage {
    std::vector<uint8_t> content;
    int64_t minClock = 0;
    int64_t reqClock = 0;
    uint32_t cmdQueue = 0;
    // ResponseWaiter owner tracking (0 = untracked): upstream
    // raw_send_wait_ack blocks until the tail command is transmitted
    // before a query retry may resend; retryOwner/retrySeq identify the
    // queued copy so flushOutgoing can mark the attempt's tail sent.
    uint64_t retryOwner = 0;
    uint64_t retrySeq = 0;
};

class McuSerial {
public:
    /**
     * @param reactor Reactor owning timers/fd registration (reactor thread).
     * @param transport Byte-stream transport (already constructed; opened
     *        by connect()).
     * @param mcuName MCU instance name for warnings ("" for primary).
     */
    McuSerial(Reactor& reactor,
              std::shared_ptr<transport::IByteStreamTransport> transport,
              std::string mcuName = {});
    ~McuSerial();

    McuSerial(const McuSerial&) = delete;
    McuSerial& operator=(const McuSerial&) = delete;

    // -- Connection ---------------------------------------------------------

    /**
     * @brief Open the transport and download the data dictionary.
     *
     * Reactor-driven equivalent of upstream _start_session + identify
     * exchange. Sends identify requests until the device returns an empty
     * chunk, then installs the dictionary. Invokes onConnect() on success.
     * Retries transport open every 5s for up to 90s like upstream.
     */
    void connect();
    /**
     * @brief Upstream serialhdl.connect_file + msgparser.process_identify
     *        (decompress=False): klippy debugoutput mode. Installs the data
     *        dictionary parsed from the raw JSON file bytes and opens the
     *        (file-backed) transport; no identify handshake, nothing is
     *        ever read back. Invokes onConnect() on success.
     * @throws McuError on missing JSON support, dictionary parse failure,
     *         or transport open failure.
     */
    void connectFileOutput(std::string_view dictJson);
    /**
     * @brief Upstream serialhdl.connect_canbus: SocketCAN attach for a
     *        CAN-bus MCU.  Validates the 48-bit hex UUID, resolves
     *        txid = nodeid*2+256, sends the 0x3f0 SET_NODEID admin
     *        frame, then runs the 'c'-session handshake.
     * @throws McuError on invalid UUID or when no CAN transport is
     *         available (P6.3 implements the SocketCAN data plane).
     */
    void connectCanbus(const std::string& canbusUuid, int nodeid,
                       const std::string& iface);
    /// Upstream disconnect(): stop pump, close transport, fail waiters.
    void disconnect();
    bool isConnected() const { return connected_; }
    const std::string& mcuName() const { return mcuName_; }

    /// Serial device path for upstream serialhdl line-control sequences
    /// (stk500v2_leave / *_reset), or nullptr for non-UART transports.
    const std::string* serialDevicePath() const {
        return transport_ ? transport_->serialDevicePath() : nullptr;
    }
    /// Configured UART baud (0 for non-serial transports).
    uint32_t serialBaud() const {
        return transport_ ? transport_->serialBaud() : 0;
    }

    /// Called once after the dictionary is installed (upstream
    /// 'klippy:mcu_identify' is emitted by the Printer afterwards).
    void setOnConnect(std::function<void()> cb) { onConnect_ = std::move(cb); }
    void setOnDisconnect(std::function<void()> cb) {
        onDisconnect_ = std::move(cb);
    }

    // -- Dictionary ---------------------------------------------------------
    const protocol::DataDictionary& dict() const { return dict_; }
    protocol::DataDictionary& dict() { return dict_; }

    /// Upstream get_constant_float: CLOCK_FREQ etc. Throws McuError when
    /// the constant is absent or non-numeric.
    double getConstantFloat(const std::string& name) const;
    int64_t getConstantInt(const std::string& name) const;
    const std::map<std::string, protocol::ConstantValue>& constants()
        const { return dict_.constants(); }
    const std::vector<protocol::Enumeration>& enumerations() const {
        return dict_.enumerations();
    }
    std::string version() const { return dict_.version(); }
    std::string buildVersions() const { return dict_.buildVersions(); }
    /// Upstream msgparser kconfig — the identify JSON "kconfig" value
    /// (defconfig text on real firmware). std::nullopt when the device
    /// dictionary does not carry the key, matching upstream `data.get`.
    const std::optional<std::string>& kconfig() const { return dict_.kconfig(); }

    // -- Sending --------------------------------------------------------------

    /**
     * @brief Encode a command without sending (msgproto lookup_command +
     * encode). Throws McuError on unknown command or encode failure.
     */
    std::vector<uint8_t> encodeMessage(
        const std::string& formatStr,
        const std::vector<protocol::ParamValue>& params = {});

    /**
     * @brief Encode and queue a command (upstream serial.send /
     * raw_send with minclock/reqclock/cmd_queue).
     */
    void send(const std::string& formatStr,
              const std::vector<protocol::ParamValue>& params = {},
              int64_t minClock = 0, int64_t reqClock = 0,
              uint32_t cmdQueue = 0);

    /// Upstream raw_send: queue already-encoded message content.
    void rawSend(const std::vector<uint8_t>& content,
                 int64_t minClock = 0, int64_t reqClock = 0,
                 uint32_t cmdQueue = 0);
    void rawSend(const OutboundMessage& msg);

    /// Upstream serial.get_default_command_queue().
    uint32_t defaultCommandQueue() { return 0; }

    /// Upstream msgparser.lookup_msgid(msgformat) & 0xffffffff.
    /// Returns the wire msgid of a command format (0 when unknown).
    uint32_t commandTag(const std::string& formatStr) const;

    /**
     * @brief Upstream msgparser.create_command + send: parse a full command
     * line ("name param=value param=value") against the dictionary and
     * queue it. Used for MCU config commands which are stored as strings.
     * @throws McuError on unknown command, missing/extra params, or bad
     *         value syntax.
     */
    void sendCommandLine(const std::string& cmdline);

    /// Opaque command-queue id (upstream serialqueue_alloc_commandqueue).
    /// Tags are only used for stats/debug; ordering is preserved globally.
    using CommandQueueId = uint32_t;
    CommandQueueId allocCommandQueue() { return nextQueueId_++; }

    /**
     * @brief Send a command and complete with the named response
     * (upstream send_with_response / SerialRetryCommand).
     *
     * All parameter words of @p formatStr are sent; the response matching
     * @p responseName (first word of the response format) completes the
     * result. Retries up to @p retries times with exponential backoff
     * (10ms doubling). The returned optional is nullopt on failure.
     */
    Completion<std::optional<ResponseParams>> sendWithResponse(
        const std::string& formatStr, const std::string& responseName,
        const std::vector<protocol::ParamValue>& params = {},
        int retries = 5, bool waitAck = true,
        std::optional<uint8_t> oid = std::nullopt,
        int64_t minClock = 0, int64_t reqClock = 0,
        uint32_t cmdQueue = 0);

    /**
     * @brief Batch variant (upstream CommandQueryWrapper.send_with_preface):
     * all encoded messages are queued as one logical command; the named
     * response completes the result and retries resend the whole batch.
     */
    Completion<std::optional<ResponseParams>> sendWithResponseBatch(
        std::vector<OutboundMessage> messages,
        const std::string& responseName,
        std::optional<uint8_t> oid = std::nullopt,
        int retries = 5);

    /**
     * @brief Callback variant of sendWithResponse for internal state
     * machines (klippy:connect config flow).
     */
    void sendWithResponseCb(const std::string& formatStr,
                            const std::string& responseName,
                            ResponseCallback cb,
                            const std::vector<protocol::ParamValue>& params = {},
                            int retries = 5);

    /**
     * @brief Tag the next expected response of @p responseName with the
     * current monotonic time as '#sent_time' (clocksync periodic queries).
     * Responses consume tags FIFO; untagged responses get '#sent_time'=0
     * (upstream retransmit/unknown-sent-time case).
     */
    void tagNextResponse(const std::string& responseName);

    // -- Response handlers ----------------------------------------------------

    /**
     * @brief Register/unregister a response callback.
     * @param name Response message name (first word of response format).
     * @param oid  Optional oid filter (upstream register_response oid).
     */
    void registerResponse(ResponseCallback cb, const std::string& name,
                          std::optional<uint8_t> oid = std::nullopt);

    // -- Timing / stats ---------------------------------------------------------

    /// Upstream serialqueue_set_clock_est: store the host<->MCU clock
    /// estimate used for minclock/reqclock send gating and trdispatch.
    void setClockEst(double freq, double convTime, int64_t convClock);
    /// Current clock estimate (identity estimate before clocksync lands).
    const ClockEstimate& clockEstimate() const { return clockEst_; }
    /// Liveness token: expires when this McuSerial is destroyed. Async
    /// response handles captured during teardown use it to skip
    /// unregistering into a dead serial.
    std::weak_ptr<bool> livenessToken() const { return liveness_; }
    /// Estimated MCU clock at the current reactor monotonic time.
    int64_t currentClock() const
    {
        return clockFromTime(clockEst_, reactor_.monotonic());
    }

    /// Periodic housekeeping: retransmit check + fd-less transport pump.
    /// Driven by an internal reactor timer.
    void pump();

    /// Upstream stats(): short status string ("" when not connected).
    std::string stats() const;
    /// Upstream dump_debug().
    std::string dumpDebug() const;

private:
    void startSession();
    void sendIdentifyRequest();
    void handleBlock(const protocol::MessageBlock& block);
    void handleContent(const std::vector<uint8_t>& content);
    void dispatchDecoded(const protocol::DecodedMessage& msg,
                         std::span<const uint8_t> rawContent,
                         double receiveTime);
    void flushOutgoing();

    struct ResponseWaiter {
        explicit ResponseWaiter(Reactor& reactor) : completion(reactor) {}
        std::string name;
        std::optional<uint8_t> oid;
        ResponseCallback cb;                    ///< may be empty -> completion
        Completion<std::optional<ResponseParams>> completion;
        int retriesLeft = 0;
        double retryTime = 0.;
        double retryDelay = 0.010;
        double sendTime = 0.;                   ///< monotonic at (re)send
        std::vector<OutboundMessage> lastContents;
        bool waitAck = true;
        // wait_ack tracking: ownerId keys retryOwners_; tailSeq is the
        // retrySeq of the current attempt's last queued message;
        // tailSent flips when flushOutgoing transmits that copy.
        uint64_t ownerId = 0;
        uint64_t nextSeq = 0;
        uint64_t tailSeq = 0;
        bool tailSent = false;
    };

    Reactor& reactor_;
    std::shared_ptr<transport::IByteStreamTransport> transport_;
    std::string mcuName_;
    std::string warnPrefix_;

    reliability::SerialQueue serialQueue_;
    protocol::BlockReader blockReader_;
    protocol::DataDictionary dict_;
    std::unique_ptr<protocol::CommandTable> commandTable_;

    // Response handlers keyed (name, oid).
    std::map<std::pair<std::string, std::optional<uint8_t>>, ResponseCallback>
        handlers_;
    // One-shot waiters (sendWithResponse).
    std::vector<std::unique_ptr<ResponseWaiter>> waiters_;
    // ownerId -> live waiter for wait_ack tail tracking; entries are
    // removed when the waiter completes so stale queued copies cannot
    // dereference a destroyed waiter.
    std::unordered_map<uint64_t, ResponseWaiter*> retryOwners_;
    uint64_t nextOwnerId_ = 1;
    void enqueueWaiterAttempt(ResponseWaiter& w);
    // FIFO of tagged send-times per response name.
    std::map<std::string, std::deque<double>> taggedSendTimes_;
    // Responses that arrived while no handler/waiter existed are dropped
    // (upstream handle_default only logs).

    // Identify state.
    protocol::IdentifyClient identifyClient_;
    bool identifying_ = false;
    bool connectRequested_ = false;
    double identifyDeadline_ = 0.;
    double openDeadline_ = 0.;
    double nextOpenRetry_ = 0.;

    // Outgoing queues drained through the serial window. Upstream
    // serialqueue.c keeps one upcoming/ready FIFO pair per command_queue:
    // messages promote upcoming->ready once ack_clock >= min_clock, and
    // the sender picks the ready queue head with the lowest req_clock.
    // A far-future message on one queue must not block other queues.
    std::map<uint32_t, std::deque<OutboundMessage>> upcomingQueues_;
    std::map<uint32_t, std::deque<OutboundMessage>> readyQueues_;
    ClockEstimate clockEst_;
    CommandQueueId nextQueueId_ = 1;

    // Reactor registrations (TimerHandle/FdHandle are namespace-level
    // aliases in Reactor.hpp, not nested types).
    FdHandle fdHandle_;
    TimerHandle pumpTimer_;
    TimerHandle retryTimer_;
    bool useFd_ = false;

    bool connected_ = false;
    bool disconnecting_ = false;
    /// True after connectCanbus — selects CANBUS_FREQUENCY wire model.
    bool canSession_ = false;
    std::shared_ptr<bool> liveness_ = std::make_shared<bool>(true);
    std::function<void()> onConnect_;
    std::function<void()> onDisconnect_;
};

} // namespace tether::klipper::host
