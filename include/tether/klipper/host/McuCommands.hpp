#pragma once

/**
 * @file McuCommands.hpp
 * @brief MCU command/query wrapper classes (KLIPPY-023), porting the
 * CommandWrapper / CommandQueryWrapper / AsyncResponseWrapper helpers
 * from klippy/mcu.py onto McuSerial.
 *
 * - McuCommand wraps a dictionary command format plus a command queue;
 *   send() applies minclock/reqclock scheduling.
 * - McuQueryCommand wraps a command/response pair; send() returns a
 *   Task that completes with the decoded response parameters (upstream
 *   blocks on a reactor completion — here the caller co_awaits).
 * - AsyncResponseHandle is the unregisterable serial-response
 *   subscription returned by Mcu::registerSerialResponse.
 */

#include "tether/klipper/host/McuSerial.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/StatusTypes.hpp"
#include "tether/klipper/host/Errors.hpp"

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace tether::klipper::host {

class Mcu;

/// Upstream msgproto.error equivalent for wrapper lookups.
class McuCommandError : public McuError {
public:
    using McuError::McuError;
};

/**
 * @brief Upstream CommandWrapper: a looked-up command format bound to a
 * command queue. Construct via Mcu::lookupCommand (validates the format).
 */
class McuCommand {
public:
    McuCommand(McuSerial& serial, std::string formatStr,
               uint32_t cmdQueue = 0)
        : serial_(&serial), format_(std::move(formatStr)), cq_(cmdQueue)
    {
        tag_ = serial_->commandTag(format_);
        if (tag_ == 0)
            throw McuCommandError("Unknown command '" + format_ + "'");
    }

    /// Upstream CommandWrapper.send(data, minclock, reqclock).
    void send(const std::vector<protocol::ParamValue>& params = {},
              int64_t minClock = 0, int64_t reqClock = 0) const
    {
        serial_->send(format_, params, minClock, reqClock, cq_);
    }

    /// Upstream send_wait_ack (identical here; fileoutput maps to send).
    void sendWaitAck(const std::vector<protocol::ParamValue>& params = {},
                     int64_t minClock = 0, int64_t reqClock = 0) const
    {
        send(params, minClock, reqClock);
    }

    /// Upstream get_command_tag (msgid & 0xffffffff).
    uint32_t commandTag() const { return tag_; }
    const std::string& format() const { return format_; }
    uint32_t commandQueue() const { return cq_; }

private:
    McuSerial* serial_;
    std::string format_;
    uint32_t cq_;
    uint32_t tag_ = 0;
};

/**
 * @brief Upstream CommandQueryWrapper: command + expected response.
 * send() returns a Task<ResponseParams>; awaiting it yields the decoded
 * response or throws McuCommandError on timeout/serial error (upstream
 * printer.command_error). In fileoutput (debug) mode a dummy response
 * with zeroed fields is returned immediately.
 */
class McuQueryCommand {
public:
    /**
     * @param oid Optional oid filter on the response (upstream oid=).
     * @param isAsync Accepted for upstream parity; both paths are
     *        asynchronous in this port (the returned Task is awaited).
     */
    McuQueryCommand(McuSerial& serial, Mcu& mcu,
                    std::string cmdFormat, std::string respFormat,
                    std::optional<uint8_t> oid = std::nullopt,
                    uint32_t cmdQueue = 0, bool isAsync = false);

    /// Upstream send(data, minclock, reqclock, retry).
    Task<ResponseParams> send(
        const std::vector<protocol::ParamValue>& params = {},
        int64_t minClock = 0, int64_t reqClock = 0, bool retry = true) const;

    /// Upstream send_with_preface(preface_cmd, preface_data, data, ...).
    Task<ResponseParams> sendWithPreface(
        const McuCommand& prefaceCmd,
        const std::vector<protocol::ParamValue>& prefaceParams,
        const std::vector<protocol::ParamValue>& params = {},
        int64_t minClock = 0, int64_t reqClock = 0,
        bool retry = true) const;

    const std::string& responseName() const { return responseName_; }

private:
    McuSerial* serial_;
    Mcu* mcu_;
    std::string cmdFormat_;
    std::string respFormat_;
    std::string responseName_;
    std::optional<uint8_t> oid_;
    uint32_t cq_;
    bool isAsync_ = false;
};

/**
 * @brief Upstream AsyncResponseWrapper: a serial response subscription
 * that unregisters cleanly. Before config finalization a placeholder
 * callback is registered and the real callback is installed via a
 * post-init callback; afterwards the real callback registers directly.
 */
class AsyncResponseHandle {
public:
    AsyncResponseHandle(McuSerial& serial, Mcu& mcu,
                        ResponseCallback callback,
                        std::string msgFormat,
                        std::optional<uint8_t> oid = std::nullopt);
    ~AsyncResponseHandle();

    AsyncResponseHandle(const AsyncResponseHandle&) = delete;
    AsyncResponseHandle& operator=(const AsyncResponseHandle&) = delete;

    /// Upstream unregister(): remove the response handler.
    void unregister();

private:
    struct Impl;
    std::shared_ptr<Impl> impl_;
};

} // namespace tether::klipper::host
