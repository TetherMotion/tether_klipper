/**
 * @file Posdrive.hpp
 * @brief Posdrive object: device-side handler for direct position+velocity
 *        feedforward servo drives.
 *
 * @details
 * The posdrive object is the servo-drive counterpart of the stepper object.
 * Instead of `queue_step` pulse trains the host transmits absolute position
 * setpoints with velocity feedforward at adaptively spaced times (sparse
 * during constant velocity motion, dense during accelerations — see
 * klippy/chelper/poscompress.c in the MetexonKlipper host tree and
 * docs/Posdrive_Protocol.md there).
 *
 * Wire format of the `data` parameter of `queue_posdrive`:
 * a sequence of `count` records, one per segment endpoint:
 *   dt   - unsigned varint: mcu ticks since the previous endpoint
 *   dpos - zigzag varint: signed position delta over the segment [units]
 *   vel  - zigzag varint: velocity feedforward of the segment in
 *          position-units per second * 65536 (Q16.16 fixed point)
 * Varints are little-endian 7-bit groups (LSB group first, bit 7 =
 * continuation). Positions are tracked in a 64-bit accumulator.
 *
 * The drive is expected to linearly interpolate the position between two
 * consecutive endpoints; the velocity value is the exact slope of the
 * segment and is applied as feedforward. If the host stream underruns, the
 * object coasts autonomously (extrapolating with the last velocity) for up
 * to `underrunTicks` before reporting an error via the error callback.
 */

#pragma once

#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <vector>

namespace tether::klipper::objects {

/**@brief One decoded setpoint batch as received in a queue_posdrive message. */
struct PosdriveBatch {
    uint32_t firstClock = 0; /**< MCU clock of first endpoint in batch */
    uint8_t count = 0; /**< Number of records in data */
    std::vector<uint8_t> data; /**< Concatenated varint records */
};

/**
 * @brief Device-side posdrive handler.
 *
 * Consumes queue_posdrive batches, chains the (dt, dpos, vel) segments in a
 * 64-bit position accumulator, offers interpolation queries for the cyclic
 * drive update, and implements the underrun coasting window.
 *
 * The object itself is time-agnostic: the application advances it by calling
 * tick() with the current MCU clock (typically once per fieldbus cycle).
 */
class Posdrive {
public:
    /**
     * @brief Output hook invoked whenever a new segment becomes active.
     * Parameters: oid, startPos, endPos, startClock, endClock, velQ16.
     * Purely informational (logging/tests) - the cyclic path uses
     * interpolatedPosition()/currentVelQ16().
     */
    using SegmentCallback =
        std::function<void(uint8_t oid, int64_t startPos, int64_t endPos,
                           uint32_t startClock, uint32_t endClock, int64_t velQ16)>;

    /**
     * @brief Coast hook invoked while the stream is underrun (once per tick).
     * Parameters: oid, extrapolated position, last velQ16.
     */
    using CoastCallback =
        std::function<void(uint8_t oid, int64_t pos, int64_t velQ16)>;

    /**
     * @brief Error hook invoked when the underrun tolerance is exceeded.
     * Parameters: oid.
     */
    using ErrorCallback = std::function<void(uint8_t oid)>;

    explicit Posdrive(uint8_t oid) : oid_(oid) {}

    uint8_t oid() const { return oid_; }

    /**@brief Set the underrun tolerance window in MCU ticks. */
    void setUnderrunTicks(uint32_t ticks) { underrunTicks_ = ticks; }
    uint32_t underrunTicks() const { return underrunTicks_; }

    void setSegmentCallback(SegmentCallback cb) { segmentCb_ = std::move(cb); }
    void setCoastCallback(CoastCallback cb) { coastCb_ = std::move(cb); }
    void setErrorCallback(ErrorCallback cb) { errorCb_ = std::move(cb); }

    /**
     * @brief Reset the stream anchor (reset_posdrive_clock).
     * @param clock MCU clock of the anchor (host sends 0 for "now", the
     *              caller resolves that before invoking this).
     * @param pos   Absolute position at the anchor.
     */
    void resetAnchor(uint32_t clock, int32_t pos);

    /**
     * @brief Enqueue a batch of setpoint records (queue_posdrive).
     * @param batch Decoded batch (first clock, count, raw record bytes).
     * @return false if the batch is malformed (varint overrun).
     */
    bool enqueueBatch(const PosdriveBatch& batch);

    /**
     * @brief Advance the object to the given MCU clock.
     *
     * Consumes segment endpoints whose time has passed, enters/leaves
     * coasting state, and invokes the coast/error callbacks.
     *
     * @param now32 Current MCU clock (32 bit, wraps naturally).
     */
    void tick(uint32_t now32);

    /**
     * @brief Interpolated position at the given MCU clock.
     *
     * Within a segment: linear interpolation between its endpoints. While
     * coasting: extrapolation with the last velocity. Otherwise the last
     * endpoint position.
     *
     * @param now32 MCU clock to evaluate at.
     * @return Position in units (64 bit accumulator value).
     */
    int64_t interpolatedPosition(uint32_t now32) const;

    /**@return The velocity feedforward of the active segment (Q16.16 units/s). */
    int64_t currentVelQ16() const { return segVelQ16_; }

    /**@return True while coasting (stream underrun within tolerance). */
    bool coasting() const { return coasting_; }

    /**@return True if the underrun tolerance was exceeded (latched). */
    bool underrunError() const { return underrunError_; }

    /**@return MCU clock of the last endpoint received (queue reporting). */
    uint32_t lastEndClock() const { return lastEndClock_; }

    /**@return Position of the last endpoint received (queue reporting). */
    int64_t lastEndPos() const { return lastEndPos_; }

    /**@return Number of batches still fully or partially queued. */
    size_t pendingBatches() const;

private:
    struct BatchState {
        uint32_t firstClock = 0;
        uint8_t count = 0;
        uint8_t idx = 0;      /**< next record index to consume */
        size_t pos = 0;       /**< decode cursor in data */
        std::vector<uint8_t> data;
    };

    /**@brief Decode the next record from the queue; false if queue empty.
     * Caller must hold mutex_. */
    bool decodeNext();

    /**@brief Interpolation core without locking. Caller must hold mutex_. */
    int64_t interpolateUnlocked(uint32_t now32) const;

    /**
     * @brief Serialises tick/enqueue/reset against interpolation queries.
     * The device handlers run on the pump thread while interpolation
     * queries typically come from a real-time fieldbus thread.
     */
    mutable std::mutex mutex_;

    /**@brief Unsigned varint decode (LE 7-bit groups); false on overrun. */
    static bool decodeUvarint(const uint8_t*& p, const uint8_t* end, uint32_t& out);
    /**@brief Zigzag varint decode; false on overrun. */
    static bool decodeSvarint(const uint8_t*& p, const uint8_t* end, int64_t& out);

    uint8_t oid_;
    uint32_t underrunTicks_ = 0;

    std::deque<BatchState> queue_;

    // Active segment: interpolate (segStartClock, segStartPos) ->
    // (segEndClock, segEndPos).
    uint32_t segStartClock_ = 0, segEndClock_ = 0;
    int64_t segStartPos_ = 0, segEndPos_ = 0;
    int64_t segVelQ16_ = 0;
    bool haveSeg_ = false;

    // Stream state: last endpoint handed to the drive.
    uint32_t lastEndClock_ = 0;
    int64_t lastEndPos_ = 0;
    int64_t lastVelQ16_ = 0;

    bool coasting_ = false;
    bool underrunError_ = false;

    SegmentCallback segmentCb_;
    CoastCallback coastCb_;
    ErrorCallback errorCb_;
};

} // namespace tether::klipper::objects
