/**
 * @file Posdrive.cpp
 * @brief Posdrive object implementation (see Posdrive.hpp).
 */

#include "tether/klipper/objects/Posdrive.hpp"

namespace tether::klipper::objects {

namespace {

// Forward time difference with natural 32-bit wraparound.
inline int32_t timeDiff(uint32_t a, uint32_t b) {
    return static_cast<int32_t>(a - b);
}

inline bool timeBefore(uint32_t a, uint32_t b) {
    return timeDiff(a, b) < 0;
}

// Velocity feedforward magnitude below which the axis counts as stationary
// for pause handling: 1 unit/second in Q16.16.
constexpr int64_t kStationaryVelQ16 = 65536;

} // namespace

bool Posdrive::decodeUvarint(const uint8_t*& p, const uint8_t* end, uint32_t& out) {
    uint32_t v = 0;
    uint8_t shift = 0;
    for (;;) {
        if (p >= end || shift > 28) return false;
        uint8_t c = *p++;
        v |= static_cast<uint32_t>(c & 0x7f) << shift;
        if (!(c & 0x80)) break;
        shift += 7;
    }
    out = v;
    return true;
}

bool Posdrive::decodeSvarint(const uint8_t*& p, const uint8_t* end, int64_t& out) {
    uint64_t z = 0;
    uint8_t shift = 0;
    for (;;) {
        if (p >= end || shift > 63) return false;
        uint8_t c = *p++;
        z |= static_cast<uint64_t>(c & 0x7f) << shift;
        shift += 7;
        if (!(c & 0x80)) break;
    }
    out = static_cast<int64_t>(z >> 1) ^ -static_cast<int64_t>(z & 1);
    return true;
}

void Posdrive::resetAnchor(uint32_t clock, int32_t pos) {
    std::lock_guard<std::mutex> lk(mutex_);
    queue_.clear();
    segStartClock_ = segEndClock_ = clock;
    segStartPos_ = segEndPos_ = pos;
    segVelQ16_ = 0;
    haveSeg_ = false;
    lastEndClock_ = clock;
    lastEndPos_ = pos;
    lastVelQ16_ = 0;
    coasting_ = false;
    underrunError_ = false;
}

bool Posdrive::enqueueBatch(const PosdriveBatch& batch) {
    std::lock_guard<std::mutex> lk(mutex_);
    if (!batch.count) return true;
    BatchState bs;
    bs.firstClock = batch.firstClock;
    bs.count = batch.count;
    bs.data = batch.data;
    queue_.push_back(std::move(bs));
    return true;
}

bool Posdrive::decodeNext() {
    for (;;) {
        if (queue_.empty()) return false;
        BatchState& bs = queue_.front();
        if (bs.idx < bs.count) {
            const uint8_t* p = bs.data.data() + bs.pos;
            const uint8_t* end = bs.data.data() + bs.data.size();
            uint32_t dt = 0;
            int64_t dpos = 0, velQ16 = 0;
            if (!decodeUvarint(p, end, dt) ||
                !decodeSvarint(p, end, dpos) ||
                !decodeSvarint(p, end, velQ16)) {
                // Malformed batch - drop it rather than desynchronising.
                queue_.pop_front();
                return false;
            }
            bs.pos = static_cast<size_t>(p - bs.data.data());
            const bool firstOfBatch = bs.idx == 0;
            bs.idx++;
            const bool batchDone = bs.idx >= bs.count;
            // Advance the stream segment.  The batch clock is the absolute
            // MCU clock of the FIRST endpoint in the batch (see poscompress.c
            // on the host): anchoring it keeps the stream synchronised in
            // absolute time even when the host rewinds/restarts the chain
            // (stream start, homing resets).  Positions always chain
            // cumulatively - they are continuous across batch boundaries by
            // design.
            if (firstOfBatch) {
                segEndClock_ = bs.firstClock;
                segStartClock_ = bs.firstClock - dt;
            } else {
                segStartClock_ = segEndClock_;
                segEndClock_ += dt;
            }
            segStartPos_ = segEndPos_;
            segEndPos_ += dpos;
            segVelQ16_ = velQ16;
            haveSeg_ = true;
            lastEndClock_ = segEndClock_;
            lastEndPos_ = segEndPos_;
            lastVelQ16_ = segVelQ16_;
            if (segmentCb_) {
                segmentCb_(oid_, segStartPos_, segEndPos_,
                           segStartClock_, segEndClock_, segVelQ16_);
            }
            if (batchDone) {
                // Batch fully consumed - release it immediately (frees the
                // host flow control slot from the device's perspective).
                queue_.pop_front();
            }
            return true;
        }
        // Batch fully consumed - release it (frees the host flow control slot
        // from the device's perspective).
        queue_.pop_front();
    }
}

void Posdrive::tick(uint32_t now32) {
    std::lock_guard<std::mutex> lk(mutex_);
    if (underrunError_) return;

    for (;;) {
        if (coasting_) {
            if (!queue_.empty()) {
                // Stream resumed.
                coasting_ = false;
                continue;
            }
            // Print-pause semantics: when the last velocity is (nearly) zero
            // the axis is stationary and coasting means "hold position",
            // which is exactly what the drive does anyway - a legitimate
            // pause must never raise an underrun error.  The tolerance window
            // only applies while the extrapolated motion would physically
            // diverge (non-zero velocity).
            bool stationary = lastVelQ16_ > -kStationaryVelQ16
                              && lastVelQ16_ < kStationaryVelQ16;
            if (!stationary) {
                int32_t coasted = timeDiff(now32, lastEndClock_);
                if (coasted >= 0 &&
                    static_cast<uint32_t>(coasted) >= underrunTicks_) {
                    underrunError_ = true;
                    if (errorCb_) errorCb_(oid_);
                    return;
                }
            }
            if (coastCb_) {
                coastCb_(oid_, interpolateUnlocked(now32), lastVelQ16_);
            }
            return;
        }

        if (haveSeg_ && timeBefore(now32, segEndClock_)) return;
        if (!decodeNext()) {
            // Host stream underrun: enter coasting mode if anything was ever
            // fed to the drive, then evaluate the coasting state immediately.
            if (haveSeg_) {
                coasting_ = true;
                continue;
            }
            return;
        }
    }
}

int64_t Posdrive::interpolatedPosition(uint32_t now32) const {
    std::lock_guard<std::mutex> lk(mutex_);
    return interpolateUnlocked(now32);
}

int64_t Posdrive::interpolateUnlocked(uint32_t now32) const {
    if (!haveSeg_) return lastEndPos_;

    // Coasting or past the segment end: extrapolate with the segment slope.
    if (!timeBefore(now32, segEndClock_)) {
        int64_t dt = static_cast<int32_t>(now32 - segEndClock_);
        if (dt <= 0) return segEndPos_;
        // velQ16 units/second over dt ticks - need tick rate; approximate
        // with the segment slope instead (exact within the segment and
        // continuous at the boundary).
        int64_t segDt = static_cast<int32_t>(segEndClock_ - segStartClock_);
        if (segDt <= 0) return segEndPos_;
        int64_t dp = segEndPos_ - segStartPos_;
        return segEndPos_ + (dp * dt) / segDt;
    }
    int64_t dtTotal = static_cast<int32_t>(segEndClock_ - segStartClock_);
    if (dtTotal <= 0) return segEndPos_;
    int64_t dtNow = static_cast<int32_t>(now32 - segStartClock_);
    if (dtNow <= 0) return segStartPos_;
    int64_t dp = segEndPos_ - segStartPos_;
    return segStartPos_ + (dp * dtNow + dtTotal / 2) / dtTotal;
}

size_t Posdrive::pendingBatches() const {
    std::lock_guard<std::mutex> lk(mutex_);
    return queue_.size();
}

} // namespace tether::klipper::objects
