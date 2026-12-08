#include "tether/klipper/motion/LookAheadQueue.hpp"

#include <algorithm>

namespace tether::klipper::motion {

namespace {

struct JunctionInfo {
    Move* move;
    double startV2;
    std::optional<double> cruiseV2;
    double nextStartV2;
};

} // namespace

LookAheadQueue::LookAheadQueue() = default;

void LookAheadQueue::reset()
{
    queue_.clear();
    junctionFlush_ = kLookaheadFlushTime;
}

void LookAheadQueue::setFlushTime(double flushTime)
{
    junctionFlush_ = flushTime;
}

bool LookAheadQueue::isEmpty() const
{
    return queue_.empty();
}

const Move* LookAheadQueue::getLast() const
{
    if (queue_.empty())
        return nullptr;
    return queue_.back().get();
}

Move* LookAheadQueue::getLast()
{
    if (queue_.empty())
        return nullptr;
    return queue_.back().get();
}

bool LookAheadQueue::addMove(std::unique_ptr<Move> move)
{
    queue_.push_back(std::move(move));
    if (queue_.size() == 1)
        return false;
    Move* m = queue_.back().get();
    m->calcJunction(*queue_[queue_.size() - 2]);
    junctionFlush_ -= m->minMoveT;
    return junctionFlush_ <= 0.;
}

std::vector<std::unique_ptr<Move>> LookAheadQueue::flush(bool lazy)
{
    junctionFlush_ = kLookaheadFlushTime;
    const bool updateFlushCount = lazy;
    const size_t flushCount0 = queue_.size();
    size_t flushCount = flushCount0;
    bool updating = updateFlushCount;

    std::vector<JunctionInfo> junctionInfo(flushCount0);
    double nextStartV2 = 0., nextMcrStartV2 = 0., peakCruiseV2 = 0.;
    size_t pendingCv2Assign = 0;
    for (size_t ii = flushCount0; ii-- > 0;) {
        Move* move = queue_[ii].get();
        const double reachableStartV2 = nextStartV2 + move->deltaV2;
        const double startV2 =
            std::min(move->maxStartV2, reachableStartV2);
        std::optional<double> cruiseV2;
        ++pendingCv2Assign;
        const double reachMcrStartV2 = nextMcrStartV2 + move->mcrDeltaV2;
        const double mcrStartV2 =
            std::min(move->maxMcrStartV2, reachMcrStartV2);
        if (mcrStartV2 < reachMcrStartV2) {
            if (mcrStartV2 + move->mcrDeltaV2 > nextMcrStartV2 ||
                pendingCv2Assign > 1) {
                if (updating && peakCruiseV2 != 0.) {
                    flushCount = ii + pendingCv2Assign;
                    updating = false;
                }
                peakCruiseV2 = (mcrStartV2 + reachMcrStartV2) * .5;
            }
            cruiseV2 = std::min({(startV2 + reachableStartV2) * .5,
                                 move->maxCruiseV2, peakCruiseV2});
            pendingCv2Assign = 0;
        }
        junctionInfo[ii] = {move, startV2, cruiseV2, nextStartV2};
        nextStartV2 = startV2;
        nextMcrStartV2 = mcrStartV2;
    }
    if (updating || !flushCount)
        return {};

    double prevCruiseV2 = 0.;
    for (size_t i = 0; i < flushCount; ++i) {
        const JunctionInfo& ji = junctionInfo[i];
        const double cruiseV2 =
            ji.cruiseV2.value_or(std::min(prevCruiseV2, ji.startV2));
        ji.move->setJunction(std::min(ji.startV2, cruiseV2), cruiseV2,
                             std::min(ji.nextStartV2, cruiseV2));
        prevCruiseV2 = cruiseV2;
    }

    std::vector<std::unique_ptr<Move>> res;
    res.reserve(flushCount);
    for (size_t i = 0; i < flushCount; ++i)
        res.push_back(std::move(queue_[i]));
    queue_.erase(queue_.begin(), queue_.begin() + flushCount);
    return res;
}

} // namespace tether::klipper::motion
