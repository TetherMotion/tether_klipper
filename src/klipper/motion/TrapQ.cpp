#include "tether/klipper/motion/TrapQ.hpp"

namespace tether::klipper::motion {

TrapQ::TrapQ()
{
    // Head sentinel (print_time = -1) and tail sentinel (print_time =
    // kNeverTime once checked, 0 marking "stale").  The tail sentinel's
    // moveT is kNeverTime — upstream trapq_alloc sets
    // tail_sentinel->move_t = NEVER_TIME so the sentinel acts as an
    // infinite null move holding the final position: the pressure-
    // advance and input-shaper cross-move integration windows terminate
    // there instead of walking past the end of motion.
    TrapqMove head;
    head.printTime = -1.;
    moves_.push_back(head);
    TrapqMove tail;
    tail.printTime = kNeverTime;
    tail.moveT = kNeverTime;
    moves_.push_back(tail);
}

TrapQ::~TrapQ() = default;

double TrapQ::moveGetDistance(const TrapqMove& m, double moveTime)
{
    return (m.startV + m.halfAccel * moveTime) * moveTime;
}

Coord TrapQ::moveGetCoord(const TrapqMove& m, double moveTime)
{
    const double moveDist = moveGetDistance(m, moveTime);
    return Coord{
        .x = m.startPos.x + m.axesR.x * moveDist,
        .y = m.startPos.y + m.axesR.y * moveDist,
        .z = m.startPos.z + m.axesR.z * moveDist,
    };
}

void TrapQ::checkSentinels()
{
    TrapqMove& tailSentinel = moves_.back();
    if (tailSentinel.printTime != 0.)
        // Already up to date
        return;
    // Last real move is the element before the tail sentinel.
    auto tailIt = std::prev(moves_.end());
    auto prevIt = std::prev(tailIt);
    const TrapqMove& headSentinel = moves_.front();
    if (prevIt == moves_.begin()) {
        // No moves at all on this list
        tailSentinel.printTime = kNeverTime;
        return;
    }
    const TrapqMove& m = *prevIt;
    tailSentinel.printTime = m.printTime + m.moveT;
    tailSentinel.startPos = moveGetCoord(m, m.moveT);
    (void)headSentinel;
}

void TrapQ::addMove(TrapqMove&& m)
{
    auto tailIt = std::prev(moves_.end());
    auto prevIt = std::prev(tailIt);
    const TrapqMove& prev = *prevIt;
    if (prev.printTime + prev.moveT < m.printTime) {
        // Add a null move to fill time gap
        TrapqMove nullMove;
        nullMove.startPos = m.startPos;
        if (prev.printTime <= 0. && m.printTime > kMaxNullMove)
            // Limit the first null move to improve numerical stability
            nullMove.printTime = m.printTime - kMaxNullMove;
        else
            nullMove.printTime = prev.printTime + prev.moveT;
        nullMove.moveT = m.printTime - nullMove.printTime;
        moves_.insert(tailIt, std::move(nullMove));
    }
    moves_.insert(tailIt, std::move(m));
    moves_.back().printTime = 0.; // mark tail sentinel stale
}

void TrapQ::append(double printTime, double accelT, double cruiseT,
                   double decelT, double startPosX, double startPosY,
                   double startPosZ, double axesRX, double axesRY,
                   double axesRZ, double startV, double cruiseV,
                   double accel)
{
    Coord startPos{.x = startPosX, .y = startPosY, .z = startPosZ};
    const Coord axesR{.x = axesRX, .y = axesRY, .z = axesRZ};
    if (accelT) {
        TrapqMove m;
        m.printTime = printTime;
        m.moveT = accelT;
        m.startV = startV;
        m.halfAccel = .5 * accel;
        m.startPos = startPos;
        m.axesR = axesR;
        const Coord endPos = moveGetCoord(m, accelT);
        addMove(std::move(m));

        printTime += accelT;
        startPos = endPos;
    }
    if (cruiseT) {
        TrapqMove m;
        m.printTime = printTime;
        m.moveT = cruiseT;
        m.startV = cruiseV;
        m.halfAccel = 0.;
        m.startPos = startPos;
        m.axesR = axesR;
        const Coord endPos = moveGetCoord(m, cruiseT);
        addMove(std::move(m));

        printTime += cruiseT;
        startPos = endPos;
    }
    if (decelT) {
        TrapqMove m;
        m.printTime = printTime;
        m.moveT = decelT;
        m.startV = cruiseV;
        m.halfAccel = -.5 * accel;
        m.startPos = startPos;
        m.axesR = axesR;
        addMove(std::move(m));
    }
}

void TrapQ::finalizeMoves(double printTime, double clearHistoryTime)
{
    auto headIt = moves_.begin();
    auto tailIt = std::prev(moves_.end());
    // Move expired moves from main "moves" list to "history" list
    for (;;) {
        auto mIt = std::next(headIt);
        if (mIt == tailIt) {
            moves_.back().printTime = kNeverTime;
            break;
        }
        const TrapqMove& m = *mIt;
        if (m.printTime + m.moveT > printTime)
            break;
        if (m.startV != 0. || m.halfAccel != 0.)
            history_.push_front(std::move(*mIt));
        moves_.erase(mIt);
    }
    // Free old moves from history list
    if (history_.empty())
        return;
    // `history_` is newest-first; the most recent entry is always kept.
    auto latestIt = history_.begin();
    for (;;) {
        auto mIt = std::prev(history_.end());
        if (mIt == latestIt)
            break;
        const TrapqMove& m = *mIt;
        if (m.printTime + m.moveT > clearHistoryTime)
            break;
        history_.erase(mIt);
    }
}

void TrapQ::setPosition(double printTime, double posX, double posY,
                        double posZ)
{
    // Flush all moves from trapq
    finalizeMoves(kNeverTime, 0.);

    // Prune any moves in the trapq history that were interrupted
    while (!history_.empty()) {
        TrapqMove& m = history_.front();
        if (m.printTime < printTime) {
            if (m.printTime + m.moveT > printTime)
                m.moveT = printTime - m.printTime;
            break;
        }
        history_.pop_front();
    }

    // Add a marker to the trapq history
    TrapqMove m;
    m.printTime = printTime;
    m.startPos = Coord{.x = posX, .y = posY, .z = posZ};
    history_.push_front(std::move(m));
}

namespace {

void copyPullMove(PullMove& p, const TrapqMove& m)
{
    p.printTime = m.printTime;
    p.moveT = m.moveT;
    p.startV = m.startV;
    p.accel = 2. * m.halfAccel;
    p.startX = m.startPos.x;
    p.startY = m.startPos.y;
    p.startZ = m.startPos.z;
    p.xR = m.axesR.x;
    p.yR = m.axesR.y;
    p.zR = m.axesR.z;
}

} // namespace

int TrapQ::extractOld(PullMove* out, int max, double startTime,
                      double endTime) const
{
    int res = 0;
    // Queue moves, newest first. Skip the tail sentinel; the head
    // sentinel (printTime=-1) terminates the scan like upstream.
    for (auto it = std::prev(std::prev(moves_.end()));
         it != moves_.begin() && res < max; --it) {
        const TrapqMove& m = *it;
        if (startTime >= m.printTime + m.moveT)
            break;
        if (endTime <= m.printTime || (m.startV == 0. && m.halfAccel == 0.))
            continue;
        copyPullMove(out[res++], m);
    }
    // Then history (newest first).
    for (const TrapqMove& m : history_) {
        if (startTime >= m.printTime + m.moveT || res >= max)
            break;
        if (endTime <= m.printTime)
            continue;
        copyPullMove(out[res++], m);
    }
    return res;
}

} // namespace tether::klipper::motion
