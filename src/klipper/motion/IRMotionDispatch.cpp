/**
 * @file IRMotionDispatch.cpp
 * @brief IR (TMIR) block dispatch through stock itersolve kinematics.
 */

#include "tether/klipper/motion/IRMotionDispatch.hpp"

#include <cmath>
#include <cstring>

#include "tether/export/MotionIRCompiler.hpp"  // irEvaluatePosition

namespace tether::klipper::motion {

namespace {

constexpr std::uint32_t kNoChannel = 0xFFFFFFFFu;

/// Per-stepper dispatch context, owned via StepperKinematics::userData.
/// irStepperAlloc-style ownership: attachStepper allocates, detachStepper
/// (or ~IRMotionRouter) frees.
struct DispatchContext {
    IRMotionRouter* router = nullptr;
    SkCalcPositionCb origCb = nullptr;
    double proj[3] = {0., 0., 0.};
    bool isExtruder = false;
};

double evalStream(const GCodeExport::IrChannelStream& s, double t)
{
    return GCodeExport::irEvaluatePosition(s.knots, t);
}

} // namespace

IRMotionRouter::~IRMotionRouter()
{
    detachAll();
}

void IRMotionRouter::setDocument(GCodeExport::IrDocument doc)
{
    detachAll();
    doc_ = std::make_unique<GCodeExport::IrDocument>(std::move(doc));
    byId_.clear();
    for (const auto& b : doc_->blocks)
        byId_[b.id] = &b;
    eChannelResolved_ = false;
}

const GCodeExport::IrBlock* IRMotionRouter::findBlock(std::uint32_t id) const
{
    if (!doc_)
        return nullptr;
    const auto it = byId_.find(id);
    return it == byId_.end() ? nullptr : it->second;
}

bool IRMotionRouter::attachStepper(StepperKinematics& sk, bool isExtruder)
{
    if (sk.userData)
        return false;  // already attached (or foreign userData — don't touch)
    if (!isExtruder) {
        // Cartesian-projection steppers only: the IR channels are
        // cartesian positions and the projection must be linear.
        if (sk.cartProj[0] == 0. && sk.cartProj[1] == 0.
            && sk.cartProj[2] == 0.)
            return false;
    } else if (sk.cartProj[0] != 0. || sk.cartProj[1] != 0.
               || sk.cartProj[2] != 0.) {
        // An "extruder" stepper that also carries a cartesian projection
        // is a config error — refuse rather than misroute channels.
        return false;
    }
    if (!sk.calcPositionCb)
        return false;

    auto* ctx = new DispatchContext();
    ctx->router = this;
    ctx->origCb = sk.calcPositionCb;
    ctx->isExtruder = isExtruder;
    std::memcpy(ctx->proj, sk.cartProj, sizeof(ctx->proj));

    sk.userData = ctx;
    sk.calcPositionCb = &IRMotionRouter::dispatchCalcPosition;
    bindings_.push_back(&sk);
    return true;
}

void IRMotionRouter::detachStepper(StepperKinematics& sk)
{
    auto* ctx = static_cast<DispatchContext*>(sk.userData);
    if (!ctx || ctx->router != this)
        return;
    if (ctx->origCb)
        sk.calcPositionCb = ctx->origCb;
    sk.userData = nullptr;
    delete ctx;
    for (auto it = bindings_.begin(); it != bindings_.end(); ++it)
        if (*it == &sk) {
            bindings_.erase(it);
            break;
        }
}

void IRMotionRouter::detachAll()
{
    for (StepperKinematics* sk : bindings_)
        detachStepper(*sk);
    bindings_.clear();
}

void IRMotionRouter::setCartesianOffset(double x, double y, double z)
{
    offset_[0] = x;
    offset_[1] = y;
    offset_[2] = z;
}

void IRMotionRouter::cartesianOffset(double& x, double& y, double& z) const
{
    x = offset_[0];
    y = offset_[1];
    z = offset_[2];
}

const GCodeExport::IrChannelStream* IRMotionRouter::findStream(
    const GCodeExport::IrBlock& block, const char* channelName) const
{
    if (!doc_)
        return nullptr;
    for (const auto& s : block.streams) {
        if (s.channelIndex >= doc_->channels.size())
            continue;
        if (doc_->channels[s.channelIndex].name == channelName)
            return &s;
    }
    return nullptr;
}

std::uint32_t IRMotionRouter::extruderChannelIndex() const
{
    if (!doc_ || eChannelResolved_)
        return eChannel_;
    eChannelResolved_ = true;
    eChannel_ = kNoChannel;
    // Prefer the pressure-advance-compensated channel; fall back to the
    // raw channel, then to the first Extruder-kind channel.
    for (const char* name : {"E0_pa", "E0_raw"}) {
        for (std::uint32_t i = 0; i < doc_->channels.size(); ++i)
            if (doc_->channels[i].name == name) {
                eChannel_ = i;
                return eChannel_;
            }
    }
    for (std::uint32_t i = 0; i < doc_->channels.size(); ++i)
        if (doc_->channels[i].kind == GCodeExport::IrChannelKind::Extruder) {
            eChannel_ = i;
            return eChannel_;
        }
    return eChannel_;
}

double IRMotionRouter::dispatchCalcPosition(StepperKinematics* sk,
                                           const TrapqMove& m,
                                           double moveTime)
{
    const auto* ctx = static_cast<const DispatchContext*>(sk->userData);
    if (!ctx || !ctx->router)
        return 0.;
    IRMotionRouter* router = ctx->router;

    // Carrier tag travels inside the TrapqMove itself: finalizeMoves
    // moves entries into history_ (new node address), so an external
    // address-keyed registry would dangle.
    const auto* block =
        static_cast<const GCodeExport::IrBlock*>(m.irBlock);
    if (!block) {
        // Native move: delegate to the stock kinematics callback.
        return ctx->origCb ? ctx->origCb(sk, m, moveTime) : 0.;
    }
    // moveTime is move-local; the carrier starts exactly at the block
    // start, so it equals block-local time directly.
    const double t = moveTime;

    if (ctx->isExtruder) {
        const std::uint32_t eIdx = router->extruderChannelIndex();
        const GCodeExport::IrChannelStream* es = nullptr;
        if (eIdx != kNoChannel)
            for (const auto& s : block->streams)
                if (s.channelIndex == eIdx) {
                    es = &s;
                    break;
                }
        if (!es || es->knots.size() < 2)
            return sk->commandedPos;
        // Relative mode: commandedPos is the live base (absorbs native
        // retracts between blocks); the IR stream supplies displacement.
        return sk->commandedPos
             + (evalStream(*es, t) - evalStream(*es, 0.0));
    }

    // Cartesian-projection stepper: pos = proj · (p_xyz(t) + offset).
    if (!router->doc_)
        return sk->commandedPos;
    double px = 0., py = 0., pz = 0.;
    bool have = false;
    for (const auto& s : block->streams) {
        if (s.channelIndex >= router->doc_->channels.size())
            continue;
        const auto& info = router->doc_->channels[s.channelIndex];
        const double v = evalStream(s, t);
        if (info.name == "X") { px = v; have = true; }
        else if (info.name == "Y") { py = v; have = true; }
        else if (info.name == "Z") { pz = v; have = true; }
    }
    if (!have)
        return sk->commandedPos;
    return ctx->proj[0] * (px + router->offset_[0])
         + ctx->proj[1] * (py + router->offset_[1])
         + ctx->proj[2] * (pz + router->offset_[2]);
}

bool IRMotionRouter::scheduleBlock(std::uint32_t blockId, double scheduleTime,
                                   TrapQ& toolheadTq, TrapQ* extruderTq)
{
    if (!doc_)
        return false;
    const GCodeExport::IrBlock* block = findBlock(blockId);
    if (!block || !(block->duration > 0.))
        return false;

    // Cartesian endpoint chord for the carrier trapezoid fields:
    // p(0)/p(end) come from the IR streams plus the frame offset, so
    // trapq sentinels and position reporting stay consistent.
    auto channelAt = [&](const char* name, double t, double fallback) {
        const auto* s = findStream(*block, name);
        return s ? evalStream(*s, t) : fallback;
    };
    const double x0 = channelAt("X", 0.0, 0.) + offset_[0];
    const double y0 = channelAt("Y", 0.0, 0.) + offset_[1];
    const double z0 = channelAt("Z", 0.0, 0.) + offset_[2];
    const double x1 = channelAt("X", block->duration, x0 - offset_[0]) + offset_[0];
    const double y1 = channelAt("Y", block->duration, y0 - offset_[1]) + offset_[1];
    const double z1 = channelAt("Z", block->duration, z0 - offset_[2]) + offset_[2];

    // Tag the last real move (the carrier) with its block. The tag is
    // a field on the move itself, so it survives trapq history
    // transfers; a following null-move insertion cannot displace it —
    // the carrier is always the last element before the tail sentinel.
    auto tagCarrier = [&](TrapQ& tq) {
        auto real = std::prev(std::prev(tq.moves().end()));
        if (real != tq.moves().begin())
            real->irBlock = block;
    };

    // Constant-velocity trapezoid whose endpoint matches the IR block
    // end; a stationary carrier carries axesR = 0 so checkActive skips
    // it entirely (no spurious steps on unmoved axes).
    const double dx = x1 - x0, dy = y1 - y0, dz = z1 - z0;
    const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
    double rx = 0., ry = 0., rz = 0., v = 0.;
    if (dist > 1e-12) {
        rx = dx / dist;
        ry = dy / dist;
        rz = dz / dist;
        v = dist / block->duration;
    }
    toolheadTq.append(scheduleTime, 0., block->duration, 0.,
                      x0, y0, z0, rx, ry, rz, v, v, 0.);
    tagCarrier(toolheadTq);

    if (extruderTq) {
        const std::uint32_t eIdx = extruderChannelIndex();
        const GCodeExport::IrChannelStream* es = nullptr;
        if (eIdx != kNoChannel)
            for (const auto& s : block->streams)
                if (s.channelIndex == eIdx) {
                    es = &s;
                    break;
                }
        if (es && es->knots.size() >= 2) {
            // The extruder queue can run ahead of the toolhead queue
            // (native retracts occupy etq time only); clamp the carrier
            // to the etq tail so moves never overlap.
            double eTime = scheduleTime;
            extruderTq->checkSentinels();
            {
                const auto& etail = extruderTq->moves().back();
                if (etail.printTime != kNeverTime && etail.printTime > eTime)
                    eTime = etail.printTime;
            }
            // Extruder carrier: E distance lives in the X fields; the
            // absolute values are cosmetic under relative-mode dispatch.
            const double de = evalStream(*es, block->duration)
                            - evalStream(*es, 0.0);
            const double edist = std::fabs(de);
            double erx = 0., ev = 0.;
            if (edist > 1e-12) {
                erx = de / edist;  // ±1 direction on X
                ev = edist / block->duration;
            }
            extruderTq->append(eTime, 0., block->duration, 0.,
                               evalStream(*es, 0.0), 0., 0.,
                               erx, 0., 0., ev, ev, 0.);
            tagCarrier(*extruderTq);
        }
    }
    return true;
}

} // namespace tether::klipper::motion
