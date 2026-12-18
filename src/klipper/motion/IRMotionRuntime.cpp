/**
 * @file IRMotionRuntime.cpp
 * @brief IR (TMIR) block execution through itersolve/stepcompress.
 */

#include "tether/klipper/motion/IRMotionRuntime.hpp"

#include "tether/export/MotionIRCompiler.hpp"  // irEvaluatePosition
#include "tether/klipper/motion/TrapQ.hpp"

namespace tether::klipper::motion {

namespace {

/// IR channel evaluation: position of the knot stream at block-local
/// time derived from the absolute move time.
double irCalcPosition(StepperKinematics* sk, const TrapqMove& m,
                      double moveTime)
{
    const auto* ctx = static_cast<const IRStepperContext*>(sk->userData);
    if (!ctx || !ctx->stream || ctx->stream->knots.size() < 2)
        return 0.;
    const double absT = m.printTime + moveTime;
    const double localT = absT - ctx->blockStartTime;
    return GCodeExport::irEvaluatePosition(ctx->stream->knots, localT);
}

} // namespace

StepperKinematics* irStepperAlloc(
    const GCodeExport::IrChannelStream& stream, double blockStartTime,
    char axis)
{
    auto* sk = new StepperKinematics();
    auto* ctx = new IRStepperContext{&stream, blockStartTime};
    sk->userData = ctx;
    sk->calcPositionCb = irCalcPosition;
    if (axis == 'x') {
        sk->activeFlags = kAfX;
    } else if (axis == 'y') {
        sk->activeFlags = kAfY;
    } else if (axis == 'z') {
        sk->activeFlags = kAfZ;
    } else if (axis == 'e') {
        // Extruder stepper: E distance carried in the X fields, exactly
        // like upstream's extruder trapq moves.
        sk->activeFlags = kAfX;
    } else {
        delete ctx;
        delete sk;
        return nullptr;
    }
    return sk;
}

void irStepperFree(StepperKinematics* sk)
{
    if (!sk)
        return;
    delete static_cast<IRStepperContext*>(sk->userData);
    delete sk;
}

void irStepperInitPosition(StepperKinematics& sk)
{
    const auto* ctx = static_cast<const IRStepperContext*>(sk.userData);
    if (ctx && ctx->stream && ctx->stream->knots.size() >= 2)
        sk.commandedPos =
            GCodeExport::irEvaluatePosition(ctx->stream->knots, 0.0);
}

void irAppendCarrier(TrapQ& tq, double scheduleTime,
                     const GCodeExport::IrBlock& block,
                     double startPosX, double startPosY, double startPosZ,
                     double axesRX, double axesRY, double axesRZ)
{
    if (!(block.duration > 0.0))
        return;
    tq.append(scheduleTime, 0., block.duration, 0.,
              startPosX, startPosY, startPosZ,
              axesRX, axesRY, axesRZ,
              0., 0., 0.);
    tq.checkSentinels();
}

} // namespace tether::klipper::motion
