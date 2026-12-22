#ifndef TETHER_KLIPPER_MOTION_ITERSOLVE_HPP
#define TETHER_KLIPPER_MOTION_ITERSOLVE_HPP

// Iterative solver for kinematic moves — port of upstream
// klippy/chelper/itersolve.c (pinned Klipper commit) plus the Cartesian
// kinematics callback from kin_cartesian.c.
//
// For each stepper, walks the trapq move list and solves (secant method
// with bisection fallback) for the times at which the kinematic position
// crosses each half-step boundary, feeding stepcompress.

#include <cstdint>

namespace tether::klipper::motion {

class StepCompress;
class TrapQ;
struct TrapqMove;
struct Coord;

/// Active-axis flags (upstream AF_X/AF_Y/AF_Z).
enum StepperActiveFlags : int {
    kAfX = 1 << 0,
    kAfY = 1 << 1,
    kAfZ = 1 << 2,
};

/// Position callback: returns the stepper's kinematic coordinate
/// `moveTime` seconds into move `m` (upstream sk_calc_callback).
using SkCalcPositionCb = double (*)(struct StepperKinematics*,
                                    const TrapqMove& m, double moveTime);
/// Post-generation callback (upstream sk_post_callback).
using SkPostCallback = void (*)(struct StepperKinematics*);

/// Per-stepper kinematics state (upstream `struct stepper_kinematics`).
struct StepperKinematics {
    double stepDist = 0.;
    double commandedPos = 0.;
    StepCompress* sc = nullptr;

    double lastFlushTime = 0., lastMoveTime = 0.;
    TrapQ* tq = nullptr;
    int activeFlags = 0;
    double genStepsPreActive = 0., genStepsPostActive = 0.;

    SkCalcPositionCb calcPositionCb = nullptr;
    SkPostCallback postCb = nullptr;
    /// Optional extension slot for kinematics variants (e.g. the IR
    /// motion runtime) that need per-stepper context beyond the stock
    /// trapezoid fields. Upstream has no such field; owned and freed by
    /// the allocating factory (see irStepperFree).
    void* userData = nullptr;
    /// Tether extension: linear projection of the cartesian move
    /// coordinate onto this stepper's actuator coordinate, i.e. the
    /// stepper position is cartProj[0]*x + cartProj[1]*y + cartProj[2]*z.
    /// Filled by the cartesian-family allocators (cartesian {1,0,0} etc.,
    /// corexy/corexz {±1,±1,0} pairs, generic cartesian {aX,aY,aZ}).
    /// {0,0,0} marks kinematics whose position is NOT a linear cartesian
    /// projection (delta/polar/winch/idex forward kinematics) — the IR
    /// motion router refuses those.
    double cartProj[3] = {0., 0., 0.};
};

/// Generate step times for moves up to `flushTime`.
/// Returns 0 or kStepcompressErrorRet propagated from stepcompress.
int32_t itersolveGenerateSteps(StepperKinematics& sk, StepCompress& sc,
                               double flushTime);

/// Position-function callback evaluated at move-local time (seconds
/// into the move). `ctx` is caller-owned and must outlive the call.
using MovePosFn = double (*)(const void* ctx, double moveTime);

/**
 * @brief Core step solver over an arbitrary position function.
 *
 * Identical numerics to the TrapqMove path inside
 * itersolveGenerateSteps: solves (secant + bisection fallback) for the
 * times at which posFn crosses each half-step boundary and feeds
 * stepcompress. Used by alternative motion backends (e.g. the Tether
 * motion kernel) that supply planned position functions instead of
 * trapezoid moves.
 *
 * @param movePrintTime  Absolute print time at move start (sc.append).
 * @param moveDuration   Move duration in seconds (posFn time domain).
 * @param absStart       Absolute print-time range start.
 * @param absEnd         Absolute print-time range end.
 * @param posFn          Position callback (stepper coordinate, mm).
 * @param posCtx         Opaque context forwarded to posFn.
 */
int32_t itersolveGenStepsRange(StepperKinematics& sk, StepCompress& sc,
                               double movePrintTime, double moveDuration,
                               double absStart, double absEnd,
                               MovePosFn posFn, const void* posCtx);

/// Return the print_time of the first move likely to move this stepper
/// within the flush window, or 0 if none (upstream itersolve_check_active).
double itersolveCheckActive(StepperKinematics& sk, double flushTime);

/// Whether the stepper is registered for the given axis ('x'..'z').
int32_t itersolveIsActiveAxis(const StepperKinematics& sk, char axis);

void itersolveSetTrapq(StepperKinematics& sk, TrapQ* tq,
                       double stepDist);
TrapQ* itersolveGetTrapq(const StepperKinematics& sk);

/// Project an absolute XYZ coordinate through the kinematics callback.
double itersolveCalcPositionFromCoord(StepperKinematics& sk, double x,
                                      double y, double z);
void itersolveSetPosition(StepperKinematics& sk, double x, double y,
                          double z);
double itersolveGetCommandedPos(const StepperKinematics& sk);
double itersolveGetGenStepsPreActive(const StepperKinematics& sk);
double itersolveGetGenStepsPostActive(const StepperKinematics& sk);

/// Allocate a Cartesian stepper kinematics for axis 'x', 'y', or 'z'
/// (upstream cartesian_stepper_alloc).  Caller owns the result.
StepperKinematics* cartesianStepperAlloc(char axis);
void cartesianStepperFree(StepperKinematics* sk);

} // namespace tether::klipper::motion

#endif // TETHER_KLIPPER_MOTION_ITERSOLVE_HPP
