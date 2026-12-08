/**
 * @file KinStepperKinematics.cpp
 * @brief KLIPPY-060 — ports of klippy/chelper/kin_{delta,deltesian,
 *        rotary_delta,polar,winch,idex}.c plus mathutil.trilateration.
 */

#include "tether/klipper/host/kinematics/KinStepperKinematics.hpp"

#include <cmath>
#include <cstddef>
#include <type_traits>

#include "tether/klipper/motion/TrapQ.hpp"

namespace tether::klipper::host::kinematics {
namespace {

using motion::StepperKinematics;
using motion::TrapqMove;
using motion::TrapQ;

inline motion::Coord moveCoord(const TrapqMove& m, double moveTime)
{
    return TrapQ::moveGetCoord(m, moveTime);
}

// Each parameter block embeds StepperKinematics as its first member so
// the calc callback recovers it via reinterpret_cast (upstream
// container_of).
template<typename T>
inline T* containerOf(StepperKinematics* sk)
{
    static_assert(std::is_standard_layout_v<T>);
    static_assert(offsetof(T, sk) == 0);
    return reinterpret_cast<T*>(sk);
}

// -- mathutil.trilateration ---------------------------------------------------

using Vec3 = std::array<double, 3>;

Vec3 matSub(const Vec3& a, const Vec3& b)
{
    return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}
Vec3 matAdd(const Vec3& a, const Vec3& b)
{
    return {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
}
Vec3 matMul(const Vec3& a, double s)
{
    return {a[0] * s, a[1] * s, a[2] * s};
}
double matDot(const Vec3& a, const Vec3& b)
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
double matMagSq(const Vec3& a) { return matDot(a, a); }
Vec3 matCross(const Vec3& a, const Vec3& b)
{
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0]};
}

// -- kin_delta.c ---------------------------------------------------------------

struct DeltaStepper {
    StepperKinematics sk;
    double arm2, towerX, towerY;
};

double deltaCalcPos(StepperKinematics* sk, const TrapqMove& m,
                    double moveTime)
{
    auto* ds = containerOf<DeltaStepper>(sk);
    const auto c = moveCoord(m, moveTime);
    const double dx = ds->towerX - c.x, dy = ds->towerY - c.y;
    return std::sqrt(ds->arm2 - dx * dx - dy * dy) + c.z;
}

// -- kin_deltesian.c -----------------------------------------------------------

struct DeltesianStepper {
    StepperKinematics sk;
    double arm2, armX;
};

double deltesianCalcPos(StepperKinematics* sk, const TrapqMove& m,
                        double moveTime)
{
    auto* ds = containerOf<DeltesianStepper>(sk);
    const auto c = moveCoord(m, moveTime);
    const double dx = c.x - ds->armX;
    return std::sqrt(ds->arm2 - dx * dx) + c.z;
}

// -- kin_rotary_delta.c --------------------------------------------------------

// Calculate upper arm angle given xy position of effector joint
// (relative to shoulder joint), upper arm length, and lower arm length.
double rotaryTwoArmCalc(double dx, double dy, double upperArm2,
                        double lowerArm2)
{
    const double invDy = 1. / dy;
    const double c1 =
        .5 * invDy * (dx * dx + dy * dy + upperArm2 - lowerArm2);
    const double c2 = dx * invDy;
    const double scale = c2 * c2 + 1.0;
    const double scaledElbowX =
        c1 * c2 + std::sqrt(scale * upperArm2 - c1 * c1);
    const double scaledElbowY = c1 * scale - c2 * scaledElbowX;
    return std::atan2(scaledElbowY, scaledElbowX);
}

struct RotaryStepper {
    StepperKinematics sk;
    double cosA, sinA, shoulderRadius, shoulderHeight;
    double upperArm2, lowerArm2;
};

double rotaryCalcPos(StepperKinematics* sk, const TrapqMove& m,
                     double moveTime)
{
    auto* rs = containerOf<RotaryStepper>(sk);
    const auto c = moveCoord(m, moveTime);
    // Rotate and shift axes to an origin at shoulder joint with upper
    // arm constrained to xy plane and x aligned to shoulder platform.
    const double sjz = c.y * rs->cosA - c.x * rs->sinA;
    const double sjx = c.x * rs->cosA + c.y * rs->sinA - rs->shoulderRadius;
    const double sjy = c.z - rs->shoulderHeight;
    return rotaryTwoArmCalc(sjx, sjy, rs->upperArm2,
                            rs->lowerArm2 - sjz * sjz);
}

// -- kin_polar.c ----------------------------------------------------------------

double polarRadiusCalcPos(StepperKinematics*, const TrapqMove& m,
                          double moveTime)
{
    const auto c = moveCoord(m, moveTime);
    return std::sqrt(c.x * c.x + c.y * c.y);
}

double polarAngleCalcPos(StepperKinematics* sk, const TrapqMove& m,
                         double moveTime)
{
    const auto c = moveCoord(m, moveTime);
    // XXX - handle x==y==0
    double angle = std::atan2(c.y, c.x);
    if (angle - sk->commandedPos > M_PI)
        angle -= 2. * M_PI;
    else if (angle - sk->commandedPos < -M_PI)
        angle += 2. * M_PI;
    return angle;
}

void polarAnglePostFixup(StepperKinematics* sk)
{
    // Normalize the stepper_bed angle
    if (sk->commandedPos < -M_PI)
        sk->commandedPos += 2 * M_PI;
    else if (sk->commandedPos > M_PI)
        sk->commandedPos -= 2 * M_PI;
}

// -- kin_winch.c ----------------------------------------------------------------

struct WinchStepper {
    StepperKinematics sk;
    motion::Coord anchor;
};

double winchCalcPos(StepperKinematics* sk, const TrapqMove& m,
                    double moveTime)
{
    auto* hs = containerOf<WinchStepper>(sk);
    const auto c = moveCoord(m, moveTime);
    const double dx = hs->anchor.x - c.x, dy = hs->anchor.y - c.y;
    const double dz = hs->anchor.z - c.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

// -- kin_idex.c -----------------------------------------------------------------

constexpr double kDcDummyT = 500.0;

struct DualCarriageStepper {
    StepperKinematics sk;
    StepperKinematics* origSk = nullptr;
    TrapqMove m;
    double xScale = 1., xOffs = 0., yScale = 1., yOffs = 0.;
};

double dualCarriageCalcPos(StepperKinematics* sk, const TrapqMove& m,
                           double moveTime)
{
    (void)m;
    (void)moveTime;
    auto* dc = containerOf<DualCarriageStepper>(sk);
    const auto pos = moveCoord(m, moveTime);
    dc->m.startPos.x = pos.x * dc->xScale + dc->xOffs;
    dc->m.startPos.y = pos.y * dc->yScale + dc->yOffs;
    dc->m.startPos.z = pos.z;
    return dc->origSk->calcPositionCb(dc->origSk, dc->m, kDcDummyT);
}

} // namespace

// -- mathutil.trilateration -----------------------------------------------------

std::array<double, 3> trilateration(
    const std::array<Vec3, 3>& sphereCoords,
    const std::array<double, 3>& radius2)
{
    const Vec3& sc1 = sphereCoords[0];
    const Vec3& sc2 = sphereCoords[1];
    const Vec3& sc3 = sphereCoords[2];
    const Vec3 s21 = matSub(sc2, sc1);
    const Vec3 s31 = matSub(sc3, sc1);

    const double d = std::sqrt(matMagSq(s21));
    const Vec3 ex = matMul(s21, 1. / d);
    const double i = matDot(ex, s31);
    const Vec3 vectEy = matSub(s31, matMul(ex, i));
    const Vec3 ey = matMul(vectEy, 1. / std::sqrt(matMagSq(vectEy)));
    const Vec3 ez = matCross(ex, ey);
    const double j = matDot(ey, s31);

    const double x = (radius2[0] - radius2[1] + d * d) / (2. * d);
    const double y =
        (radius2[0] - radius2[2] - x * x + (x - i) * (x - i) + j * j) /
        (2. * j);
    const double z = -std::sqrt(radius2[0] - x * x - y * y);

    return matAdd(sc1,
                  matAdd(matMul(ex, x),
                         matAdd(matMul(ey, y), matMul(ez, z))));
}

// -- kin_delta.c -----------------------------------------------------------------

motion::StepperKinematics* deltaStepperAlloc(double arm2, double towerX,
                                             double towerY)
{
    auto* ds = new DeltaStepper();
    ds->arm2 = arm2;
    ds->towerX = towerX;
    ds->towerY = towerY;
    ds->sk.calcPositionCb = deltaCalcPos;
    ds->sk.activeFlags = motion::kAfX | motion::kAfY | motion::kAfZ;
    return &ds->sk;
}

void deltaStepperFree(motion::StepperKinematics* sk)
{
    delete containerOf<DeltaStepper>(sk);
}

// -- kin_deltesian.c ---------------------------------------------------------------

motion::StepperKinematics* deltesianStepperAlloc(double arm2, double armX)
{
    auto* ds = new DeltesianStepper();
    ds->arm2 = arm2;
    ds->armX = armX;
    ds->sk.calcPositionCb = deltesianCalcPos;
    ds->sk.activeFlags = motion::kAfX | motion::kAfZ;
    return &ds->sk;
}

void deltesianStepperFree(motion::StepperKinematics* sk)
{
    delete containerOf<DeltesianStepper>(sk);
}

// -- kin_rotary_delta.c -------------------------------------------------------------

motion::StepperKinematics* rotaryDeltaStepperAlloc(
    double shoulderRadius, double shoulderHeight, double angle,
    double upperArm, double lowerArm)
{
    auto* rs = new RotaryStepper();
    rs->cosA = std::cos(angle);
    rs->sinA = std::sin(angle);
    rs->shoulderRadius = shoulderRadius;
    rs->shoulderHeight = shoulderHeight;
    rs->upperArm2 = upperArm * upperArm;
    rs->lowerArm2 = lowerArm * lowerArm;
    rs->sk.calcPositionCb = rotaryCalcPos;
    rs->sk.activeFlags = motion::kAfX | motion::kAfY | motion::kAfZ;
    return &rs->sk;
}

void rotaryDeltaStepperFree(motion::StepperKinematics* sk)
{
    delete containerOf<RotaryStepper>(sk);
}

// -- kin_polar.c ---------------------------------------------------------------------

motion::StepperKinematics* polarStepperAlloc(char type)
{
    auto* sk = new StepperKinematics();
    if (type == 'r') {
        sk->calcPositionCb = polarRadiusCalcPos;
    } else if (type == 'a') {
        sk->calcPositionCb = polarAngleCalcPos;
        sk->postCb = polarAnglePostFixup;
    }
    sk->activeFlags = motion::kAfX | motion::kAfY;
    return sk;
}

void polarStepperFree(motion::StepperKinematics* sk)
{
    delete sk;
}

// -- kin_winch.c -----------------------------------------------------------------------

motion::StepperKinematics* winchStepperAlloc(double anchorX, double anchorY,
                                             double anchorZ)
{
    auto* hs = new WinchStepper();
    hs->anchor = {.x = anchorX, .y = anchorY, .z = anchorZ};
    hs->sk.calcPositionCb = winchCalcPos;
    hs->sk.activeFlags = motion::kAfX | motion::kAfY | motion::kAfZ;
    return &hs->sk;
}

void winchStepperFree(motion::StepperKinematics* sk)
{
    delete containerOf<WinchStepper>(sk);
}

// -- kin_idex.c -------------------------------------------------------------------------

motion::StepperKinematics* dualCarriageAlloc()
{
    auto* dc = new DualCarriageStepper();
    dc->m.moveT = 2. * kDcDummyT;
    dc->xScale = dc->yScale = 1.0;
    dc->sk.calcPositionCb = dualCarriageCalcPos;
    return &dc->sk;
}

void dualCarriageFree(motion::StepperKinematics* sk)
{
    delete containerOf<DualCarriageStepper>(sk);
}

void dualCarriageSetSk(motion::StepperKinematics* sk,
                       motion::StepperKinematics* origSk)
{
    auto* dc = containerOf<DualCarriageStepper>(sk);
    dc->sk.calcPositionCb = dualCarriageCalcPos;
    dc->sk.activeFlags = origSk->activeFlags;
    dc->origSk = origSk;
}

int dualCarriageSetTransform(motion::StepperKinematics* sk, char axis,
                             double scale, double offs)
{
    auto* dc = containerOf<DualCarriageStepper>(sk);
    if (axis == 'x') {
        dc->xScale = scale;
        dc->xOffs = offs;
        if (!scale)
            dc->sk.activeFlags &= ~motion::kAfX;
        else if (scale && (dc->origSk->activeFlags & motion::kAfX))
            dc->sk.activeFlags |= motion::kAfX;
        return 0;
    }
    if (axis == 'y') {
        dc->yScale = scale;
        dc->yOffs = offs;
        if (!scale)
            dc->sk.activeFlags &= ~motion::kAfY;
        else if (scale && (dc->origSk->activeFlags & motion::kAfY))
            dc->sk.activeFlags |= motion::kAfY;
        return 0;
    }
    return -1;
}

} // namespace tether::klipper::host::kinematics
