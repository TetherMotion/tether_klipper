/**
 * @file KinCartesianSteppers.cpp
 * @brief KLIPPY-060 — klippy/chelper/kin_{corexy,corexz,generic}.c port.
 */

#include "tether/klipper/host/kinematics/KinCartesianSteppers.hpp"

#include "tether/klipper/motion/TrapQ.hpp"

namespace tether::klipper::host::kinematics {
namespace {

using motion::StepperKinematics;
using motion::TrapqMove;
using motion::TrapQ;

// -- kin_corexy.c ------------------------------------------------------------

double corexyPlusPos(StepperKinematics*, const TrapqMove& m,
                     double moveTime)
{
    const auto c = TrapQ::moveGetCoord(m, moveTime);
    return c.x + c.y;
}

double corexyMinusPos(StepperKinematics*, const TrapqMove& m,
                      double moveTime)
{
    const auto c = TrapQ::moveGetCoord(m, moveTime);
    return c.x - c.y;
}

// -- kin_corexz.c ------------------------------------------------------------

double corexzPlusPos(StepperKinematics*, const TrapqMove& m,
                     double moveTime)
{
    const auto c = TrapQ::moveGetCoord(m, moveTime);
    return c.x + c.z;
}

double corexzMinusPos(StepperKinematics*, const TrapqMove& m,
                      double moveTime)
{
    const auto c = TrapQ::moveGetCoord(m, moveTime);
    return c.x - c.z;
}

// -- kin_generic.c -----------------------------------------------------------

/// Upstream struct generic_cartesian_stepper — StepperKinematics first so
/// the base pointer is pointer-interconvertible (container_of).
struct GenericCartesianStepper {
    StepperKinematics sk;
    double a[3] = {0., 0., 0.};
};

double genericCartesianPos(StepperKinematics* sk, const TrapqMove& m,
                           double moveTime)
{
    auto* cs = reinterpret_cast<GenericCartesianStepper*>(sk);
    const auto c = TrapQ::moveGetCoord(m, moveTime);
    return cs->a[0] * c.x + cs->a[1] * c.y + cs->a[2] * c.z;
}

void genericCartesianSetCoeffs(StepperKinematics* sk, double aX, double aY,
                               double aZ)
{
    auto* cs = reinterpret_cast<GenericCartesianStepper*>(sk);
    cs->a[0] = aX;
    cs->a[1] = aY;
    cs->a[2] = aZ;
    cs->sk.cartProj[0] = aX;
    cs->sk.cartProj[1] = aY;
    cs->sk.cartProj[2] = aZ;
    cs->sk.activeFlags = 0;
    if (aX)
        cs->sk.activeFlags |= motion::kAfX;
    if (aY)
        cs->sk.activeFlags |= motion::kAfY;
    if (aZ)
        cs->sk.activeFlags |= motion::kAfZ;
}

} // namespace

motion::StepperKinematics* corexyStepperAlloc(char type)
{
    auto* sk = new StepperKinematics();
    if (type == '+') {
        sk->calcPositionCb = corexyPlusPos;
        sk->cartProj[0] = sk->cartProj[1] = 1.;
    } else if (type == '-') {
        sk->calcPositionCb = corexyMinusPos;
        sk->cartProj[0] = 1.;
        sk->cartProj[1] = -1.;
    }
    sk->activeFlags = motion::kAfX | motion::kAfY;
    return sk;
}

void corexyStepperFree(motion::StepperKinematics* sk)
{
    delete sk;
}

motion::StepperKinematics* corexzStepperAlloc(char type)
{
    auto* sk = new StepperKinematics();
    if (type == '+') {
        sk->calcPositionCb = corexzPlusPos;
        sk->cartProj[0] = sk->cartProj[2] = 1.;
    } else if (type == '-') {
        sk->calcPositionCb = corexzMinusPos;
        sk->cartProj[0] = 1.;
        sk->cartProj[2] = -1.;
    }
    sk->activeFlags = motion::kAfX | motion::kAfZ;
    return sk;
}

void corexzStepperFree(motion::StepperKinematics* sk)
{
    delete sk;
}

motion::StepperKinematics* genericCartesianStepperAlloc(double aX,
                                                        double aY,
                                                        double aZ)
{
    auto* cs = new GenericCartesianStepper();
    cs->sk.calcPositionCb = genericCartesianPos;
    genericCartesianSetCoeffs(&cs->sk, aX, aY, aZ);
    return &cs->sk;
}

void genericCartesianStepperFree(motion::StepperKinematics* sk)
{
    delete reinterpret_cast<GenericCartesianStepper*>(sk);
}

void genericCartesianStepperSetCoeffs(motion::StepperKinematics* sk,
                                      double aX, double aY, double aZ)
{
    genericCartesianSetCoeffs(sk, aX, aY, aZ);
}

} // namespace tether::klipper::host::kinematics
