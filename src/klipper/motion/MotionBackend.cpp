#include "tether/klipper/motion/MotionBackend.hpp"

namespace tether::klipper::motion {

std::optional<MotionBackendKind> motionBackendKindFromString(
    const std::string& name)
{
    if (name == "trapq")
        return MotionBackendKind::TrapQ;
    if (name == "tether" || name == "tether_kernel" ||
        name == "motion_kernel")
        return MotionBackendKind::TetherKernel;
    return std::nullopt;
}

const char* motionBackendKindName(MotionBackendKind kind)
{
    switch (kind) {
    case MotionBackendKind::TrapQ:
        return "trapq";
    case MotionBackendKind::TetherKernel:
        return "tether";
    }
    return "trapq";
}

} // namespace tether::klipper::motion
