/**
 * @file NoneKinematics.cpp
 * @brief KLIPPY-031 — klippy/kinematics/none.py port.
 */

#include "tether/klipper/host/kinematics/NoneKinematics.hpp"

#include "tether/klipper/host/ToolHead.hpp"

namespace tether::klipper::host {

NoneKinematics::NoneKinematics(ToolHead& /*toolhead*/) {}

StatusMap NoneKinematics::getStatus(double /*eventtime*/)
{
    StatusMap res;
    res.items["homed_axes"] = statusString("");
    StatusList zeros;
    for (int i = 0; i < 3; ++i)
        zeros.items.push_back(statusDouble(0.));
    res.items["axis_minimum"] = statusArray(cloneStatusList(zeros));
    res.items["axis_maximum"] = statusArray(std::move(zeros));
    return res;
}

std::unique_ptr<Kinematics> loadNoneKinematics(ToolHead& toolhead,
                                               ConfigWrapper& /*config*/)
{
    return std::make_unique<NoneKinematics>(toolhead);
}

} // namespace tether::klipper::host
