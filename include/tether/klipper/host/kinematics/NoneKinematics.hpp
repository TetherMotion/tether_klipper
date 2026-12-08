#ifndef TETHER_KLIPPER_HOST_KINEMATICS_NONE_HPP
#define TETHER_KLIPPER_HOST_KINEMATICS_NONE_HPP

// "none" kinematics — port of upstream klippy/kinematics/none.py
// (developer testing stub).

#include <memory>

#include "tether/klipper/host/Kinematics.hpp"

namespace tether::klipper::host {

class NoneKinematics : public Kinematics {
public:
    explicit NoneKinematics(ToolHead& toolhead);

    std::vector<MCUStepper*> getSteppers() const override { return {}; }
    Coord calcPosition(const StepperPositions&) override
    {
        return Coord(3, 0.);
    }
    void setPosition(const Coord&, const std::string&) override {}
    void clearHomingState(const std::string&) override {}
    Task<void> home(HomingState&) override
    {
        co_return;
    }
    void checkMove(motion::Move&) override {}
    StatusMap getStatus(double) override;

private:
    Coord axesMinMax_ = Coord(3, 0.);
};

/// Upstream load_kinematics(toolhead, config).
std::unique_ptr<Kinematics> loadNoneKinematics(ToolHead& toolhead,
                                               ConfigWrapper& config);

} // namespace tether::klipper::host

#endif // TETHER_KLIPPER_HOST_KINEMATICS_NONE_HPP
