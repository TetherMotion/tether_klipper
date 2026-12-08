#pragma once

/**
 * @file InputShaper.hpp
 * @brief Port of klippy/extras/input_shaper.py (pinned Klipper commit
 *        ce7002bedf37e938bb483572949f3703ac6476cb) — [input_shaper]
 *        config object and SET_INPUT_SHAPER command.
 *
 * Per-axis (x/y/z) shaper parameters are configured from the
 * [input_shaper] section (shaper_type[_axis], damping_ratio[_axis],
 * shaper_freq[_axis]) and updated via SET_INPUT_SHAPER.  On connect and
 * on every update each toolhead stepper's StepperKinematics is wrapped
 * by an InputShaperKinematics (kin_shaper.c port) which convolves the
 * requested position with the shaper pulses.
 */

#include <array>
#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <vector>

#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/ShaperDefs.hpp"
#include "tether/klipper/motion/InputShaperKinematics.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class GcodeCommand;
class MCUStepper;
class ToolHead;

/// Upstream InputShaperParams — per-axis shaper configuration.
class InputShaperParams {
public:
    /// axis is 'x', 'y', or 'z' (lowercase, upstream self.axis).
    InputShaperParams(char axis, ConfigWrapper& config);

    /// Upstream update(gcmd); throws CommandError on bad parameters.
    void update(GcodeCommand& gcmd);

    /**
     * @brief Upstream get_shaper(shaper_type, shaper_freq, damping_ratio,
     *        error).  Returns (n, A, T); n == A.size().  Throws ShaperError
     *        when init_shaper fails.
     */
    std::tuple<int, std::vector<double>, std::vector<double>>
    getShaper(std::optional<std::string> shaperType = std::nullopt,
              std::optional<double> shaperFreq = std::nullopt,
              std::optional<double> dampingRatio = std::nullopt) const;

    /// Upstream get_status() OrderedDict.
    StatusMap getStatus() const;

    char axis() const { return axis_; }
    const std::string& shaperType() const { return shaperType_; }
    double dampingRatio() const { return dampingRatio_; }
    double shaperFreq() const { return shaperFreq_; }

private:
    /// Shared init path used by ctor validation and getShaper.
    ShaperDef computeShaper(const std::string& type, double freq,
                            double damping) const;

    char axis_ = 'x';
    std::string axisUpper_;
    std::string shaperType_;
    double dampingRatio_ = 0.;
    double shaperFreq_ = 0.;
};

/// Upstream AxisInputShaper.
class AxisInputShaper {
public:
    AxisInputShaper(char axis, ConfigWrapper& config)
        : axis_(axis), params_(axis, config)
    {
        auto [n, a, t] = params_.getShaper();
        n_ = n;
        A_ = std::move(a);
        T_ = std::move(t);
    }

    std::string getName() const { return std::string("shaper_") + axis_; }
    /// Upstream get_shaper -> (n, A, T).
    std::tuple<int, const std::vector<double>&, const std::vector<double>&>
    getShaper() const
    {
        return {n_, A_, T_};
    }
    void update(GcodeCommand& gcmd)
    {
        params_.update(gcmd);
        auto [n, a, t] = params_.getShaper();
        n_ = n;
        A_ = std::move(a);
        T_ = std::move(t);
    }
    /// Upstream set_shaper_kinematics; returns success.
    bool setShaperKinematics(motion::InputShaperKinematics* sk);
    bool isEnabled() const { return n_ > 0; }
    void disableShaping();
    void enableShaping();
    /// Upstream report(gcmd).
    void report(GcodeCommand& gcmd) const;

    const InputShaperParams& params() const { return params_; }

private:
    char axis_ = 'x';
    InputShaperParams params_;
    int n_ = 0;
    std::vector<double> A_, T_;
    /// Upstream `saved` — (n, A, T) while shaping is disabled.
    struct SavedShaper {
        int n;
        std::vector<double> A, T;
    };
    std::optional<SavedShaper> saved_;
};

/// Upstream InputShaper printer object ([input_shaper] section).
class InputShaper : public PrinterObject {
public:
    explicit InputShaper(ConfigWrapper& config);

    /// Upstream get_shapers (used by shaper_calibrate).
    const std::array<AxisInputShaper, 3>& getShapers() const
    {
        return shapers_;
    }

    /// Upstream disable_shaping / enable_shaping.
    void disableShaping();
    void enableShaping();
    /// Upstream cmd_SET_INPUT_SHAPER — public so shaper_calibrate's
    /// apply_params can synthesize the command (upstream calls the
    /// command function directly).
    void cmdSetInputShaper(GcodeCommand& gcmd);

private:
    /// Upstream connect (klippy:connect handler).
    void connect();
    /// Upstream _update_kinematics (dual_carriage:update_kinematics).
    void updateKinematics();
    /// Upstream _get_input_shaper_stepper_kinematics.
    motion::InputShaperKinematics* getInputShaperStepperKinematics(
        MCUStepper* stepper);
    /**
     * @brief Upstream _update_input_shaping.  @p throwCommandError selects
     *        CommandError (gcmd path) vs ConfigError (connect path).
     */
    void updateInputShaping(bool throwCommandError);

    Printer* printer_ = nullptr;
    ToolHead* toolhead_ = nullptr;
    std::array<AxisInputShaper, 3> shapers_;
    /// Upstream input_shaper_stepper_kinematics (is_sk per wrapped stepper).
    std::vector<motion::InputShaperKinematics*> inputShaperStepperKinematics_;
};

/// Register the [input_shaper] module (klippy/extras/input_shaper.py).
void registerInputShaperModule(class ModuleRegistry& registry);

} // namespace tether::klipper::host
