#pragma once

/**
 * @file ShaperDefs.hpp
 * @brief Port of klippy/extras/shaper_defs.py (pinned Klipper commit
 *        ce7002bedf37e938bb483572949f3703ac6476cb) — definitions of the
 *        supported input shapers and impulse (A, T) computation.
 */

#include <stdexcept>
#include <string>
#include <vector>

namespace tether::klipper::host {

/// Upstream SHAPER_VIBRATION_REDUCTION.
inline constexpr double kShaperVibrationReduction = 20.;
/// Upstream DEFAULT_DAMPING_RATIO.
inline constexpr double kDefaultDampingRatio = 0.1;

/// Upstream ShaperError.
class ShaperError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

/// Upstream init_shaper return value: impulse amplitudes A and times T
/// (seconds, relative to the move).
struct ShaperDef {
    std::vector<double> A;
    std::vector<double> T;
};

/// Upstream InputShaperCfg fields consumed by input_shaper.py.
struct ShaperCfg {
    std::string name;
    double minFreq = 0.;
    double maxDampingRatio = 0.;
};

/// Upstream get_none_shaper() -> ([], []).
inline ShaperDef getNoneShaper() { return {}; }

/**
 * @brief Upstream get_shaper_cfg: returns the config for `shaper_name`
 *        (which may carry a "(args)" suffix, stripped before matching).
 *        nullptr when unsupported.
 */
const ShaperCfg* getShaperCfg(const std::string& shaperName);

/**
 * @brief Upstream init_shaper(shaper_name, shaper_freq, damping_ratio).
 *        `shaperName` may be "mzv" or "mzv(5,t=0.1)".  Throws ShaperError
 *        on failure (upstream raises via the supplied error callback).
 */
ShaperDef initShaper(const std::string& shaperName, double shaperFreq,
                     double dampingRatio);

} // namespace tether::klipper::host
