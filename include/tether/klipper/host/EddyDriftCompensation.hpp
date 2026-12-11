#pragma once

/**
 * @file EddyDriftCompensation.hpp
 * @brief Shared interface for probe thermal-drift compensation
 * (upstream DummyDriftCompensation + register_drift_compensation hook
 * used by [temperature_probe] and probe_eddy_current).
 */

#include <functional>
#include <memory>

#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

/// Upstream DummyDriftCompensation interface implemented by
/// [temperature_probe]'s EddyDriftCompensation helper.
class EddyDriftCompensation {
public:
    virtual ~EddyDriftCompensation() = default;
    virtual double getTemperature() { return 0.; }
    virtual void noteZCalibrationStart() {}
    virtual void noteZCalibrationFinish() {}
    virtual double adjustFreq(double freq, double /*temp*/) {
        return freq;
    }
    virtual double unadjustFreq(double freq) { return freq; }
};

/// Upstream DummyDriftCompensation — no-op default.
class EddyDummyDriftCompensation final : public EddyDriftCompensation {};

/**
 * @brief Probe-object surface needed by [temperature_probe]: the
 * upstream `register_drift_compensation` hook plus `add_client` used by
 * EddyDriftCompensation::collect_sample.  Implemented by
 * PrinterEddyProbe (upstream probe_eddy_current object).
 */
class IEddyDriftProbe {
public:
    virtual ~IEddyDriftProbe() = default;
    /// Upstream register_drift_compensation.
    virtual void registerDriftCompensation(
        std::shared_ptr<EddyDriftCompensation> comp) = 0;
    /// Upstream add_client — cb(msg) -> bool (false unregisters).
    virtual void addClient(
        std::function<bool(const StatusMap& msg)> cb) = 0;
};

} // namespace tether::klipper::host
