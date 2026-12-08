#pragma once

/**
 * @file FirmwareRetraction.hpp
 * @brief Firmware retraction state machine
 *
 * Ports klippy/extras/firmware_retraction.py: G10 retracts and G11
 * unretracts through a relative E move. The move only happens on a
 * state transition — a repeated G10 (or G11 while not retracted) is a
 * no-op. SET_RETRACTION resets the retracted flag.
 */

#include <limits>

namespace tether::klipper::klippy {

/**@brief Firmware retraction parameters. */
struct FirmwareRetractionParams {
    double retractLength = 0.0; /**< Retract length (mm) */
    double retractSpeed = 20.0; /**< Retract speed (mm/s) */
    double unretractLength = 0.0; /**< Additional unretract length (mm) */
    double unretractSpeed = 10.0; /**< Unretract speed (mm/s) */
    double zHop = 0.0; /**< Z hop height (mm) (Tether extension) */
};

/**@brief Firmware retraction state machine. */
class FirmwareRetraction {
public:
    explicit FirmwareRetraction(FirmwareRetractionParams params = {})
        : params_(params) {}

    /**
     * @brief Set the retraction parameters.
     * @param params  Lengths, speeds, Z hop, extra unretract.
     */
    void setParams(FirmwareRetractionParams params) { params_ = params; }

    /**
     * @brief Get the current parameters.
     * @return Active firmware-retraction parameter set.
     */
    const FirmwareRetractionParams& params() const { return params_; }

    /**
     * @brief Execute a retract (G10).
     *
     * Upstream only moves on the !is_retracted -> retracted transition;
     * a repeated G10 is a no-op. Returns the E-axis movement to apply
     * (negative = retract), or NaN when no move is needed.
     * @return E delta in mm, or NaN if already retracted.
     */
    double retract() {
        if (isRetracted_) {
            return std::numeric_limits<double>::quiet_NaN();
        }
        isRetracted_ = true;
        return -params_.retractLength;
    }

    /**
     * @brief Execute an unretract (G11).
     *
     * Upstream only moves on the is_retracted -> unretracted
     * transition; a G11 while not retracted is a no-op. Returns the
     * E-axis movement to apply (positive = unretract: retract_length +
     * unretract_extra_length), or NaN when no move is needed.
     * @return E delta in mm, or NaN if not retracted.
     */
    double unretract() {
        if (!isRetracted_) {
            return std::numeric_limits<double>::quiet_NaN();
        }
        isRetracted_ = false;
        return params_.retractLength + params_.unretractLength;
    }

    /**
     * @brief Clear the retracted flag without moving (SET_RETRACTION).
     *
     * Upstream cmd_SET_RETRACTION sets self.is_retracted = False after
     * updating the parameters.
     */
    void clearRetracted() { isRetracted_ = false; }

    /**
     * @brief Check if currently retracted.
     * @return true between G10 and G11.
     */
    bool isRetracted() const { return isRetracted_; }

    /**
     * @brief Get the Z hop amount.
     * @return configured Z hop while retracted, else 0.
     */
    double zHop() const { return isRetracted_ ? params_.zHop : 0.0; }

private:
    FirmwareRetractionParams params_;
    bool isRetracted_ = false;
};

} // namespace tether::klipper::klippy
