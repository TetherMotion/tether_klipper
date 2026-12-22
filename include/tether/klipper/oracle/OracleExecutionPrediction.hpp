/**
 * @file OracleExecutionPrediction.hpp
 * @brief IExecutionPrediction implementation over the deterministic
 *        Klipper execution oracle (tether_klipper#67).
 *
 * @details
 * Batch-plans a stream of export moves through the oracle exactly as
 * stock Klipper would: lookahead propagates across the whole stream,
 * runtime accel-cap changes are captured per move with upstream
 * M204/SET_VELOCITY_LIMIT timing semantics, extrude-only moves feed
 * with their real E displacement (their Cartesian length is zero but
 * their junction impact is real), and junction geometry comes from the
 * absolute positions carried in the prediction input.
 *
 * Pressure advance is always zero here — the certified-export
 * architecture disables PA on the target and bakes compensation into E.
 *
 * Clean-room constraint: implemented from observed upstream behavior,
 * validated by the differential harness (#66) — no upstream source.
 */
#pragma once

#include <vector>

#include "tether/export/GCodeCompensationBaking.hpp"
#include "tether/klipper/oracle/PlannerOracle.hpp"

namespace tether::klipper::oracle {

class OracleExecutionPrediction final
    : public GCodeExport::IExecutionPrediction {
public:
    explicit OracleExecutionPrediction(OracleConfig config)
        : config_(std::move(config))
    {
        // The certified-export architecture always targets PA=0.
        config_.pressureAdvance = 0.0;
    }

    std::vector<GCodeExport::PredictedMoveOut> plan(
        const std::vector<GCodeExport::PredictionMoveIn>& moves) override;

private:
    OracleConfig config_;
};

} // namespace tether::klipper::oracle
