/**
 * @file OracleExecutionPrediction.cpp
 * @brief IExecutionPrediction implementation over the deterministic
 *        Klipper execution oracle (tether_klipper#67).
 */

#include "tether/klipper/oracle/OracleExecutionPrediction.hpp"

#include <cmath>
#include <stdexcept>

namespace tether::klipper::oracle {

std::vector<GCodeExport::PredictedMoveOut> OracleExecutionPrediction::plan(
    const std::vector<GCodeExport::PredictionMoveIn>& moves)
{
    using GCodeExport::PredictedMoveOut;

    std::vector<PredictedMoveOut> out(moves.size());
    if (moves.empty())
        return out;

    PlannerOracle oracle(config_);

    // Position the oracle at the stream start (positions are absolute;
    // junction geometry depends on direction, not frame).
    const auto pos4 = [](const auto& xyz, double e) {
        std::array<double, 4> p{0.0, 0.0, 0.0, e};
        for (std::size_t i = 0; i < 3 && i < xyz.dim(); ++i)
            p[i] = xyz.unchecked(i);
        return p;
    };
    oracle.setPosition(pos4(moves.front().begin, 0.0));

    // Feed the stream. Accel caps reproduce upstream runtime-limit
    // capture semantics: a change affects subsequently constructed
    // moves only, exactly how M204/SET_VELOCITY_LIMIT would be emitted.
    double ePos = 0.0;
    double currentAccel = config_.maxAccel;
    constexpr double capEps = 1e-9;
    std::vector<std::size_t> fedIndices;
    for (std::size_t i = 0; i < moves.size(); ++i) {
        const auto& m = moves[i];
        const double cap = std::isfinite(m.accelCapMmPerSec2)
                               ? std::min(m.accelCapMmPerSec2,
                                          config_.maxAccel)
                               : config_.maxAccel;
        if (std::abs(cap - currentAccel) > capEps * currentAccel) {
            oracle.setVelocityLimits(std::nullopt, cap, std::nullopt,
                                     std::nullopt);
            currentAccel = cap;
        }
        ePos += m.extrusionDeltaMm;

        const double xyzLen = m.lengthMm;
        const bool hasMotion =
            xyzLen > 1e-12 || std::abs(m.extrusionDeltaMm) > 1e-12;
        if (!hasMotion)
            continue; // zero-length: dropped upstream, zero output here

        oracle.addMove(pos4(m.end, ePos), m.feedrateMmPerS);
        fedIndices.push_back(i);
    }
    oracle.flush();

    const auto& resolved = oracle.moves();
    if (resolved.size() != fedIndices.size())
        throw std::runtime_error(
            "oracle prediction count mismatch — stream alignment lost");

    for (std::size_t k = 0; k < resolved.size(); ++k) {
        const auto& r = resolved[k];
        PredictedMoveOut o;
        o.startV = r.startV;
        o.cruiseV = r.cruiseV;
        o.endV = r.endV;
        o.accelT = r.accelT;
        o.cruiseT = r.cruiseT;
        o.decelT = r.decelT;
        o.accel = r.accel;
        out[fedIndices[k]] = o;
    }
    return out;
}

} // namespace tether::klipper::oracle
