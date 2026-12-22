#ifndef TETHER_KLIPPER_ORACLE_GCODESTREAM_HPP
#define TETHER_KLIPPER_ORACLE_GCODESTREAM_HPP

// GCodeStream — modal G-code frontend for the planner oracle,
// replicating stock Klipper's gcode_move/gcode_arcs interpretation as
// original C++ from observed behavior (licensing policy: see AGENTS.md;
// upstream is executed black-box only for validation).
//
// Feeds a text G-code stream into the oracle as the move sequence
// stock klippy would plan: modal positioning state (G90/G91, M82/M83,
// G92 offsets, M220 speed factor, M221 extrude factor), feedrate
// persistence, G2/G3 arc segmentation, dwells, and runtime limit/
// pressure-advance commands. Non-motion commands are counted and
// skipped — the oracle models execution, not machine state.

#include <cstddef>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "tether/klipper/oracle/PlannerOracle.hpp"

namespace tether::klipper::oracle {

/**
 * @brief Modal G-code interpreter driving a PlannerOracle.
 *
 * Usage: construct over an OracleConfig, feed lines in stream order
 * via feedLine(), call finish() at end of stream. Inspect the oracle
 * for the resolved execution.
 */
class GCodeStream {
public:
    explicit GCodeStream(const OracleConfig& cfg);

    /// Process one line of G-code (with or without trailing newline).
    /// Throws std::runtime_error on input upstream would reject.
    void feedLine(std::string_view line);

    /// Convenience: feed a whole multi-line buffer.
    void feed(std::string_view text);

    /// End of stream: flush the oracle.
    void finish();

    PlannerOracle& oracle() { return oracle_; }
    const PlannerOracle& oracle() const { return oracle_; }

    // -- diagnostics ----------------------------------------------------

    /// Count of lines whose command was ignored as non-motion
    /// (temperature/fan/homing/unknown — see ignoredCommands()).
    size_t ignoredCount() const { return ignoredCount_; }
    /// Histogram of ignored command words (G28, M104, FOO_BAR, ...).
    const std::map<std::string, size_t>& ignoredCommands() const
    {
        return ignoredCommands_;
    }
    /// Count of moves actually queued into the oracle.
    size_t moveCount() const { return moveCount_; }

private:
    // Modal state — mirrors upstream gcode_move.py fields.
    bool absoluteCoord_ = true;
    bool allowAbsoluteExtrude_ = true;
    std::array<double, 4> basePosition_{{0., 0., 0., 0.}};
    std::array<double, 4> lastPosition_{{0., 0., 0., 0.}};
    double speed_ = 25.;              ///< mm/s (upstream default)
    double speedFactor_ = 1. / 60.;   ///< M220 override / (60*100)
    double extrudeFactor_ = 1.;       ///< M221 override ratio
    int arcPlane_ = 0;                ///< 0=XY(G17) 1=XZ(G18) 2=YZ(G19)
    double arcResolution_ = 1.0;      ///< mm per arc segment
    double paAdvance_ = 0.;           ///< current PA (SET_PRESSURE_ADVANCE)
    double paSmoothTime_ = 0.040;     ///< current PA smooth time

    PlannerOracle oracle_;
    size_t ignoredCount_ = 0;
    size_t moveCount_ = 0;
    std::map<std::string, size_t> ignoredCommands_;

    void cmdLinearMove(const std::map<char, double>& params);
    void cmdArc(bool clockwise, const std::map<char, double>& params,
                const std::map<std::string, std::string>& named);
    void noteIgnored(const std::string& code);
};

} // namespace tether::klipper::oracle

#endif // TETHER_KLIPPER_ORACLE_GCODESTREAM_HPP
