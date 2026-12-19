/**
 * @file gcode_motion_export.cpp
 * @brief Example: export a certified, count-optimized G-code program from a
 *        full Tether `MotionPlan`.
 *
 * Pipeline: parse G-code → convert to a NURBS path → build a Pareto velocity
 * profile → export a backend-neutral program (lines or lines+arcs) within a
 * certified geometric tolerance → emit G-code + JSON report + SVG overlay.
 */

#include <argparse/argparse.hpp>

#include "common/ParseArgs.hpp"

#include <tether/gcode/PlanningSegmentBuilder.hpp>
#include <tether/gcode/GCodeInterpreter.hpp>
#include <tether/motion_planner/geometry/PiecewiseNurbsPath.hpp>
#include <tether/motion_planner/geometry/PlanningSegmentConverter.hpp>
#include <tether/motion_planner/PathAdapter.hpp>
#include <tether/motion_planner/MotionPlan.hpp>
#include <tether/motion_planner/analytical/ParetoTimeEnergyOptimalVelocityPlanner.hpp>
#include <tether/motion_planner/analytical/TrajectorySampler.hpp>
#include <tether/export/GCodeEmitter.hpp>
#include <tether/export/GCodeExecutionModel.hpp>
#include <tether/export/MotionPlanGCodeExport.hpp>
#include <tether/export/SVGExporter.hpp>
#include <tether/klipper/klippy/GCodeExportBridge.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

namespace {

using GCode::PlanningSegment;
using tether::motion::NurbsCurve;
using tether::motion::RVec;

/**
 * Canonicalize Klipper XZ arcs for Tether's parser: Klipper uses (X,Z) for
 * G18 while Tether's canonical cyclic order is (Z,X), which reverses angular
 * orientation. Swap G2/G3 while G18 is active.
 */
std::string canonicalizeKlipperXZArcs(const std::string& text) {
    std::istringstream in(text);
    std::ostringstream out;
    std::string line;
    std::string plane = "G17";
    while (std::getline(in, line)) {
        std::string code = line;
        const auto semi = code.find(';');
        if (semi != std::string::npos) code = code.substr(0, semi);
        std::istringstream ls(code);
        std::string word;
        while (ls >> word) {
            if (word == "G17" || word == "G18" || word == "G19") {
                plane = word;
            }
        }
        if (plane == "G18") {
            std::string replaced = line;
            // Swap standalone G2/G3 words.
            std::string resultLine;
            resultLine.reserve(replaced.size());
            size_t i = 0;
            while (i < replaced.size()) {
                if (replaced[i] == 'G' && i + 1 < replaced.size() &&
                    (replaced[i + 1] == '2' || replaced[i + 1] == '3') &&
                    (i == 0 || !std::isalnum(
                                   static_cast<unsigned char>(replaced[i - 1])))) {
                    const bool isEnd =
                        i + 2 >= replaced.size() ||
                        !std::isalnum(static_cast<unsigned char>(replaced[i + 2]));
                    if (isEnd) {
                        resultLine += (replaced[i + 1] == '2') ? "G3" : "G2";
                        i += 2;
                        continue;
                    }
                }
                resultLine += replaced[i++];
            }
            out << resultLine << "\n";
        } else {
            out << line << "\n";
        }
    }
    return out.str();
}

std::string jsonEscape(const std::string& s) {
    std::string out;
    for (char c : s) {
        switch (c) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default: out += c; break;
        }
    }
    return out;
}

} // namespace

int main(int argc, char** argv) {
    argparse::ArgumentParser program("gcode_motion_export");
    program.add_description(
        "Export a certified, count-optimized G-code program from a Tether "
        "motion plan.");

    program.add_argument("gcode_file").help("Input G-code file path");
    program.add_argument("-o", "--output")
        .default_value(std::string("compressed.gcode"))
        .help("Output G-code file (default: compressed.gcode)");
    program.add_argument("--tolerance").default_value(0.02).scan<'g', double>();
    program.add_argument("--primitives")
        .default_value(std::string("lines-arcs"));
    program.add_argument("--optimality").default_value(std::string("fast"));
    program.add_argument("--dialect").default_value(std::string("klipper"));
    program.add_argument("--input-dialect")
        .default_value(std::string("klipper"));
    program.add_argument("--engine").default_value(std::string("klipper-scv"));
    program.add_argument("--square-corner-velocity")
        .default_value(5.0)
        .scan<'g', double>();
    program.add_argument("--max-velocity").default_value(200.0).scan<'g', double>();
    program.add_argument("--max-accel").default_value(3000.0).scan<'g', double>();
    program.add_argument("--max-jerk").default_value(1000.0).scan<'g', double>();
    program.add_argument("--arc-resolution").default_value(1.0).scan<'g', double>();
    program.add_argument("--max-nodes")
        .default_value(100000)
        .scan<'d', int>();
    program.add_argument("--report").default_value(std::string());
    program.add_argument("--svg").default_value(std::string());
    program.add_argument("--absolute-e").flag();
    program.add_argument("--geometry-only").flag();
    program.add_argument("--recompress").flag();
    program.add_argument("--no-recompress").flag();
    program.add_argument("--recompress-threads")
        .default_value(0)
        .scan<'d', int>();

    if (!Tether::Examples::parseArgs(program, argc, argv)) return 1;

    const std::string gcodeFile = program.get<std::string>("gcode_file");
    const std::string outputFile = program.get<std::string>("--output");
    const double tolerance = program.get<double>("--tolerance");
    const std::string primitivesStr = program.get<std::string>("--primitives");
    const std::string optimalityStr = program.get<std::string>("--optimality");
    const std::string dialectStr = program.get<std::string>("--dialect");
    const std::string inputDialect = program.get<std::string>("--input-dialect");
    const std::string engineStr = program.get<std::string>("--engine");
    const double scv = program.get<double>("--square-corner-velocity");
    const double maxVelocity = program.get<double>("--max-velocity");
    const double maxAccel = program.get<double>("--max-accel");
    const double maxJerk = program.get<double>("--max-jerk");
    const double arcResolution = program.get<double>("--arc-resolution");
    const int maxNodes = program.get<int>("--max-nodes");
    const std::string reportFile = program.get<std::string>("--report");
    const std::string svgFile = program.get<std::string>("--svg");
    const bool absoluteE = program.get<bool>("--absolute-e");
    const bool geometryOnly = program.get<bool>("--geometry-only");
    // Recompression is on by default: it collapses slicer-tessellated
    // polylines into certified exact arcs / fitted splines, which is what
    // makes large real-world files tractable downstream.
    const bool recompress =
        program.get<bool>("--recompress") ||
        !program.get<bool>("--no-recompress");
    const int recompressThreads = program.get<int>("--recompress-threads");

    // 1. Read file.
    std::ifstream file(gcodeFile);
    if (!file) {
        std::cerr << "ERROR: cannot open " << gcodeFile << "\n";
        return 1;
    }
    std::stringstream ss;
    ss << file.rdbuf();
    std::string gcodeText = ss.str();

    // 2. Canonicalize XZ arcs if the input is Klipper. Non-motion lines
    //    (fan/temperature commands, Klipper SET_* commands, comments,
    //    action commands like G28) are NOT filtered anymore: the builder
    //    preserves them as passthrough commands that are re-emitted
    //    verbatim at their source position.
    std::string filtered = gcodeText;
    if (inputDialect == "klipper") {
        filtered = canonicalizeKlipperXZArcs(filtered);
    }

    // 3. Parse.
    auto parseResult = GCode::PlanningSegmentBuilder::fromText(filtered);
    if (!parseResult.error.ok()) {
        GCode::InterpreterConfig retryConfig;
        retryConfig.stopOnError = false;
        auto retry = GCode::PlanningSegmentBuilder::fromText(filtered, retryConfig);
        if (!retry.segments.empty()) parseResult = std::move(retry);
    }
    auto& segments = parseResult.segments;
    if (segments.empty()) {
        std::cerr << "ERROR: no motion segments parsed\n";
        return 1;
    }

    // Parse every preserved non-motion line with the klippy G-code
    // parser so consumers receive the full command metadata (command
    // word, params, named params) as objects — the verbatim text stays
    // authoritative for re-emission.
    tether::klipper::klippy::attachParsedCommands(parseResult.commands);

    // 5-6. Convert to NURBS path, carrying the builder's passthrough
    //     commands through at their source arc-length positions.
    tether::motion::SegmentRecompressOptions recompressOptions;
    recompressOptions.enabled = recompress;
    recompressOptions.tolerance = tolerance;
    recompressOptions.maxThreads =
        recompressThreads > 0 ? static_cast<std::size_t>(recompressThreads)
                              : std::size_t{0};
    auto nurbsResult =
        tether::motion::piecewiseNurbsFromSegments(
            segments, recompressOptions, &parseResult.commands);

    // 7. Validate provenance. Recompression merges pieces, so the 1:1
    //    segment map is replaced by per-piece source ranges; either form is
    //    acceptable, but one of them must be present and complete.
    const bool haveRanges = !nurbsResult.sourcePieceRanges.empty();
    if (!haveRanges &&
        nurbsResult.sourceSegmentIndices.size() !=
            nurbsResult.path.numPieces()) {
        std::cerr << "ERROR: converter provenance unavailable\n";
        return 1;
    }
    if (haveRanges &&
        nurbsResult.sourcePieceRanges.size() != nurbsResult.path.numPieces()) {
        std::cerr << "ERROR: incomplete source-piece ranges\n";
        return 1;
    }

    const std::size_t numPieces = nurbsResult.path.numPieces();

    // First source segment of output piece j (used for role/line lookup).
    auto sourceSegmentOf = [&](std::size_t j) -> std::size_t {
        if (j < nurbsResult.sourceSegmentIndices.size())
            return nurbsResult.sourceSegmentIndices[j];
        return 0;
    };

    // 8. Piece roles.
    std::vector<GCodeExport::MotionRole> pieceRoles(numPieces);
    for (std::size_t j = 0; j < numPieces; ++j) {
        const auto src = sourceSegmentOf(j);
        pieceRoles[j] = segments[src].isRapid ? GCodeExport::MotionRole::Rapid
                                              : GCodeExport::MotionRole::Feed;
    }

    // 9. Extrusion interpolation spans.
    //
    //    With recompression, an output piece replaces a *range* of source
    //    pieces. Because extrusion-rate changes are semantic hard breaks, the
    //    rate within a range is uniform, so summing the source deltas over the
    //    range gives the exact original extrusion for the merged piece.
    std::vector<GCodeExport::PiecewiseLinearAuxProvider::PieceSpanE> eSpans;
    eSpans.reserve(numPieces);
    {
        double sCum = 0.0;
        double eCum = 0.0;
        for (std::size_t j = 0; j < numPieces; ++j) {
            const double pieceLen = nurbsResult.path.piece(j).length();
            const double e0 = eCum;
            double deltaE = 0.0;
            if (haveRanges) {
                const auto [b, e] = nurbsResult.sourcePieceRanges[j];
                const auto& origMap = nurbsResult.originalPieceSourceSegments;
                for (std::size_t k = b; k < e; ++k) {
                    const std::size_t seg =
                        k < origMap.size() ? origMap[k] : k;
                    if (seg < segments.size())
                        deltaE += segments[seg].extrusionDelta;
                }
            } else {
                const auto src = sourceSegmentOf(j);
                if (src < segments.size())
                    deltaE = segments[src].extrusionDelta;
            }
            const double e1 = e0 + deltaE;
            eSpans.push_back({sCum, sCum + pieceLen, e0, e1});
            sCum += pieceLen;
            eCum = e1;
        }
    }

    // Stable ordering domain for zero-length events: the 1-based source
    // line number, shared with passthrough commands' inputOrder so
    // dwells/aux events/commands interleave exactly as in the input.
    auto sourceLineOfSegment = [&](std::size_t segIdx) -> std::size_t {
        if (segIdx < segments.size()) {
            if (segments[segIdx].sourceLineNumber > 0) {
                return static_cast<std::size_t>(
                    segments[segIdx].sourceLineNumber);
            }
            const int32_t bi = segments[segIdx].blockIndex;
            if (bi >= 0 &&
                static_cast<std::size_t>(bi) < parseResult.blocks.size() &&
                parseResult.blocks[static_cast<std::size_t>(bi)]
                        .lineNumber > 0) {
                return static_cast<std::size_t>(
                    parseResult.blocks[static_cast<std::size_t>(bi)]
                        .lineNumber);
            }
        }
        // Fallback for synthetic segments (discontinuity bridges): keep
        // the ordering unique and after all real line numbers.
        return std::numeric_limits<std::size_t>::max() - segIdx;
    };

    // 10. Auxiliary events.
    std::vector<GCodeExport::ExportedAuxEvent> auxEvents;
    for (const auto& zl : nurbsResult.zeroLengthAuxMotions) {
        GCodeExport::ExportedAuxEvent ev;
        ev.sourceS = zl.arcLength;
        ev.position = nurbsResult.path.evaluatePosition(zl.arcLength);
        ev.auxDelta = {zl.extrusionDelta};
        ev.feedMmPerMin = zl.feedRateMmPerMin > 0.0 ? zl.feedRateMmPerMin
                                                    : 60.0 * maxVelocity;
        ev.inputOrder = sourceLineOfSegment(zl.sourceSegmentIndex);
        auxEvents.push_back(std::move(ev));
    }

    // Dwells from converter.
    std::vector<GCodeExport::ExportedDwell> dwells;
    for (std::size_t d = 0; d < nurbsResult.dwellPoints.size(); ++d) {
        GCodeExport::ExportedDwell dwell;
        dwell.sourceS = nurbsResult.dwellPoints[d].arcLength;
        dwell.durationSeconds = nurbsResult.dwellPoints[d].duration;
        dwell.position = nurbsResult.path.evaluatePosition(dwell.sourceS);
        dwell.inputOrder =
            d < nurbsResult.dwellSourceSegmentIndices.size()
                ? sourceLineOfSegment(
                      nurbsResult.dwellSourceSegmentIndices[d])
                : d;
        dwells.push_back(std::move(dwell));
    }

    // Passthrough commands (non-motion lines preserved verbatim).
    std::vector<GCodeExport::ExportedCommand> commands;
    for (const auto& c : nurbsResult.commands) {
        GCodeExport::ExportedCommand cmd;
        cmd.sourceS = c.arcLength;
        cmd.text = c.text;
        cmd.inputOrder = static_cast<std::size_t>(c.sourceOrder);
        cmd.parsed = c.parsed;
        commands.push_back(std::move(cmd));
    }

    // 11. PathAdapter.
    MotionPlanner::PathAdapter<3, double> pathAdapter(std::move(nurbsResult.path));

    // 12. Segment velocity limits.
    if (!nurbsResult.feedRates.empty()) {
        pathAdapter.setSegmentVelocityLimits(nurbsResult.feedRates);
    }

    // 13. Dwell points.
    if (!nurbsResult.dwellPoints.empty()) {
        std::vector<std::pair<double, double>> dp;
        dp.reserve(nurbsResult.dwellPoints.size());
        for (const auto& d : nurbsResult.dwellPoints) {
            dp.emplace_back(d.arcLength, d.duration);
        }
        pathAdapter.setDwellPoints(dp);
    }

    // 14. Corner velocities.
    const double junctionDeviation =
        scv * scv * (std::sqrt(2.0) - 1.0) / maxAccel;
    pathAdapter.computeCornerVelocities(junctionDeviation, maxAccel);

    // 15. Kinematic limits.
    MotionPlanner::KinematicLimits<3, double> limits;
    limits.path.maxPathVelocity = maxVelocity;
    limits.path.maxPathAcceleration = maxAccel;
    limits.path.maxPathJerk = maxJerk;
    limits.path.jerkLimitEnabled = (maxJerk > 0.0);
    for (int i = 0; i < 3; ++i) {
        limits.axis.maxVelocity[i] = maxVelocity;
        limits.axis.maxAcceleration[i] = maxAccel;
        limits.axis.maxJerk[i] = maxJerk;
    }
    limits.axis.jerkLimitEnabled = limits.path.jerkLimitEnabled;

    // 16. Profile.
    MotionPlanner::analytical::ParetoTimeEnergyOptimalVelocityPlanner<3, double>
        profiler(limits);
    const std::size_t plannerSamples = std::min<std::size_t>(
        20000, std::max<std::size_t>(200, pathAdapter.numSegments() * 20));
    auto velocityProfile = profiler.computeProfile(
        pathAdapter, maxVelocity, 0.0, 0.0, plannerSamples);
    if (!velocityProfile || !profiler.failureReason().empty()) {
        std::cerr << "ERROR: velocity planner failed: "
                  << profiler.failureReason() << "\n";
        return 1;
    }

    // 17. Build the plan.
    auto profilePtr = std::shared_ptr<MotionPlanner::VelocityProfile>(
        std::move(velocityProfile));
    MotionPlanner::MotionPlan<3, double> plan(std::move(pathAdapter),
                                              std::move(profilePtr), limits);

    // 18. Repair the analytical source path pointer.
    {
        auto source = plan.analyticalSource();
        if (source) {
            auto sampler =
                std::dynamic_pointer_cast<
                    MotionPlanner::analytical::TrajectorySampler<3, double>>(
                    source);
            if (sampler) sampler->setPath(plan.path());
        }
    }

    // 19. Metadata.
    GCodeExport::ExportInputMetadata metadata;
    metadata.pieceRoles = pieceRoles;
    metadata.dwells = dwells;
    metadata.auxEvents = auxEvents;
    metadata.commands = commands;

    // 20. Aux provider (only when extrusion is semantically present).
    bool anyExtrusion = false;
    for (const auto& sp : eSpans) {
        if (sp.e1 - sp.e0 != 0.0) anyExtrusion = true;
    }
    for (const auto& ev : auxEvents) {
        if (ev.auxDelta[0] != 0.0) anyExtrusion = true;
    }
    std::unique_ptr<GCodeExport::PiecewiseLinearAuxProvider> auxProvider;
    if (anyExtrusion && !geometryOnly) {
        auxProvider =
            std::make_unique<GCodeExport::PiecewiseLinearAuxProvider>(eSpans);
    }

    // 21. Export options.
    GCodeExport::MotionPlanExportOptions exportOptions;
    exportOptions.compression.toleranceMm = tolerance;
    exportOptions.compression.maxNodes = static_cast<std::size_t>(maxNodes);
    exportOptions.compression.primitiveSet =
        primitivesStr == "lines" ? GCodeExport::PrimitiveSet::LinesOnly
                                 : GCodeExport::PrimitiveSet::LinesAndArcs;
    exportOptions.compression.optimalityMode =
        optimalityStr == "fast"
            ? GCodeExport::OptimalityMode::FastGreedyContinuous
            : GCodeExport::OptimalityMode::PieceVertexOptimal;
    exportOptions.compression.executionConfig.squareCornerVelocityMmPerSec = scv;
    exportOptions.compression.executionConfig.maxVelocityMmPerSec = maxVelocity;
    exportOptions.compression.executionConfig.maxAccelMmPerSec2 = maxAccel;
    exportOptions.compression.executionConfig.arcResolutionMm = arcResolution;
    exportOptions.includeNominalExtrusion = !geometryOnly;
    exportOptions.auxProvider = auxProvider.get();

    // 22. Export.
    auto exportResult = GCodeExport::exportMotionPlanGeometry(
        plan, exportOptions, metadata);
    if (exportResult.error.code != GCodeExport::ExportErrorCode::None) {
        std::cerr << "ERROR: export failed: " << exportResult.error.message
                  << "\n";
        return 1;
    }

    // 23. Execution estimate.
    GCodeExport::KlipperScvConfig execConfig;
    execConfig.squareCornerVelocityMmPerSec = scv;
    execConfig.maxVelocityMmPerSec = maxVelocity;
    execConfig.maxAccelMmPerSec2 = maxAccel;
    execConfig.arcResolutionMm = arcResolution;

    GCodeExport::ExecutionEstimate estimate;
    std::string engineLabel = engineStr;
    if (engineStr == "klipper-scv") {
        GCodeExport::KlipperSquareCornerVelocityModel model(execConfig);
        estimate = model.estimate(exportResult.program,
                                  plan.profile()->totalTime());
    } else if (engineStr == "exact-stop") {
        GCodeExport::ExactStopModel model(execConfig);
        estimate = model.estimate(exportResult.program,
                                  plan.profile()->totalTime());
    } else {
        estimate.modelLabel = "none";
        estimate.sourceProfileTimeSeconds = plan.profile()->totalTime();
    }

    // 24-25. Emit and write.
    GCodeExport::EmitterOptions emitterOptions;
    emitterOptions.dialect = dialectStr == "rs274"
                                 ? GCodeExport::GCodeDialect::RS274Tether
                                 : GCodeExport::GCodeDialect::Klipper;
    emitterOptions.absoluteExtrusion = absoluteE;
    emitterOptions.initialPositioningFeedMmPerMin = 60.0 * maxVelocity;
    emitterOptions.maxArcSweepRad =
        exportOptions.compression.maxArcSweepRad;

    GCodeExport::GCodeEmitter emitter(emitterOptions);
    auto emitResult = emitter.emit(exportResult.program);
    if (emitResult.error.code != GCodeExport::ExportErrorCode::None) {
        std::cerr << "ERROR: emit failed: " << emitResult.error.message << "\n";
        return 1;
    }

    std::ofstream out(outputFile);
    if (!out) {
        std::cerr << "ERROR: cannot write " << outputFile << "\n";
        return 1;
    }
    out << emitResult.text;
    out.close();

    const auto& stats = exportResult.program.stats;
    std::cout << "Input pieces: " << stats.inputPieces << "\n";
    std::cout << "Output motion blocks: " << stats.outputMotionBlocks
              << " (" << stats.outputLines << " lines, " << stats.outputArcs
              << " arcs)\n";
    std::cout << "Compression ratio: " << stats.compressionRatio << "\n";
    std::cout << "Max certified deviation: " << stats.maxCertifiedDeviationMm
              << " mm (tolerance " << tolerance << " mm)\n";
    std::cout << "Wrote " << outputFile << "\n";

    // 26. Report.
    if (!reportFile.empty()) {
        std::ofstream rep(reportFile);
        if (rep) {
            const int setupMoves =
                (emitterOptions.emitInitialPositioning &&
                 !exportResult.program.primitives.empty())
                    ? 1
                    : 0;
            rep << std::setprecision(12);
            rep << "{\n";
            rep << "  \"input\": {\n";
            rep << "    \"pieces\": " << stats.inputPieces << ",\n";
            rep << "    \"path_length_mm\": "
                << plan.path().inner().totalLength() << ",\n";
            rep << "    \"profile_time_s\": " << plan.profile()->totalTime()
                << "\n";
            rep << "  },\n";
            rep << "  \"output\": {\n";
            rep << "    \"motion_blocks\": " << stats.outputMotionBlocks
                << ",\n";
            rep << "    \"lines\": " << stats.outputLines << ",\n";
            rep << "    \"arcs\": " << stats.outputArcs << ",\n";
            rep << "    \"aux_events\": " << stats.outputAuxEvents << ",\n";
            rep << "    \"setup_positioning_moves\": " << setupMoves << ",\n";
            rep << "    \"compression_ratio\": " << stats.compressionRatio
                << "\n";
            rep << "  },\n";
            rep << "  \"certificate\": {\n";
            rep << "    \"tolerance_mm\": " << tolerance << ",\n";
            rep << "    \"max_certified_deviation_mm\": "
                << stats.maxCertifiedDeviationMm << ",\n";
            rep << "    \"text_emission_margin_mm\": "
                << exportOptions.compression.textEmissionMarginMm << ",\n";
            rep << "    \"exact_optimal_within_declared_model\": "
                << (stats.exactOptimalWithinDeclaredModel ? "true" : "false")
                << ",\n";
            rep << "    \"optimality_explanation\": \""
                << jsonEscape(stats.optimalityExplanation) << "\"\n";
            rep << "  },\n";
            rep << "  \"optimization\": {\n";
            rep << "    \"input_nodes\": " << stats.inputNodes << ",\n";
            rep << "    \"continuous_inserted_nodes\": "
                << stats.continuousInsertedNodes << ",\n";
            rep << "    \"semantic_groups\": " << stats.semanticGroups << ",\n";
            rep << "    \"candidate_evaluations\": "
                << stats.candidateEvaluations << ",\n";
            rep << "    \"line_candidate_evaluations\": "
                << stats.lineCandidateEvaluations << ",\n";
            rep << "    \"arc_candidate_evaluations\": "
                << stats.arcCandidateEvaluations << ",\n";
            rep << "    \"certificate_cache_hits\": "
                << stats.certificateCacheHits << ",\n";
            rep << "    \"optimization_time_seconds\": "
                << stats.optimizationTimeSeconds << ",\n";
            rep << "    \"feed_clamp_count\": " << stats.feedClampCount << "\n";
            rep << "  },\n";
            rep << "  \"execution\": {\n";
            rep << "    \"engine\": \"" << jsonEscape(engineLabel) << "\",\n";
            rep << "    \"estimated_time_s\": "
                << estimate.estimatedTimeSeconds << ",\n";
            rep << "    \"source_profile_time_s\": "
                << estimate.sourceProfileTimeSeconds << ",\n";
            rep << "    \"time_mismatch_s\": " << estimate.timeMismatchSeconds
                << ",\n";
            rep << "    \"model_label\": \"" << jsonEscape(estimate.modelLabel)
                << "\",\n";
            // The pairwise estimate intentionally does not model Klipper's
            // minimum-cruise-ratio/look-ahead propagation.
            rep << "    \"min_cruise_ratio_modeled\": false,\n";
            rep << "    \"kinematic_violation_count\": "
                << estimate.kinematicViolationCount << "\n";
            rep << "  }\n";
            rep << "}\n";
            std::cout << "Wrote report " << reportFile << "\n";
        }
    }

    // SVG comparison.
    if (!svgFile.empty()) {
        std::vector<GCodeExport::RenderableBezierPath> paths;

        GCodeExport::RenderableBezierPath gray;
        gray.path = plan.path().inner().pieces();
        gray.color = "#999999";
        gray.width = 2.0;
        paths.push_back(std::move(gray));

        std::vector<NurbsCurve> outPieces;
        for (const auto& p : exportResult.program.primitives) {
            if (p.kind == GCodeExport::PrimitiveKind::Line) {
                outPieces.push_back(NurbsCurve::fromLine(p.begin, p.end));
            } else {
                std::size_t u = 0, v = 1;
                switch (p.plane) {
                    case GCodeExport::ExportArcPlane::XY: u = 0; v = 1; break;
                    case GCodeExport::ExportArcPlane::XZ: u = 2; v = 0; break;
                    case GCodeExport::ExportArcPlane::YZ: u = 1; v = 2; break;
                }
                RVec axis1 = RVec::zero(3);
                RVec axis2 = RVec::zero(3);
                axis1[u] = 1.0;
                axis2[v] = 1.0;
                const double startAngle =
                    std::atan2(p.begin.unchecked(v) - p.center.unchecked(v),
                               p.begin.unchecked(u) - p.center.unchecked(u));
                outPieces.push_back(NurbsCurve::fromArc(
                    p.center, p.radiusMm, axis1, axis2, startAngle, p.sweepRad));
            }
        }
        GCodeExport::RenderableBezierPath red;
        red.path = std::move(outPieces);
        red.color = "#cc0000";
        red.width = 1.0;
        paths.push_back(std::move(red));

        GCodeExport::SVGConfig cfg;
        cfg.width = 1200;
        cfg.height = 1200;
        cfg.flipY = true;
        cfg.showGrid = true;
        cfg.gridSpacing = 10.0;
        cfg.gridColor = "#eeeeee";

        GCodeExport::SVGExporter exporter(cfg);
        if (exporter.exportBezierPaths(paths, svgFile)) {
            std::cout << "Wrote SVG " << svgFile << "\n";
        } else {
            std::cerr << "WARNING: failed to export SVG\n";
        }
    }

    return 0;
}
