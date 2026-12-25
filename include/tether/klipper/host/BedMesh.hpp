#pragma once

/**
 * @file BedMesh.hpp
 * @brief KLIPPY-042 — host port of klippy/extras/bed_mesh.py: the
 *        `[bed_mesh]` module (BedMesh), BedMeshCalibrate (config +
 *        BED_MESH_CALIBRATE), ProbeManager (probe point generation,
 *        substitutes, rapid-scan path), RapidScanHelper,
 *        MoveSplitter, ZMesh (lagrange/bicubic/direct interpolation)
 *        and ProfileManager (BED_MESH_PROFILE + SAVE_CONFIG storage).
 *
 * Coroutine mapping: upstream BED_MESH_CALIBRATE blocks inside the
 * gcode coroutine; here the probe sequence runs as a detached reactor
 * Task on a durable GcodeCommand (same pattern as
 * PrinterHoming::runHome / ProbeCommandHelper::schedule).  The actual
 * point-to-point probing is delegated to the existing
 * ProbePointsHelper (automatic + manual METHOD paths) and a ported
 * RapidScanHelper coroutine (METHOD=rapid_scan on probe_eddy_current).
 *
 * Move transform: BedMesh installs itself via
 * GCodeMove::setMoveTransform at config load (upstream
 * gcode_move.set_move_transform(self), no force).  exclude_object
 * chains on top of it through the same set_move_transform(force)
 * mechanism used upstream.
 */

#include <array>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "tether/klipper/host/Kinematics.hpp" // Coord, MoveTransform
#include "tether/klipper/host/ManualProbe.hpp" // ProbeResult
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/Probe.hpp" // ProbePointsHelper
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::motion {
struct MotionNurbsCurveData;
enum class MotionArcPlane : int;
}

namespace tether::klipper::host {

class ConfigWrapper;
class GcodeCommand;
class GcodeDispatch;
class GCodeMove;
class Printer;
class PrinterProbe;
class ToolHead;
class WebRequest;

/// Upstream BedMeshError — mesh/interpolation failures.
class BedMeshError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

/// A 2D point (upstream (x, y) tuples).
using MeshPoint = std::array<double, 2>;

/// Upstream ZrefMode.
enum class ZrefMode { kDisabled = 0, kInMesh = 1, kProbe = 2 };

/// Upstream mesh_config keys carried into ZMesh params plus the
/// min/max bounds probe_finalize computes (PROFILE_OPTIONS set).
struct MeshParams {
    double minX = 0., maxX = 0., minY = 0., maxY = 0.;
    int xCount = 0, yCount = 0;
    int meshXPPs = 0, meshYPPs = 0;
    std::string algo;
    double tension = 0.;
};

/// Upstream self.mesh_config (the configurable subset of MeshParams).
struct MeshConfig {
    int xCount = 0, yCount = 0;
    int meshXPPs = 0, meshYPPs = 0;
    std::string algo;
    double tension = 0.;
};

/// Upstream self.orig_config — the config-file defaults update_config
/// resets to before applying g-code overrides.
struct OrigMeshConfig {
    std::optional<double> radius;
    std::optional<MeshPoint> origin;
    MeshConfig meshConfig;
    MeshPoint meshMin{0., 0.}, meshMax{0., 0.};
};

/**
 * @brief Upstream ZMesh — probed matrix + interpolated mesh matrix
 * with calc_z lookup.  Supports 'lagrange', 'bicubic' and 'direct'
 * (interpolation disabled) algorithms exactly as upstream.
 */
class ZMesh {
public:
    ZMesh(const MeshParams& params, const std::string& name);

    /// Upstream build_mesh — throws BedMeshError on interpolation failure.
    void buildMesh(const std::vector<std::vector<double>>& zMatrix);

    /// Upstream calc_z.
    double calcZ(double x, double y) const;
    /**
     * @brief Bilinear value plus exact cell-interior partial derivatives.
     *
     * Outside the mesh the upstream clamped lookup is directionally
     * constant, so the corresponding partial derivative is exactly zero.
     * At cell boundaries the derivative is inherently one-sided; callers
     * that need a side-specific derivative should evaluate infinitesimally
     * inside that side.
     * @return {z, dz/dx, dz/dy}
     */
    std::array<double, 3> calcZAndGradient(double x, double y) const;
    /// Interpolated mesh-grid dimensions/coordinates in mesh coordinates.
    int meshXCount() const { return meshXCount_; }
    int meshYCount() const { return meshYCount_; }
    double xGridCoordinate(int index) const { return getXCoordinate(index); }
    double yGridCoordinate(int index) const { return getYCoordinate(index); }
    /// Upstream get_z_range / get_z_average (average rounded half-even
    /// to 2 decimals like Python round()).
    std::pair<double, double> getZRange() const;
    double getZAverage() const;
    /// Upstream set_zero_reference / set_mesh_offsets.
    void setZeroReference(double x, double y);
    void setMeshOffsets(const std::array<std::optional<double>, 2>& offsets);

    // -- Accessors ---------------------------------------------------------
    const MeshParams& meshParams() const { return meshParams_; }
    const std::string& profileName() const { return profileName_; }
    const std::optional<std::vector<std::vector<double>>>& probedMatrix()
        const
    {
        return probedMatrix_;
    }
    const std::optional<std::vector<std::vector<double>>>& meshMatrix()
        const
    {
        return meshMatrix_;
    }
    const std::array<double, 2>& meshOffsets() const { return meshOffsets_; }

    /// Upstream print_probed_matrix / print_mesh.
    void printProbedMatrix(
        const std::function<void(const std::string&)>& printFunc) const;
    void printMesh(
        const std::function<void(const std::string&)>& printFunc,
        std::optional<double> moveZ) const;

private:
    using Matrix = std::vector<std::vector<double>>;

    void sampleDirect(const Matrix& zMatrix);
    void sampleLagrange(const Matrix& zMatrix);
    void sampleBicubic(const Matrix& zMatrix);
    std::pair<std::vector<double>, std::vector<double>> lagrangeCoords()
        const;
    double calcLagrange(const std::vector<double>& lpts, double c, int vec,
                        int axis) const;
    std::tuple<double, double, double, double, double> getXCtlPts(
        int x, int y) const;
    std::tuple<double, double, double, double, double> getYCtlPts(
        int x, int y) const;
    static double cardinalSpline(
        const std::tuple<double, double, double, double, double>& p,
        double tension);
    double getXCoordinate(int index) const;
    double getYCoordinate(int index) const;
    /// Upstream _get_linear_index -> (t, idx).
    std::pair<double, int> getLinearIndex(double coord, int axis) const;
    /// Upstream get_mesh_matrix / get_probed_matrix (rounded to 6dp) —
    /// implemented via matrixToStatus/pyRound at the call sites.

    MeshParams meshParams_;
    std::string profileName_;
    std::optional<Matrix> probedMatrix_;
    std::optional<Matrix> meshMatrix_;
    std::array<double, 2> meshOffsets_{0., 0.};
    double meshXMin_ = 0., meshXMax_ = 0., meshYMin_ = 0., meshYMax_ = 0.;
    int meshXCount_ = 0, meshYCount_ = 0;
    int xMult_ = 0, yMult_ = 0;
    double meshXDist_ = 0., meshYDist_ = 0.;
    std::string algo_;
    double tension_ = 0.;
};

/**
 * @brief Upstream MoveSplitter — subdivides transformed moves so the
 * mesh z-adjustment is applied incrementally (split_delta_z threshold
 * every move_check_distance mm of XY travel).
 */
class MoveSplitter {
public:
    MoveSplitter(double splitDeltaZ, double moveCheckDistance);

    void initialize(const ZMesh* mesh, double fadeOffset);
    void buildMove(const std::vector<double>& prevPos,
                   const std::vector<double>& nextPos, double factor);
    /// Upstream split() — returns the next sub-move, or nullopt once
    /// the traverse is complete.
    std::optional<std::vector<double>> split();
    bool traverseComplete() const { return traverseComplete_; }

private:
    double calcZOffset(const std::vector<double>& pos) const;
    void setNextMove(double distanceFromPrev);

    double splitDeltaZ_ = 0.025;
    double moveCheckDistance_ = 5.;
    const ZMesh* zMesh_ = nullptr;
    double fadeOffset_ = 0.;
    std::vector<double> prevPos_, nextPos_, currentPos_;
    double zFactor_ = 0., zOffset_ = 0.;
    double distanceChecked_ = 0., totalMoveLength_ = 0.;
    std::vector<bool> axisMove_;
    bool traverseComplete_ = false;
};

class BedMesh;
class BedMeshCalibrate;

/**
 * @brief Upstream RapidScanHelper — METHOD=rapid_scan probing for
 * probe_eddy_current: moves across the mesh at scan height while a
 * probe session records hits within the SAMPLE_TIME window.
 */
class RapidScanHelper {
public:
    RapidScanHelper(ConfigWrapper& config, class ProbeManager& probeManager,
                    std::function<std::string(const std::vector<ProbeResult>&)>
                        finalizeCallback);

    /// Upstream perform_rapid_scan — coroutine form.
    Task<void> performRapidScan(std::shared_ptr<GcodeCommand> gcmd);

private:
    void raiseTool(std::shared_ptr<GcodeCommand> gcmd, double scanHeight);
    void moveToScanHeight(std::shared_ptr<GcodeCommand> gcmd,
                          double scanHeight);
    static MeshPoint applyOffsets(const MeshPoint& point,
                                  const std::array<double, 3>& offsets);

    Printer* printer_ = nullptr;
    class ProbeManager* probeManager_ = nullptr;
    double speed_ = 50.;
    double scanHeight_ = 5.;
    std::function<std::string(const std::vector<ProbeResult>&)>
        finalizeCallback_;
};

/**
 * @brief Upstream ProbeManager — generates the zig-zag probe point
 * list, expands faulty regions into substitute points, tracks the
 * zero-reference mode, and owns the ProbePointsHelper / RapidScanHelper
 * used to run the actual probe sequence.
 */
class ProbeManager {
public:
    using FinalizeCallback =
        std::function<std::string(const std::vector<ProbeResult>&)>;

    ProbeManager(ConfigWrapper& config, const OrigMeshConfig& origConfig,
                 FinalizeCallback finalizeCallback);

    /// Upstream generate_points (throws BedMeshError).
    void generatePoints(const MeshConfig& meshConfig,
                        const MeshPoint& meshMin, const MeshPoint& meshMax,
                        std::optional<double> radius,
                        std::optional<MeshPoint> origin,
                        const std::string& probeMethod = "automatic");

    /// Upstream start_probe — coroutine form.
    Task<void> startProbe(std::shared_ptr<GcodeCommand> gcmd);

    const std::vector<MeshPoint>& getBasePoints() const { return basePoints_; }
    /// Upstream get_std_path — substitutes expanded + zero-ref appended.
    std::vector<MeshPoint> getStdPath() const;
    /// Upstream iter_rapid_path materialized (point, is_sample) pairs.
    std::vector<std::pair<MeshPoint, bool>> iterRapidPath() const;
    const std::optional<MeshPoint>& getZeroRefPos() const
    {
        return zeroRefPos_;
    }
    ZrefMode getZeroRefMode() const { return zrefMode_; }
    const std::map<int, std::vector<MeshPoint>>& getSubstitutes() const
    {
        return substitutes_;
    }
    double overshoot() const { return overshoot_; }
    bool isRound() const { return isRound_; }

private:
    void initFaultyRegions(ConfigWrapper& config);
    void processFaultyRegions(const MeshPoint& minPt,
                              const MeshPoint& maxPt,
                              std::optional<double> radius);
    std::vector<std::pair<MeshPoint, bool>> genFaultyPath(
        const MeshPoint& lastPt, int idx, bool ascndX, bool dirChange) const;
    std::vector<MeshPoint> genDirChange(const MeshPoint& lastPt,
                                        const MeshPoint& nextPt,
                                        bool ascndX) const;
    std::vector<MeshPoint> genArc(const MeshPoint& origin, double radius,
                                  int start, int step, int count) const;

    Printer* printer_ = nullptr;
    double cfgOvershoot_ = 0.;
    const OrigMeshConfig* origConfig_ = nullptr;
    std::vector<std::pair<MeshPoint, MeshPoint>> faultyRegions_;
    double overshoot_ = 0.;
    std::optional<MeshPoint> zeroRefPos_;
    ZrefMode zrefMode_ = ZrefMode::kDisabled;
    bool isRound_ = false;
    std::vector<MeshPoint> basePoints_;
    std::map<int, std::vector<MeshPoint>> substitutes_;
    FinalizeCallback finalizeCallback_;
    ProbePointsHelper probeHelper_;
    std::unique_ptr<RapidScanHelper> rapidScanHelper_;
};

/**
 * @brief Upstream BedMeshCalibrate — [bed_mesh] config parsing,
 * BED_MESH_CALIBRATE command, probe point management and the
 * probe_finalize mesh construction.
 */
class BedMeshCalibrate {
public:
    BedMeshCalibrate(ConfigWrapper& config, BedMesh* bedmesh);

    /// Upstream print_generated_points.
    void printGeneratedPoints(
        const std::function<void(const std::string&)>& printFunc,
        bool truncate = false) const;

    /// Upstream update_config — throws CommandError/BedMeshError.
    void updateConfig(GcodeCommand& gcmd);
    /// Upstream dump_calibration — returns a status-value dict.
    StatusValue dumpCalibration(GcodeCommand* gcmd = nullptr);

    /// Upstream probe_finalize — ProbePointsHelper callback.
    std::string probeFinalize(const std::vector<ProbeResult>& positions);

    /// The profile name chosen by the in-flight/last calibrate
    /// (nullopt mirrors upstream None — set by adaptive meshes).
    const std::optional<std::string>& profileName() const
    {
        return profileName_;
    }
    const MeshConfig& meshConfig() const { return meshConfig_; }
    const MeshPoint& meshMin() const { return meshMin_; }
    const MeshPoint& meshMax() const { return meshMax_; }
    const OrigMeshConfig& origConfig() const { return origConfig_; }
    ProbeManager& probeManager() { return *probeMgr_; }

private:
    void initMeshConfig(ConfigWrapper& config);
    void verifyAlgorithm(
        const std::function<void(const std::string&)>& raise);
    bool setAdaptiveMesh(GcodeCommand& gcmd);
    void cmdBedMeshCalibrate(GcodeCommand& gcmd);
    /// Coroutine body of BED_MESH_CALIBRATE (upstream blocks in gcode).
    Task<void> runCalibration(std::shared_ptr<GcodeCommand> gcmd);
    void schedule(Task<void> task) { pendingTasks_.push_back(std::move(task)); }
    void dumpPoints(const std::vector<std::array<double, 3>>& probedPts,
                    const std::vector<std::array<double, 3>>& correctedPts)
        const;

    Printer* printer_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    BedMesh* bedmesh_ = nullptr;
    OrigMeshConfig origConfig_;
    std::optional<double> radius_;
    std::optional<MeshPoint> origin_;
    MeshPoint meshMin_{0., 0.}, meshMax_{0., 0.};
    double adaptiveMargin_ = 0.;
    MeshConfig meshConfig_;
    std::unique_ptr<ProbeManager> probeMgr_;
    std::optional<std::string> profileName_ = "default";
    std::vector<Task<void>> pendingTasks_;
};

/// One stored bed-mesh profile ([bed_mesh <name>] autosave section).
struct BedMeshProfile {
    std::vector<std::vector<double>> points;
    MeshParams meshParams;
};

/**
 * @brief Upstream ProfileManager — BED_MESH_PROFILE LOAD/SAVE/REMOVE
 * plus the in-memory/autosave profile store surfaced through status.
 */
class ProfileManager {
public:
    ProfileManager(ConfigWrapper& config, BedMesh* bedmesh);

    const std::map<std::string, BedMeshProfile>& getProfiles() const
    {
        return profiles_;
    }
    /// Upstream save_profile (also called after each calibration).
    void saveProfile(const std::string& profName);
    /// Upstream load_profile — throws CommandError.
    void loadProfile(const std::string& profName);
    void removeProfile(const std::string& profName);
    /// Upstream _check_incompatible_profiles (not auto-invoked upstream).
    void checkIncompatibleProfiles();
    /// Status payload for the 'profiles' key of bed_mesh status.
    StatusValue profilesStatus() const;

private:
    void cmdBedMeshProfile(GcodeCommand& gcmd);

    Printer* printer_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    BedMesh* bedmesh_ = nullptr;
    std::string name_;
    std::map<std::string, BedMeshProfile> profiles_;
    std::vector<std::string> incompatibleProfiles_;
};

/**
 * @brief Upstream BedMesh — the 'bed_mesh' printer object, the
 * gcode_move MoveTransform applying mesh z-adjustment with fade, and
 * the owner of BedMeshCalibrate + ProfileManager.
 */
class BedMesh : public PrinterObject, public MoveTransform {
public:
    explicit BedMesh(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

    // -- MoveTransform ------------------------------------------------------
    void move(const Coord& newPos, double speed) override;
    Coord getPosition() const override;
    bool canMoveArc(const Coord& startPos, const Coord& endPos,
                    motion::MotionArcPlane plane) const override;
    void moveArc(const Coord& startPos, const Coord& endPos,
                 const Coord& center, motion::MotionArcPlane plane,
                 bool clockwise, double speed) override;

    /**
     * @brief Compile the exact bilinear-mesh transform of one straight
     * logical move as a degree-2 piecewise polynomial NURBS in XYZE.
     *
     * Within each interpolated mesh cell z(x,y) is bilinear; substituting
     * the straight X/Y interpolation makes the transformed Z exactly
     * quadratic in the logical line parameter. The returned curve is
     * therefore analytic, not fitted, with certifiedDeviationMm == 0.
     */
    std::optional<motion::MotionNurbsCurveData> compileTransformedLine(
        const Coord& prevPos, const Coord& nextPos, double factor) const;

    /**
     * @brief Compile a mesh-transformed XY-plane circular/helical arc as
     * an adaptive cubic Hermite NURBS in XYZE.
     *
     * The exact transformed curve is transcendental and therefore not a
     * finite rational NURBS. This compiler preserves exact endpoint and
     * derivative data at every adaptive knot and certifies the interior
     * deviation with the analytic cubic-Hermite remainder bound; the
     * certificate is stored in the returned curve. Mesh-cell derivative
     * discontinuities are inserted as exact
     * breakpoints whenever the circular X/Y path crosses a grid line.
     */
    std::optional<motion::MotionNurbsCurveData> compileTransformedArc(
        const Coord& prevPos, const Coord& nextPos, const Coord& center,
        motion::MotionArcPlane plane, bool clockwise, double factor) const;

private:
    /**
     * True when the transformed start position is continuous with the
     * physical position currently chained in the toolhead/executor. Fade
     * transitions can make upstream bed-mesh correction discontinuous at a
     * move boundary; those transitions intentionally remain on the
     * compatibility splitter because a continuous native curve cannot
     * represent an instantaneous correction jump.
     */
    bool nativeStartContinuous(const ToolHead& toolhead,
                               const Coord& logicalStart,
                               double factor) const;

public:
    // -- Upstream API used by calibrate/profile code ------------------------
    void setMesh(std::unique_ptr<ZMesh> mesh);
    ZMesh* getMesh() const { return zMesh_.get(); }
    void updateStatus();
    ProfileManager& profileManager() { return *pmgr_; }
    BedMeshCalibrate& calibrate() { return *bmc_; }

    /// Upstream dump response body shared by the webhooks endpoint and
    /// the KlippyServer bridge's bed_mesh/dump_mesh endpoint.  meshArgs
    /// is the upstream optional "mesh_args" dict (empty = none).
    StatusMap dumpMeshResponse(const StatusMap& meshArgs);

private:
    void handleConnect();
    double getZFactor(double zPos) const;
    void cmdBedMeshOutput(GcodeCommand& gcmd);
    void cmdBedMeshMap(GcodeCommand& gcmd);
    void cmdBedMeshClear(GcodeCommand& /*gcmd*/);
    void cmdBedMeshOffset(GcodeCommand& gcmd);
    /// Upstream _handle_dump_request — webhooks endpoint
    /// "bed_mesh/dump_mesh".
    void handleDumpRequest(WebRequest& req);

    Printer* printer_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    GCodeMove* gcodeMove_ = nullptr;
    ToolHead* toolhead_ = nullptr;

    std::unique_ptr<BedMeshCalibrate> bmc_;
    std::unique_ptr<ProfileManager> pmgr_;
    std::unique_ptr<ZMesh> zMesh_;
    MoveSplitter splitter_;

    // Upstream self.last_position — refreshed by get_position as well as
    // the move handlers (mutable: MoveTransform::getPosition is const).
    mutable std::vector<double> lastPosition_ = {0., 0., 0., 0.};

    double horizontalMoveZ_ = 5.;
    /// Certified-deviation target for transcendental transformed curves (mm).
    double transformedGeometryTolerance_ = 1e-4;
    double fadeStart_ = 1., fadeEnd_ = 0., fadeDist_ = 0.;
    static constexpr double kFadeDisable = 0x7FFFFFFF;
    bool logFadeComplete_ = false;
    std::optional<double> baseFadeTarget_;
    double fadeTarget_ = 0.;
    double toolOffset_ = 0.;

    StatusMap status_;
};

/// Upstream bed_mesh.load_config — registers the `bed_mesh` module
/// (Singleton; only instantiated for a [bed_mesh] section).
void registerBedMeshModule(ModuleRegistry& registry);

} // namespace tether::klipper::host
