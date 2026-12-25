// SPDX-License-Identifier: Apache-2.0 OR MIT
// BedMesh.cpp — master port of klippy/extras/bed_mesh.py (KLIPPY-042)

#include "tether/klipper/host/BedMesh.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cctype>
#include <format>
#include <limits>
#include <stdexcept>

#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/ExcludeObject.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMove.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Probe.hpp"
#include "tether/klipper/host/PythonLiteral.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/host/Webhooks.hpp"
#include "tether/klipper/motion/MotionBackend.hpp"
#include "tether/klipper/klippy/JsonValue.hpp"

namespace tether::klipper::host {
namespace {

constexpr double kPi = 3.14159265358979323846;

ToolHead* lookupToolHead(Printer& printer)
{
    auto obj = printer.lookupObject("toolhead", nullptr);
    return obj ? dynamic_cast<ToolHead*>(obj.get()) : nullptr;
}

ToolHead& requireToolHead(Printer& printer)
{
    ToolHead* th = lookupToolHead(printer);
    if (!th)
        throw ConfigError("toolhead object not available");
    return *th;
}

GcodeDispatch* lookupGcode(Printer& printer)
{
    auto obj = printer.lookupObject("gcode", nullptr);
    return obj ? dynamic_cast<GcodeDispatch*>(obj.get()) : nullptr;
}

/// Durable copy of a live gcode command for reactor Tasks.
std::shared_ptr<GcodeCommand> durableGcmd(GcodeDispatch& gcode,
                                          GcodeCommand& gcmd)
{
    return gcode.createGcodeCommand(gcmd.command(), gcmd.commandLine(),
                                    gcmd.params());
}

std::vector<std::optional<double>> toMoveCoord(const Coord& pos)
{
    std::vector<std::optional<double>> out;
    out.reserve(pos.size());
    for (double v : pos)
        out.push_back(v);
    return out;
}

/// Extract a string from a StatusValue ("" when not a string).
std::string statusAsString(const StatusValue& v)
{
    if (const auto* s = std::get_if<std::string>(&v.data))
        return *s;
    return {};
}

double statusAsDouble(const StatusValue& v, double def = 0.)
{
    if (const auto* d = std::get_if<double>(&v.data))
        return *d;
    if (const auto* i = std::get_if<int64_t>(&v.data))
        return static_cast<double>(*i);
    return def;
}

bool hasParam(const GcodeCommand& gcmd, const std::string& name)
{
    return gcmd.params().find(name) != nullptr;
}

std::optional<std::string> optStrParam(const GcodeCommand& gcmd,
                                       const std::string& name)
{
    if (const std::string* v = gcmd.params().find(name))
        return *v;
    return std::nullopt;
}

/// Upstream gcmd.get_float(name, None).
std::optional<double> optFloat(GcodeCommand& gcmd, const std::string& name)
{
    const std::string* raw = gcmd.params().find(name);
    if (!raw)
        return std::nullopt;
    double v = 0.;
    const char* first = raw->data();
    const char* last = first + raw->size();
    auto [ptr, ec] = std::from_chars(first, last, v);
    if (ec != std::errc() || ptr != last)
        throw CommandError("Unable to parse parameter '" + name + "'");
    return v;
}

std::string lowerAscii(std::string s)
{
    for (char& c : s)
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

std::string trimCopy(const std::string& s)
{
    const size_t b = s.find_first_not_of(" \t\n\r\f\v");
    if (b == std::string::npos)
        return {};
    const size_t e = s.find_last_not_of(" \t\n\r\f\v");
    return s.substr(b, e - b + 1);
}

std::string pyStrDouble(double v)
{
    if (std::isinf(v))
        return v > 0 ? "inf" : "-inf";
    if (std::isnan(v))
        return "nan";
    if (v == std::floor(v) && std::fabs(v) < 1e16) {
        char buf[64];
        std::snprintf(buf, sizeof(buf), "%.1f", v);
        return buf;
    }
    char buf[64];
    auto r = std::to_chars(buf, buf + sizeof(buf), v,
                           std::chars_format::general);
    return std::string(buf, r.ptr);
}

/// Python repr() of a list of (x, y) points for log messages.
std::string reprPoints(const std::vector<MeshPoint>& pts)
{
    std::string out = "[";
    for (size_t i = 0; i < pts.size(); ++i) {
        if (i)
            out += ", ";
        out += "(" + pyStrDouble(pts[i][0]) + ", " +
               pyStrDouble(pts[i][1]) + ")";
    }
    out += "]";
    return out;
}

/// Python repr() of [[min_c, max_c], ...] faulty regions.
std::string reprRegions(
    const std::vector<std::pair<MeshPoint, MeshPoint>>& regions)
{
    std::string out = "[";
    for (size_t i = 0; i < regions.size(); ++i) {
        if (i)
            out += ", ";
        out += "[" + pyStrDouble(regions[i].first[0]) + ", " +
               pyStrDouble(regions[i].first[1]) + "], [" +
               pyStrDouble(regions[i].second[0]) + ", " +
               pyStrDouble(regions[i].second[1]) + "]";
    }
    out += "]";
    return out;
}

std::vector<std::string> splitLines(const std::string& s)
{
    std::vector<std::string> out;
    size_t pos = 0;
    while (pos <= s.size()) {
        const size_t nl = s.find('\n', pos);
        if (nl == std::string::npos) {
            out.push_back(s.substr(pos));
            break;
        }
        out.push_back(s.substr(pos, nl - pos));
        pos = nl + 1;
    }
    return out;
}

/*
 * Report an async command failure the way GcodeDispatch::processCommands
 * does for a synchronous CommandError (mirrors Probe.cpp).
 */
void reportAsyncCommandError(Printer& printer, GcodeDispatch& gcode,
                             const std::string& /*cmdName*/,
                             const std::string& msg)
{
    printer.log(msg);
    const std::string stripped = trimCopy(msg);
    const auto lines = splitLines(stripped);
    if (lines.size() > 1) {
        std::string joined;
        for (size_t i = 0; i < lines.size(); ++i) {
            if (i)
                joined += '\n';
            joined += lines[i];
        }
        gcode.respondInfo(joined, false);
    }
    gcode.respondRaw("!! " + (lines.empty() ? std::string() : lines.front()));
    printer.sendEvent("gcode:command_error");
}

void reportAsyncInternalError(Printer& printer, GcodeDispatch& gcode,
                              const std::string& cmdName,
                              const std::string& msg)
{
    const std::string full =
        "Internal error on command:\"" + cmdName + "\"";
    printer.log(full);
    printer.invokeShutdown(full);
    printer.log(msg);
    reportAsyncCommandError(printer, gcode, cmdName, msg);
}

/// Await @p task inside a fire-and-forget reactor Task, mapping
/// exceptions onto the synchronous-dispatcher error paths.
Task<void> runGuarded(Task<void> task, Printer& printer,
                      GcodeDispatch& gcode, std::string cmdName)
{
    try
    {
        co_await task;
        co_return;
    }
    catch (const CommandError& e)
    {
        reportAsyncCommandError(printer, gcode, cmdName, e.what());
        co_return;
    }
    catch (const std::exception& e)
    {
        reportAsyncInternalError(printer, gcode, cmdName, e.what());
        co_return;
    }
}

// ---------------------------------------------------------------------------
// Upstream module-level helpers
// ---------------------------------------------------------------------------

/// PEP 485 isclose().
bool pyIsclose(double a, double b, double relTol = 1e-9, double absTol = 0.)
{
    return std::fabs(a - b) <=
           std::max(relTol * std::max(std::fabs(a), std::fabs(b)), absTol);
}

/// within(coord, min_c, max_c, tol).
bool within(const MeshPoint& coord, const MeshPoint& minC,
            const MeshPoint& maxC, double tol = 0.)
{
    return (maxC[0] + tol) >= coord[0] && coord[0] >= (minC[0] - tol) &&
           (maxC[1] + tol) >= coord[1] && coord[1] >= (minC[1] - tol);
}

double pyConstrain(double val, double minVal, double maxVal)
{
    return std::min(maxVal, std::max(minVal, val));
}

double pyLerp(double t, double v0, double v1)
{
    return (1. - t) * v0 + t * v1;
}

/// Python round(v, ndigits) — round-half-even via nearbyint.
double pyRound(double v, int ndigits)
{
    double scale = 1.;
    for (int i = 0; i < ndigits; ++i)
        scale *= 10.;
    return std::nearbyint(v * scale) / scale;
}

/// parse_config_pair — comma separated int pair from [bed_mesh] config.
std::pair<int, int> parseConfigPair(ConfigWrapper& config,
                                    const std::string& option, int def,
                                    std::optional<int64_t> minval =
                                        std::nullopt,
                                    std::optional<int64_t> maxval =
                                        std::nullopt)
{
    auto pair = config.getIntListOr(option, std::vector<int64_t>{def, def});
    std::vector<int64_t> vals;
    if (pair)
        vals = *pair;
    if (vals.size() != 2) {
        if (vals.size() != 1) {
            std::string raw;
            if (auto r = config.getOr(option, std::nullopt))
                raw = *r;
            throw ConfigError("bed_mesh: malformed '" + option +
                              "' value: " + raw);
        }
        vals = {vals[0], vals[0]};
    }
    if (minval && (vals[0] < *minval || vals[1] < *minval))
        throw ConfigError("Option '" + option +
                          "' in section bed_mesh must have a minimum of " +
                          std::to_string(*minval));
    if (maxval && (vals[0] > *maxval || vals[1] > *maxval))
        throw ConfigError("Option '" + option +
                          "' in section bed_mesh must have a maximum of " +
                          std::to_string(*maxval));
    return {static_cast<int>(vals[0]), static_cast<int>(vals[1])};
}

/// parse_gcmd_pair — comma separated int pair from a g-code command.
std::pair<int, int> parseGcmdPair(GcodeCommand& gcmd,
                                  const std::string& name,
                                  std::optional<int64_t> minval =
                                      std::nullopt,
                                  std::optional<int64_t> maxval =
                                      std::nullopt)
{
    const std::string* raw = gcmd.params().find(name);
    std::vector<int64_t> pair;
    if (raw) {
        size_t start = 0;
        try {
            while (true) {
                const size_t comma = raw->find(',', start);
                std::string piece = trimCopy(raw->substr(
                    start, comma == std::string::npos
                               ? std::string::npos
                               : comma - start));
                pair.push_back(ConfigFile::parseInt(piece));
                if (comma == std::string::npos)
                    break;
                start = comma + 1;
            }
        } catch (...) {
            throw CommandError("Unable to parse parameter '" + name + "'");
        }
    }
    if (pair.size() != 2) {
        if (pair.size() != 1)
            throw CommandError("Unable to parse parameter '" + name + "'");
        pair = {pair[0], pair[0]};
    }
    if (minval && (pair[0] < *minval || pair[1] < *minval))
        throw CommandError("Parameter '" + name + "' must have a minimum of " +
                           std::to_string(*minval));
    if (maxval && (pair[0] > *maxval || pair[1] > *maxval))
        throw CommandError("Parameter '" + name + "' must have a maximum of " +
                           std::to_string(*maxval));
    return {static_cast<int>(pair[0]), static_cast<int>(pair[1])};
}

/// parse_gcmd_coord — comma separated (x, y) floats from a g-code command.
MeshPoint parseGcmdCoord(GcodeCommand& gcmd, const std::string& name)
{
    const std::string* raw = gcmd.params().find(name);
    MeshPoint out{0., 0.};
    if (!raw)
        throw CommandError("Unable to parse parameter '" + name + "'");
    size_t start = 0;
    try {
        for (int i = 0; i < 2; ++i) {
            const size_t comma = raw->find(',', start);
            const std::string piece = trimCopy(raw->substr(
                start, comma == std::string::npos ? std::string::npos
                                                  : comma - start));
            out[static_cast<size_t>(i)] = ConfigFile::parseFloat(piece);
            if (comma == std::string::npos)
                break;
            start = comma + 1;
        }
    } catch (...) {
        throw CommandError("Unable to parse parameter '" + name + "'");
    }
    return out;
}

// ---------------------------------------------------------------------------
// Status helpers
// ---------------------------------------------------------------------------

StatusValue pointToStatus(const MeshPoint& p)
{
    StatusList l;
    l.items.push_back(statusDouble(p[0]));
    l.items.push_back(statusDouble(p[1]));
    return statusArray(std::move(l));
}

StatusValue pointsToStatus(const std::vector<MeshPoint>& pts)
{
    StatusList l;
    for (const auto& p : pts)
        l.items.push_back(pointToStatus(p));
    return statusArray(std::move(l));
}

/// Upstream get_mesh_matrix / get_probed_matrix: rounded to 6 decimals,
/// [[]] when absent.
StatusValue matrixToStatus(
    const std::optional<std::vector<std::vector<double>>>& m)
{
    StatusList rows;
    if (m) {
        for (const auto& row : *m) {
            StatusList r;
            for (double z : row)
                r.items.push_back(statusDouble(pyRound(z, 6)));
            rows.items.push_back(statusArray(std::move(r)));
        }
    } else {
        rows.items.push_back(statusArray(StatusList{}));
    }
    return statusArray(std::move(rows));
}

StatusValue meshParamsToStatus(const MeshParams& p)
{
    StatusMap m;
    m.items["min_x"] = statusDouble(p.minX);
    m.items["max_x"] = statusDouble(p.maxX);
    m.items["min_y"] = statusDouble(p.minY);
    m.items["max_y"] = statusDouble(p.maxY);
    m.items["x_count"] = statusInt(p.xCount);
    m.items["y_count"] = statusInt(p.yCount);
    m.items["mesh_x_pps"] = statusInt(p.meshXPPs);
    m.items["mesh_y_pps"] = statusInt(p.meshYPPs);
    m.items["algo"] = statusString(p.algo);
    m.items["tension"] = statusDouble(p.tension);
    return statusObject(std::move(m));
}

/// Convert one webhooks `mesh_args` StatusValue into the gcode param
/// text form.  Strings pass through verbatim (upstream params values
/// are used as-is); numbers/bools use their JSON repr so the typed
/// getters parse them; lists/maps serialize to JSON, which the
/// coordinate getters reject just like upstream's non-string values.
std::string statusValueToParamString(const StatusValue& v)
{
    if (const auto* s = std::get_if<std::string>(&v.data))
        return *s;
    if (const auto* b = std::get_if<bool>(&v.data))
        return *b ? "1" : "0";
    return statusValueToJson(v);
}

} // namespace (anonymous helpers)

// ---------------------------------------------------------------------------
// ZMesh
// ---------------------------------------------------------------------------

ZMesh::ZMesh(const MeshParams& params, const std::string& name)
    : meshParams_(params)
{
    profileName_ = name.empty()
                       ? std::format("adaptive-{:X}",
                                     reinterpret_cast<uintptr_t>(this))
                       : name;
    meshXMin_ = params.minX;
    meshXMax_ = params.maxX;
    meshYMin_ = params.minY;
    meshYMax_ = params.maxY;
    algo_ = params.algo;
    tension_ = params.tension;
    const int pxCnt = params.xCount;
    const int pyCnt = params.yCount;
    const int meshXPPs = params.meshXPPs;
    const int meshYPPs = params.meshYPPs;
    meshXCount_ = (pxCnt - 1) * meshXPPs + pxCnt;
    meshYCount_ = (pyCnt - 1) * meshYPPs + pyCnt;
    xMult_ = meshXPPs + 1;
    yMult_ = meshYPPs + 1;
    meshXDist_ = (meshXMax_ - meshXMin_) / (meshXCount_ - 1);
    meshYDist_ = (meshYMax_ - meshYMin_) / (meshYCount_ - 1);
}

void ZMesh::buildMesh(
    const std::vector<std::vector<double>>& zMatrix)
{
    probedMatrix_ = zMatrix;
    if (algo_ == "lagrange")
        sampleLagrange(zMatrix);
    else if (algo_ == "bicubic")
        sampleBicubic(zMatrix);
    else
        sampleDirect(zMatrix);
    // Upstream self.print_mesh(logging.debug) — debug-level only; the
    // host log has no debug channel, so it is omitted.
}

double ZMesh::calcZ(double x, double y) const
{
    if (!meshMatrix_)
        return 0.;
    const auto& tbl = *meshMatrix_;
    const auto [tx, xidx] = getLinearIndex(x + meshOffsets_[0], 0);
    const auto [ty, yidx] = getLinearIndex(y + meshOffsets_[1], 1);
    const double z0 = pyLerp(tx, tbl[static_cast<size_t>(yidx)]
                                        [static_cast<size_t>(xidx)],
                             tbl[static_cast<size_t>(yidx)]
                                 [static_cast<size_t>(xidx + 1)]);
    const double z1 = pyLerp(tx, tbl[static_cast<size_t>(yidx + 1)]
                                        [static_cast<size_t>(xidx)],
                             tbl[static_cast<size_t>(yidx + 1)]
                                 [static_cast<size_t>(xidx + 1)]);
    return pyLerp(ty, z0, z1);
}

std::array<double, 3> ZMesh::calcZAndGradient(double x, double y) const
{
    if (!meshMatrix_)
        return {0., 0., 0.};
    const auto& tbl = *meshMatrix_;
    const double xg = x + meshOffsets_[0];
    const double yg = y + meshOffsets_[1];

    const auto indexFor = [](double coord, double meshMin, double meshDist,
                             int meshCnt) {
        const double meshMax = meshMin + meshDist * (meshCnt - 1);
        int idx = static_cast<int>(
            std::floor((coord - meshMin) / meshDist));
        idx = static_cast<int>(pyConstrain(idx, 0, meshCnt - 2));
        const double c = meshMin + meshDist * idx;
        double t = (coord - c) / meshDist;
        t = pyConstrain(t, 0., 1.);
        const bool inside = coord >= meshMin && coord <= meshMax;
        return std::tuple<double, int, bool>{t, idx, inside};
    };
    const auto [tx, xidx, xInside] =
        indexFor(xg, meshXMin_, meshXDist_, meshXCount_);
    const auto [ty, yidx, yInside] =
        indexFor(yg, meshYMin_, meshYDist_, meshYCount_);

    const double z00 = tbl[static_cast<size_t>(yidx)]
                          [static_cast<size_t>(xidx)];
    const double z10 = tbl[static_cast<size_t>(yidx)]
                          [static_cast<size_t>(xidx + 1)];
    const double z01 = tbl[static_cast<size_t>(yidx + 1)]
                          [static_cast<size_t>(xidx)];
    const double z11 = tbl[static_cast<size_t>(yidx + 1)]
                          [static_cast<size_t>(xidx + 1)];
    const double z = z00 * (1. - tx) * (1. - ty) +
                     z10 * tx * (1. - ty) +
                     z01 * (1. - tx) * ty + z11 * tx * ty;
    const double dzdtX =
        (z10 - z00) * (1. - ty) + (z11 - z01) * ty;
    const double dzdtY =
        (z01 - z00) * (1. - tx) + (z11 - z10) * tx;
    return {z, xInside ? dzdtX / meshXDist_ : 0.,
            yInside ? dzdtY / meshYDist_ : 0.};
}

std::pair<double, double> ZMesh::getZRange() const
{
    if (!meshMatrix_)
        return {0., 0.};
    double meshMin = std::numeric_limits<double>::max();
    double meshMax = std::numeric_limits<double>::lowest();
    for (const auto& row : *meshMatrix_) {
        for (double z : row) {
            meshMin = std::min(meshMin, z);
            meshMax = std::max(meshMax, z);
        }
    }
    return {meshMin, meshMax};
}

double ZMesh::getZAverage() const
{
    if (!meshMatrix_)
        return 0.;
    double sum = 0.;
    size_t count = 0;
    for (const auto& row : *meshMatrix_) {
        for (double z : row) {
            sum += z;
            ++count;
        }
    }
    // Upstream round(avg_z, 2) — banker's rounding via nearbyint.
    return pyRound(sum / static_cast<double>(count), 2);
}

void ZMesh::setZeroReference(double x, double y)
{
    const double offset = calcZ(x, y);
    for (auto* m : {&probedMatrix_, &meshMatrix_}) {
        if (!*m)
            continue;
        for (auto& row : **m)
            for (double& z : row)
                z -= offset;
    }
}

void ZMesh::setMeshOffsets(
    const std::array<std::optional<double>, 2>& offsets)
{
    for (size_t i = 0; i < offsets.size(); ++i)
        if (offsets[i])
            meshOffsets_[i] = *offsets[i];
}

void ZMesh::printProbedMatrix(
    const std::function<void(const std::string&)>& printFunc) const
{
    if (probedMatrix_) {
        std::string msg = "Mesh Leveling Probed Z positions:\n";
        for (const auto& line : *probedMatrix_) {
            for (double x : line)
                msg += std::format(" {:.6f}", x);
            msg += "\n";
        }
        printFunc(msg);
    } else {
        printFunc("bed_mesh: bed has not been probed");
    }
}

void ZMesh::printMesh(
    const std::function<void(const std::string&)>& printFunc,
    std::optional<double> moveZ) const
{
    if (!meshMatrix_) {
        printFunc("bed_mesh: Z Mesh not generated");
        return;
    }
    // get_mesh_matrix() — rounded copy.
    std::vector<std::vector<double>> matrix(meshYCount_,
                                            std::vector<double>(meshXCount_));
    for (int j = 0; j < meshYCount_; ++j)
        for (int i = 0; i < meshXCount_; ++i)
            matrix[static_cast<size_t>(j)][static_cast<size_t>(i)] =
                pyRound((*meshMatrix_)[static_cast<size_t>(j)]
                                     [static_cast<size_t>(i)],
                        6);
    std::string msg =
        std::format("Mesh X,Y: {},{}\n", meshXCount_, meshYCount_);
    if (moveZ)
        msg += std::format("Search Height: {}\n",
                           static_cast<int>(*moveZ));
    msg += std::format("Mesh Offsets: X={:.4f}, Y={:.4f}\n",
                       meshOffsets_[0], meshOffsets_[1]);
    msg += std::format("Mesh Average: {:.2f}\n", getZAverage());
    const auto [rmin, rmax] = getZRange();
    msg += std::format("Mesh Range: min={:.4f} max={:.4f}\n", rmin, rmax);
    msg += std::format("Interpolation Algorithm: {}\n", meshParams_.algo);
    msg += "Measured points:\n";
    for (int yLine = meshYCount_ - 1; yLine >= 0; --yLine) {
        for (double z : matrix[static_cast<size_t>(yLine)])
            msg += std::format("  {:.6f}", z);
        msg += "\n";
    }
    printFunc(msg);
}

double ZMesh::getXCoordinate(int index) const
{
    return meshXMin_ + meshXDist_ * index;
}

double ZMesh::getYCoordinate(int index) const
{
    return meshYMin_ + meshYDist_ * index;
}

std::pair<double, int> ZMesh::getLinearIndex(double coord, int axis) const
{
    double meshMin, meshDist;
    int meshCnt;
    if (axis == 0) {
        meshMin = meshXMin_;
        meshCnt = meshXCount_;
        meshDist = meshXDist_;
    } else {
        meshMin = meshYMin_;
        meshCnt = meshYCount_;
        meshDist = meshYDist_;
    }
    double t = 0.;
    int idx = static_cast<int>(
        std::floor((coord - meshMin) / meshDist));
    idx = static_cast<int>(pyConstrain(idx, 0, meshCnt - 2));
    const double c = axis == 0 ? getXCoordinate(idx) : getYCoordinate(idx);
    t = (coord - c) / meshDist;
    return {pyConstrain(t, 0., 1.), idx};
}

void ZMesh::sampleDirect(const Matrix& zMatrix)
{
    meshMatrix_ = zMatrix;
}

std::pair<std::vector<double>, std::vector<double>> ZMesh::lagrangeCoords()
    const
{
    std::vector<double> xpts, ypts;
    for (int i = 0; i < meshParams_.xCount; ++i)
        xpts.push_back(getXCoordinate(i * xMult_));
    for (int j = 0; j < meshParams_.yCount; ++j)
        ypts.push_back(getYCoordinate(j * yMult_));
    return {xpts, ypts};
}

void ZMesh::sampleLagrange(const Matrix& zMatrix)
{
    Matrix m(static_cast<size_t>(meshYCount_),
             std::vector<double>(static_cast<size_t>(meshXCount_), 0.));
    for (int j = 0; j < meshYCount_; ++j)
        for (int i = 0; i < meshXCount_; ++i)
            m[static_cast<size_t>(j)][static_cast<size_t>(i)] =
                ((i % xMult_) || (j % yMult_))
                    ? 0.
                    : zMatrix[static_cast<size_t>(j / yMult_)]
                           [static_cast<size_t>(i / xMult_)];
    meshMatrix_ = m;
    auto [xpts, ypts] = lagrangeCoords();
    // Interpolate X coordinates (probed Y rows only)
    for (int i = 0; i < meshYCount_; ++i) {
        if (i % yMult_ != 0)
            continue;
        for (int j = 0; j < meshXCount_; ++j) {
            if (j % xMult_ == 0)
                continue;
            const double x = getXCoordinate(j);
            (*meshMatrix_)[static_cast<size_t>(i)][static_cast<size_t>(j)] =
                calcLagrange(xpts, x, i, 0);
        }
    }
    // Interpolate Y coordinates
    for (int i = 0; i < meshXCount_; ++i) {
        for (int j = 0; j < meshYCount_; ++j) {
            if (j % yMult_ == 0)
                continue;
            const double y = getYCoordinate(j);
            (*meshMatrix_)[static_cast<size_t>(j)][static_cast<size_t>(i)] =
                calcLagrange(ypts, y, i, 1);
        }
    }
}

double ZMesh::calcLagrange(const std::vector<double>& lpts, double c,
                           int vec, int axis) const
{
    const int ptCnt = static_cast<int>(lpts.size());
    double total = 0.;
    const auto& tbl = *meshMatrix_;
    for (int i = 0; i < ptCnt; ++i) {
        double n = 1., d = 1.;
        for (int j = 0; j < ptCnt; ++j) {
            if (j == i)
                continue;
            n *= (c - lpts[static_cast<size_t>(j)]);
            d *= (lpts[static_cast<size_t>(i)] - lpts[static_cast<size_t>(j)]);
        }
        const double z =
            axis == 0
                ? tbl[static_cast<size_t>(vec)][static_cast<size_t>(
                      i * xMult_)]
                : tbl[static_cast<size_t>(i * yMult_)]
                      [static_cast<size_t>(vec)];
        total += z * n / d;
    }
    return total;
}

void ZMesh::sampleBicubic(const Matrix& zMatrix)
{
    Matrix m(static_cast<size_t>(meshYCount_),
             std::vector<double>(static_cast<size_t>(meshXCount_), 0.));
    for (int j = 0; j < meshYCount_; ++j)
        for (int i = 0; i < meshXCount_; ++i)
            m[static_cast<size_t>(j)][static_cast<size_t>(i)] =
                ((i % xMult_) || (j % yMult_))
                    ? 0.
                    : zMatrix[static_cast<size_t>(j / yMult_)]
                           [static_cast<size_t>(i / xMult_)];
    meshMatrix_ = m;
    // Interpolate X values
    for (int y = 0; y < meshYCount_; ++y) {
        if (y % yMult_ != 0)
            continue;
        for (int x = 0; x < meshXCount_; ++x) {
            if (x % xMult_ == 0)
                continue;
            const auto pts = getXCtlPts(x, y);
            (*meshMatrix_)[static_cast<size_t>(y)][static_cast<size_t>(x)] =
                cardinalSpline(pts, tension_);
        }
    }
    // Interpolate Y values
    for (int x = 0; x < meshXCount_; ++x) {
        for (int y = 0; y < meshYCount_; ++y) {
            if (y % yMult_ == 0)
                continue;
            const auto pts = getYCtlPts(x, y);
            (*meshMatrix_)[static_cast<size_t>(y)][static_cast<size_t>(x)] =
                cardinalSpline(pts, tension_);
        }
    }
}

std::tuple<double, double, double, double, double> ZMesh::getXCtlPts(
    int x, int y) const
{
    const auto& xRow = (*meshMatrix_)[static_cast<size_t>(y)];
    const int lastPt = meshXCount_ - 1 - xMult_;
    if (x < xMult_) {
        const double p0 = xRow[0], p1 = xRow[0];
        const double p2 = xRow[static_cast<size_t>(xMult_)];
        const double p3 = xRow[static_cast<size_t>(2 * xMult_)];
        return {p0, p1, p2, p3, x / static_cast<double>(xMult_)};
    }
    if (x > lastPt) {
        const double p0 = xRow[static_cast<size_t>(lastPt - xMult_)];
        const double p1 = xRow[static_cast<size_t>(lastPt)];
        const double p2 = xRow[static_cast<size_t>(lastPt + xMult_)];
        const double p3 = p2;
        return {p0, p1, p2, p3,
                (x - lastPt) / static_cast<double>(xMult_)};
    }
    for (int i = xMult_; i < lastPt; i += xMult_) {
        if (x > i && x < i + xMult_) {
            return {xRow[static_cast<size_t>(i - xMult_)],
                    xRow[static_cast<size_t>(i)],
                    xRow[static_cast<size_t>(i + xMult_)],
                    xRow[static_cast<size_t>(i + 2 * xMult_)],
                    (x - i) / static_cast<double>(xMult_)};
        }
    }
    throw BedMeshError("bed_mesh: Error finding x control points");
}

std::tuple<double, double, double, double, double> ZMesh::getYCtlPts(
    int x, int y) const
{
    const int lastPt = meshYCount_ - 1 - yMult_;
    auto col = [&](int row) {
        return (*meshMatrix_)[static_cast<size_t>(row)]
                              [static_cast<size_t>(x)];
    };
    if (y < yMult_) {
        const double p0 = col(0), p1 = col(0);
        const double p2 = col(yMult_);
        const double p3 = col(2 * yMult_);
        return std::make_tuple(p0, p1, p2, p3,
                               y / static_cast<double>(yMult_));
    }
    if (y > lastPt) {
        const double p0 = col(lastPt - yMult_);
        const double p1 = col(lastPt);
        const double p2 = col(lastPt + yMult_);
        const double p3 = p2;
        return std::make_tuple(p0, p1, p2, p3,
                               (y - lastPt) / static_cast<double>(yMult_));
    }
    for (int i = yMult_; i < lastPt; i += yMult_) {
        if (y > i && y < i + yMult_) {
            return std::make_tuple(col(i - yMult_), col(i),
                                   col(i + yMult_), col(i + 2 * yMult_),
                                   (y - i) / static_cast<double>(yMult_));
        }
    }
    throw BedMeshError("bed_mesh: Error finding y control points");
}

double ZMesh::cardinalSpline(
    const std::tuple<double, double, double, double, double>& p,
    double tension)
{
    const double t = std::get<4>(p);
    const double t2 = t * t;
    const double t3 = t2 * t;
    const double m1 = tension * (std::get<2>(p) - std::get<0>(p));
    const double m2 = tension * (std::get<3>(p) - std::get<1>(p));
    const double a = std::get<1>(p) * (2. * t3 - 3. * t2 + 1.);
    const double b = std::get<2>(p) * (-2. * t3 + 3. * t2);
    const double c = m1 * (t3 - 2. * t2 + t);
    const double d = m2 * (t3 - t2);
    return a + b + c + d;
}

// ---------------------------------------------------------------------------
// MoveSplitter
// ---------------------------------------------------------------------------

MoveSplitter::MoveSplitter(double splitDeltaZ, double moveCheckDistance)
    : splitDeltaZ_(splitDeltaZ), moveCheckDistance_(moveCheckDistance)
{
}

void MoveSplitter::initialize(const ZMesh* mesh, double fadeOffset)
{
    zMesh_ = mesh;
    fadeOffset_ = fadeOffset;
}

void MoveSplitter::buildMove(const std::vector<double>& prevPos,
                             const std::vector<double>& nextPos,
                             double factor)
{
    prevPos_ = prevPos;
    nextPos_ = nextPos;
    currentPos_ = prevPos;
    zFactor_ = factor;
    zOffset_ = calcZOffset(prevPos);
    traverseComplete_ = false;
    distanceChecked_ = 0.;
    const size_t n =
        std::min(prevPos.size(), nextPos.size());
    double d2 = 0.;
    for (size_t i = 0; i < n && i < 3; ++i) {
        const double d = nextPos[i] - prevPos[i];
        d2 += d * d;
    }
    totalMoveLength_ = std::sqrt(d2);
    axisMove_.clear();
    for (size_t i = 0; i < n; ++i)
        axisMove_.push_back(
            !pyIsclose(nextPos[i] - prevPos[i], 0., 1e-9, 1e-10));
}

double MoveSplitter::calcZOffset(const std::vector<double>& pos) const
{
    const double z = zMesh_->calcZ(pos[0], pos[1]);
    return zFactor_ * (z - fadeOffset_) + fadeOffset_;
}

void MoveSplitter::setNextMove(double distanceFromPrev)
{
    const double t = distanceFromPrev / totalMoveLength_;
    if (t > 1. || t < 0.)
        throw CommandError(
            "bed_mesh: Slice distance is negative "
            "or greater than entire move length");
    const size_t n = std::min(nextPos_.size(), axisMove_.size());
    for (size_t i = 0; i < nextPos_.size(); ++i) {
        if (i < axisMove_.size() && axisMove_[i])
            currentPos_[i] = pyLerp(t, prevPos_[i], nextPos_[i]);
    }
    (void)n;
}

std::optional<std::vector<double>> MoveSplitter::split()
{
    if (traverseComplete_)
        return std::nullopt;
    if (!axisMove_.empty() && (axisMove_[0] || axisMove_[1])) {
        // X and/or Y axis move, traverse if necessary
        while (distanceChecked_ + moveCheckDistance_ < totalMoveLength_) {
            distanceChecked_ += moveCheckDistance_;
            setNextMove(distanceChecked_);
            const double nextZ = calcZOffset(currentPos_);
            if (std::fabs(nextZ - zOffset_) >= splitDeltaZ_) {
                zOffset_ = nextZ;
                std::vector<double> newpos = currentPos_;
                if (newpos.size() > 2)
                    newpos[2] += zOffset_;
                return newpos;
            }
        }
    }
    // End of move reached
    currentPos_ = nextPos_;
    zOffset_ = calcZOffset(currentPos_);
    // Its okay to add Z-Offset to the final move, since it will not be
    // used again.
    if (currentPos_.size() > 2)
        currentPos_[2] += zOffset_;
    traverseComplete_ = true;
    return currentPos_;
}

// ---------------------------------------------------------------------------
// RapidScanHelper
// ---------------------------------------------------------------------------

constexpr double kMaxHitDist = 2.;
constexpr double kMmWinSpeed = 125.;

RapidScanHelper::RapidScanHelper(
    ConfigWrapper& config, ProbeManager& probeManager,
    std::function<std::string(const std::vector<ProbeResult>&)>
        finalizeCallback)
    : printer_(config.getPrinter()), probeManager_(&probeManager),
      finalizeCallback_(std::move(finalizeCallback))
{
    speed_ = config.getFloatOr("speed", 50., std::nullopt, std::nullopt,
                               0., std::nullopt).value_or(50.);
    scanHeight_ = config.getFloatOr("horizontal_move_z", 5.)
                      .value_or(5.);
}

MeshPoint RapidScanHelper::applyOffsets(
    const MeshPoint& point, const std::array<double, 3>& offsets)
{
    return {point[0] - offsets[0], point[1] - offsets[1]};
}

void RapidScanHelper::raiseTool(std::shared_ptr<GcodeCommand> gcmd,
                                double scanHeight)
{
    // If the nozzle is below scan height raise the tool
    ToolHead& th = requireToolHead(*printer_);
    auto probeObj = printer_->lookupObject("probe");
    auto* pprobe = dynamic_cast<PrinterProbe*>(probeObj.get());
    if (!pprobe)
        throw CommandError("probe object has wrong type");
    Coord curPos = th.getPosition();
    if (curPos.size() > 2 && curPos[2] >= scanHeight)
        return;
    const ProbeParams pparams = pprobe->getProbeParams(gcmd.get());
    // Upstream uses self.scan_height (config value) here, not the
    // g-code override — bug-compatible.
    if (curPos.size() > 2)
        curPos[2] = scanHeight_ + .5;
    th.manualMove(toMoveCoord(curPos), pparams.liftSpeed);
}

void RapidScanHelper::moveToScanHeight(
    std::shared_ptr<GcodeCommand> gcmd, double scanHeight)
{
    const double timeWindow = gcmd->getFloat("SAMPLE_TIME");
    ToolHead& th = requireToolHead(*printer_);
    auto probeObj = printer_->lookupObject("probe");
    auto* pprobe = dynamic_cast<PrinterProbe*>(probeObj.get());
    if (!pprobe)
        throw CommandError("probe object has wrong type");
    Coord curPos = th.getPosition();
    const ProbeParams pparams = pprobe->getProbeParams(gcmd.get());
    if (curPos.size() > 2)
        curPos[2] = scanHeight + .5;
    th.manualMove(toMoveCoord(curPos), pparams.liftSpeed);
    if (curPos.size() > 2)
        curPos[2] = scanHeight;
    th.manualMove(toMoveCoord(curPos), pparams.probeSpeed);
    th.dwell(timeWindow / 2. + .01);
}

Task<void> RapidScanHelper::performRapidScan(
    std::shared_ptr<GcodeCommand> gcmd)
{
    const double speed = gcmd->getFloat("SCAN_SPEED", speed_);
    const double scanHeight =
        gcmd->getFloat("HORIZONTAL_MOVE_Z", scanHeight_);
    gcmd->responder()->respondInfo(
        std::format("Beginning rapid surface scan at height {:.2f}...",
                    scanHeight));
    auto probeObj = printer_->lookupObject("probe");
    auto* pprobe = dynamic_cast<PrinterProbe*>(probeObj.get());
    if (!pprobe)
        throw CommandError("probe object has wrong type");
    ToolHead& th = requireToolHead(*printer_);
    // Calculate time window around which a sample is valid.
    const double scale = std::max(0., 1. - speed / kMmWinSpeed) + 1.;
    const double hitDist = std::min(kMaxHitDist, scale * speed / kMmWinSpeed);
    const double halfWindow = hitDist / speed;
    gcmd->responder()->respondInfo(
        std::format("Sample hit distance +/- {:.4f}mm, time window +/- ms "
                    "{:.4f}",
                    hitDist, halfWindow * 1000.));
    // Upstream mutates the live gcmd params dict.
    gcmd->params().set("SAMPLE_TIME", pyStrDouble(halfWindow * 2.));
    raiseTool(gcmd, scanHeight);
    auto& probeSession = pprobe->startProbeSession(*gcmd);
    const auto offsets = pprobe->getOffsets();
    bool initialMove = true;
    for (const auto& [pos, isProbePt] : probeManager_->iterRapidPath()) {
        const MeshPoint adj = applyOffsets(pos, offsets);
        th.manualMove({adj[0], adj[1]}, speed);
        if (initialMove) {
            initialMove = false;
            moveToScanHeight(gcmd, scanHeight);
        }
        if (isProbePt)
            co_await probeSession.runProbe(gcmd);
    }
    const auto results = probeSession.pullProbedResults();
    th.getLastMoveTime();
    finalizeCallback_(results);
    probeSession.endProbeSession();
    co_return;
}

// ---------------------------------------------------------------------------
// ProbeManager
// ---------------------------------------------------------------------------

ProbeManager::ProbeManager(
    ConfigWrapper& config, const OrigMeshConfig& origConfig,
    FinalizeCallback finalizeCallback)
    : printer_(config.getPrinter()), cfgOvershoot_(0.),
      origConfig_(&origConfig), finalizeCallback_(std::move(finalizeCallback)),
      probeHelper_(config, finalizeCallback_,
                   std::optional<std::vector<MeshPoint>>(
                       std::vector<MeshPoint>{}))
{
    cfgOvershoot_ = config.getFloatOr("scan_overshoot", 0., 1.)
                        .value_or(0.);
    if (auto zrp = config.getFloatListOr("zero_reference_position",
                                         std::nullopt, ",", 2)) {
        if (zrp->size() >= 2)
            zeroRefPos_ = MeshPoint{(*zrp)[0], (*zrp)[1]};
    }
    isRound_ = origConfig.radius.has_value();
    initFaultyRegions(config);
    probeHelper_.useXYOffsets(true);
    rapidScanHelper_ = std::make_unique<RapidScanHelper>(
        config, *this, finalizeCallback_);
}

void ProbeManager::initFaultyRegions(ConfigWrapper& config)
{
    for (int i = 1; i < 100; ++i) {
        const std::string minName =
            std::format("faulty_region_{}_min", i);
        const auto start = config.getFloatListOr(minName, std::nullopt, ",",
                                                 2);
        if (!start)
            break;
        const auto end = config.getFloatList(
            std::format("faulty_region_{}_max", i), ",", 2);
        if (start->size() < 2 || end.size() < 2)
            throw ConfigError("bed_mesh: malformed faulty region");
        // c1 = min point, c3 = max point (corners reorganized)
        MeshPoint c1{std::min((*start)[0], end[0]),
                     std::min((*start)[1], end[1])};
        MeshPoint c3{std::max((*start)[0], end[0]),
                     std::max((*start)[1], end[1])};
        MeshPoint c2{c1[0], c3[1]};
        MeshPoint c4{c3[0], c1[1]};
        // Check for overlapping regions
        for (size_t j = 0; j < faultyRegions_.size(); ++j) {
            const MeshPoint prevC1 = faultyRegions_[j].first;
            const MeshPoint prevC3 = faultyRegions_[j].second;
            const MeshPoint prevC2{prevC1[0], prevC3[1]};
            const MeshPoint prevC4{prevC3[0], prevC1[1]};
            for (const MeshPoint* coord :
                 {&prevC1, &prevC2, &prevC3, &prevC4}) {
                if (within(*coord, c1, c3))
                    throw ConfigError(
                        std::format(
                            "bed_mesh: Existing faulty_region_{} {} overlaps "
                            "added faulty_region_{} {}",
                            j + 1,
                            reprRegions({faultyRegions_[j]}), i,
                            reprRegions({{c1, c3}})));
            }
            for (const MeshPoint* coord : {&c1, &c2, &c3, &c4}) {
                if (within(*coord, prevC1, prevC3))
                    throw ConfigError(
                        std::format(
                            "bed_mesh: Added faulty_region_{} {} overlaps "
                            "existing faulty_region_{} {}",
                            i, reprRegions({{c1, c3}}), j + 1,
                            reprRegions({faultyRegions_[j]})));
            }
        }
        faultyRegions_.emplace_back(c1, c3);
    }
}

void ProbeManager::generatePoints(
    const MeshConfig& meshConfig, const MeshPoint& meshMin,
    const MeshPoint& meshMax, std::optional<double> radius,
    std::optional<MeshPoint> origin, const std::string& probeMethod)
{
    const int xCnt = meshConfig.xCount;
    const int yCnt = meshConfig.yCount;
    const double minX = meshMin[0], minY = meshMin[1];
    double maxX = meshMax[0], maxY = meshMax[1];
    double xDist = std::floor((maxX - minX) / (xCnt - 1) * 100.) / 100.;
    double yDist = std::floor((maxY - minY) / (yCnt - 1) * 100.) / 100.;
    if (xDist < 1. || yDist < 1.)
        throw BedMeshError("bed_mesh: min/max points too close together");

    double effMinX = minX, effMinY = minY, effMaxX = maxX, effMaxY = maxY;
    if (radius) {
        // round bed, min/max needs to be recalculated
        yDist = xDist;
        const double newR = (xCnt / 2) * xDist;
        effMinX = effMinY = -newR;
        effMaxX = effMaxY = newR;
    } else {
        // rectangular bed, only re-calc max_x
        effMaxX = minX + xDist * (xCnt - 1);
    }
    double posY = effMinY;
    std::vector<MeshPoint> points;
    for (int i = 0; i < yCnt; ++i) {
        for (int j = 0; j < xCnt; ++j) {
            // increasing y indicates direction change (zig-zag)
            const double posX =
                !(i % 2) ? effMinX + j * xDist : effMaxX - j * xDist;
            if (!radius) {
                points.push_back({posX, posY});
            } else {
                const double distFromOrigin =
                    std::sqrt(posX * posX + posY * posY);
                if (distFromOrigin <= *radius && origin)
                    points.push_back({(*origin)[0] + posX,
                                      (*origin)[1] + posY});
            }
        }
        posY += yDist;
    }
    if (!zeroRefPos_ || probeMethod == "manual") {
        // Zero Reference Disabled
        zrefMode_ = ZrefMode::kDisabled;
    } else if (within(*zeroRefPos_, meshMin, meshMax)) {
        // Zero Reference position within mesh
        zrefMode_ = ZrefMode::kInMesh;
    } else {
        // Zero Reference position outside of mesh
        zrefMode_ = ZrefMode::kProbe;
    }
    basePoints_ = std::move(points);
    substitutes_.clear();
    // adjust overshoot
    const double ogMinX = origConfig_->meshMin[0];
    const double ogMaxX = origConfig_->meshMax[0];
    const double addOvs =
        std::min(std::max(0., effMinX - ogMinX),
                 std::max(0., ogMaxX - effMaxX));
    overshoot_ = cfgOvershoot_ + std::floor(addOvs);
    const MeshPoint minPt{effMinX, effMinY};
    const MeshPoint maxPt{effMaxX, effMaxY};
    processFaultyRegions(minPt, maxPt, radius);
    probeHelper_.updateProbePoints(getStdPath(), 3);
}

void ProbeManager::processFaultyRegions(
    const MeshPoint& minPt, const MeshPoint& maxPt,
    std::optional<double> radius)
{
    if (faultyRegions_.empty())
        return;
    // Cannot probe a reference within a faulty region
    if (zrefMode_ == ZrefMode::kProbe && zeroRefPos_) {
        for (const auto& [minC, maxC] : faultyRegions_) {
            if (within(*zeroRefPos_, minC, maxC))
                throw BedMeshError(
                    std::format(
                        "bed_mesh: Cannot probe zero reference position at "
                        "({:.2f}, {:.2f}) as it is located within a "
                        "faulty region. Check the value for option "
                        "'zero_reference_position'",
                        (*zeroRefPos_)[0], (*zeroRefPos_)[1]));
        }
    }
    if (basePoints_.empty())
        return;
    // Check to see if any points fall within faulty regions
    double lastY = basePoints_[0][1];
    bool isReversed = false;
    for (size_t i = 0; i < basePoints_.size(); ++i) {
        const MeshPoint& coord = basePoints_[i];
        if (!pyIsclose(coord[1], lastY))
            isReversed = !isReversed;
        lastY = coord[1];
        std::vector<MeshPoint> adjCoords;
        for (const auto& [minC, maxC] : faultyRegions_) {
            if (within(coord, minC, maxC, .00001)) {
                // Point lies within a faulty region
                adjCoords = {{minC[0], coord[1]}, {coord[0], minC[1]},
                             {coord[0], maxC[1]}, {maxC[0], coord[1]}};
                if (isReversed) {
                    // Swap first and last points for zig-zag pattern
                    std::swap(adjCoords[0], adjCoords[3]);
                }
                break;
            }
        }
        if (adjCoords.empty())
            continue;
        std::vector<MeshPoint> validCoords;
        for (const auto& ac : adjCoords) {
            // make sure that coordinates are within the mesh boundary
            if (!radius) {
                if (within(ac, minPt, maxPt, .000001))
                    validCoords.push_back(ac);
            } else {
                const double distFromOrigin =
                    std::sqrt(ac[0] * ac[0] + ac[1] * ac[1]);
                if (distFromOrigin <= *radius)
                    validCoords.push_back(ac);
            }
        }
        if (validCoords.empty())
            throw BedMeshError(std::format(
                "bed_mesh: Unable to generate coordinates"
                " for faulty region at index: {}",
                i));
        substitutes_[static_cast<int>(i)] = std::move(validCoords);
    }
}

std::vector<MeshPoint> ProbeManager::getStdPath() const
{
    std::vector<MeshPoint> path;
    for (size_t idx = 0; idx < basePoints_.size(); ++idx) {
        const auto it = substitutes_.find(static_cast<int>(idx));
        if (it != substitutes_.end()) {
            for (const auto& subPt : it->second)
                path.push_back(subPt);
        } else {
            path.push_back(basePoints_[idx]);
        }
    }
    if (zrefMode_ == ZrefMode::kProbe && zeroRefPos_)
        path.push_back(*zeroRefPos_);
    return path;
}

std::vector<std::pair<MeshPoint, bool>> ProbeManager::iterRapidPath() const
{
    std::vector<std::pair<MeshPoint, bool>> out;
    if (basePoints_.empty())
        return out;
    bool ascndX = true;
    MeshPoint lastBasePt = basePoints_[0];
    MeshPoint lastMvPt = lastBasePt;
    // Generate initial move point
    if (overshoot_) {
        const double overshoot = std::min(8., overshoot_);
        lastMvPt = {lastBasePt[0] - overshoot, lastBasePt[1]};
        out.emplace_back(lastMvPt, false);
    }
    for (size_t idx = 0; idx < basePoints_.size(); ++idx) {
        const MeshPoint& pt = basePoints_[idx];
        // increasing Y indicates direction change
        const bool dirChange =
            !pyIsclose(pt[1], lastBasePt[1], 1e-9, 1e-6);
        const auto subIt = substitutes_.find(static_cast<int>(idx));
        if (subIt != substitutes_.end()) {
            for (const auto& [subPt, isSmp] :
                 genFaultyPath(lastMvPt, static_cast<int>(idx), ascndX,
                               dirChange)) {
                out.emplace_back(subPt, isSmp);
                lastMvPt = subPt;
            }
        } else {
            if (dirChange) {
                for (const auto& dpt :
                     genDirChange(lastMvPt, pt, ascndX))
                    out.emplace_back(dpt, false);
            }
            out.emplace_back(pt, true);
            lastMvPt = pt;
        }
        lastBasePt = pt;
        ascndX = ascndX != dirChange; // ^= dir_change
    }
    if (zrefMode_ == ZrefMode::kProbe && zeroRefPos_) {
        if (overshoot_) {
            double ovs = std::min(4., overshoot_);
            ovs = ascndX ? ovs : -ovs;
            out.emplace_back(MeshPoint{lastMvPt[0] + ovs, lastMvPt[1]},
                             false);
        }
        out.emplace_back(*zeroRefPos_, true);
    }
    return out;
}

std::vector<std::pair<MeshPoint, bool>> ProbeManager::genFaultyPath(
    const MeshPoint& lastPt, int idx, bool ascndX, bool dirChange) const
{
    std::vector<std::pair<MeshPoint, bool>> out;
    const auto& subs = substitutes_.at(idx);
    const size_t subCnt = subs.size();
    if (dirChange) {
        for (const auto& dpt : genDirChange(lastPt, subs[0], ascndX))
            out.emplace_back(dpt, false);
    }
    if (isRound_) {
        // No faulty region path handling for round beds
        for (const auto& pt : subs)
            out.emplace_back(pt, true);
        return out;
    }
    // Check to see if this is the first corner
    bool firstCorner = false;
    if (subCnt == 2 && idx < static_cast<int>(substitutes_.size())) {
        // sorted(self.substitutes.keys())[idx] == idx
        auto it = substitutes_.begin();
        std::advance(it, idx);
        firstCorner = it != substitutes_.end() && it->first == idx;
    }
    out.emplace_back(subs[0], true);
    if (subCnt == 1)
        return out;
    MeshPoint last = subs[0], next = subs[1];
    if (subCnt == 2) {
        if (firstCorner || dirChange) {
            // horizontal move first
            out.emplace_back(MeshPoint{next[0], last[1]}, false);
        } else {
            out.emplace_back(MeshPoint{last[0], next[1]}, false);
        }
        out.emplace_back(next, true);
    } else if (subCnt >= 3) {
        if (dirChange) {
            // first move should be a vertical switch up.  If overshoot
            // is available, simulate another direction change.  Otherwise
            // move inward 2 mm, then up through the faulty region.
            if (overshoot_) {
                for (const auto& dpt : genDirChange(last, next, ascndX))
                    out.emplace_back(dpt, false);
            } else {
                const double shift = ascndX ? -2. : 2.;
                out.emplace_back(
                    MeshPoint{last[0] + shift, last[1]}, false);
                out.emplace_back(
                    MeshPoint{last[0] + shift, next[1]}, false);
            }
            out.emplace_back(next, true);
            last = subs[1];
            next = subs[2];
        } else {
            // vertical move
            out.emplace_back(MeshPoint{last[0], next[1]}, false);
            out.emplace_back(next, true);
            last = subs[1];
            next = subs[2];
            if (subCnt == 4) {
                // Vertical switch up within faulty region
                const double shift = ascndX ? 2. : -2.;
                out.emplace_back(
                    MeshPoint{last[0] + shift, last[1]}, false);
                out.emplace_back(
                    MeshPoint{next[0] - shift, next[1]}, false);
                out.emplace_back(next, true);
                last = subs[2];
                next = subs[3];
            }
        }
        // horizontal move before final point
        out.emplace_back(MeshPoint{next[0], last[1]}, false);
        out.emplace_back(next, true);
    }
    return out;
}

std::vector<MeshPoint> ProbeManager::genDirChange(
    const MeshPoint& lastPt, const MeshPoint& nextPt, bool ascndX) const
{
    std::vector<MeshPoint> out;
    if (!overshoot_)
        return out;
    // overshoot X beyond the outer point
    const double xdir = ascndX ? 1. : -1.;
    const double overshoot = overshoot_ >= 3. ? 2. : overshoot_;
    const MeshPoint ovrPt{lastPt[0] + overshoot * xdir, lastPt[1]};
    out.push_back(ovrPt);
    if (overshoot_ < 3.) {
        // No room to generate an arc, move up to next y
        out.push_back({nextPt[0] + overshoot * xdir, nextPt[1]});
        return out;
    }
    // generate arc
    constexpr int kStepAngle = 3;
    constexpr int kStartAngle = 270;
    const double ydiff = std::fabs(nextPt[1] - lastPt[1]);
    const double xdiff = std::fabs(nextPt[0] - lastPt[0]);
    const double maxRadius = std::min(overshoot_ - 2., 8.);
    const double radius = std::min(ydiff / 2., maxRadius);
    MeshPoint origin{ovrPt[0], lastPt[1] + radius};
    const double nextOriginY = nextPt[1] - radius;
    // determine angle
    int angle;
    if (xdiff < .01) {
        // Move is aligned on the x-axis
        angle = 90;
        if (nextOriginY - origin[1] < .05) {
            // The move can be completed in a single arc
            angle = 180;
        }
    } else {
        // std::atan returns radians; int() truncates toward zero.
        angle = static_cast<int>(std::atan(ydiff / xdiff) * 180. / kPi);
        if ((ascndX && nextPt[0] < lastPt[0]) ||
            (!ascndX && nextPt[0] > lastPt[0]))
            angle = 180 - angle;
    }
    const int count = angle / kStepAngle; // int(angle // 3)
    // Gen first arc
    const int step = kStepAngle * static_cast<int>(xdir);
    const int start = kStartAngle + step;
    for (const auto& arcPt :
         genArc(origin, radius, start, step, count))
        out.push_back(arcPt);
    if (angle == 180)
        // arc complete
        return out;
    // generate next arc
    origin = MeshPoint{nextPt[0] + overshoot * xdir, nextOriginY};
    // start at the angle where the last arc finished
    const int start2 = kStartAngle + count * step;
    // recalculate the count to make sure we generate a full 180
    // degrees.  Add a step for the repeated connecting angle
    const int count2 = 61 - count;
    for (const auto& arcPt : genArc(origin, radius, start2, step, count2))
        out.push_back(arcPt);
    return out;
}

std::vector<MeshPoint> ProbeManager::genArc(const MeshPoint& origin,
                                            double radius, int start,
                                            int step, int count) const
{
    std::vector<MeshPoint> out;
    const int end = start + step * count;
    // create a segment for every 3 degrees of travel
    for (int angle = start; step > 0 ? angle < end : angle > end;
         angle += step) {
        // Python angle % 360 is always non-negative.
        int m = angle % 360;
        if (m < 0)
            m += 360;
        const double radians = m * kPi / 180.;
        const double opp = std::sin(radians) * radius;
        const double adj = std::cos(radians) * radius;
        out.push_back({origin[0] + adj, origin[1] + opp});
    }
    return out;
}

Task<void> ProbeManager::startProbe(std::shared_ptr<GcodeCommand> gcmd)
{
    std::string method = gcmd->get("METHOD", "automatic");
    method = lowerAscii(method);
    bool canScan = false;
    auto probeObj = printer_->lookupObject("probe", nullptr);
    if (probeObj) {
        if (auto* pprobe = dynamic_cast<PrinterProbe*>(probeObj.get())) {
            const StatusMap st = pprobe->getStatus(0.);
            const std::string probeName =
                st.items.count("name") ? statusAsString(st.items.at("name"))
                                       : "";
            canScan = probeName.rfind("probe_eddy_current", 0) == 0;
        }
    }
    if (method == "rapid_scan" && canScan && rapidScanHelper_) {
        co_await rapidScanHelper_->performRapidScan(gcmd);
    } else {
        co_await probeHelper_.startProbe(gcmd);
    }
    co_return;
}

// ---------------------------------------------------------------------------
// BedMeshCalibrate
// ---------------------------------------------------------------------------

BedMeshCalibrate::BedMeshCalibrate(ConfigWrapper& config, BedMesh* bedmesh)
    : printer_(config.getPrinter()), bedmesh_(bedmesh)
{
    gcode_ = lookupGcode(*printer_);
    if (!gcode_)
        throw ConfigError("gcode object not available");
    adaptiveMargin_ = config.getFloatOr("adaptive_margin", 0.)
                          .value_or(0.);
    initMeshConfig(config);
    probeMgr_ = std::make_unique<ProbeManager>(
        config, origConfig_,
        [this](const std::vector<ProbeResult>& results) {
            return probeFinalize(results);
        });
    try {
        probeMgr_->generatePoints(meshConfig_, meshMin_, meshMax_, radius_,
                                  origin_);
    } catch (const BedMeshError& e) {
        throw ConfigError(e.what());
    }
    profileName_ = "default";
    gcode_->registerCommand(
        "BED_MESH_CALIBRATE",
        [this](GcodeCommand& g) { cmdBedMeshCalibrate(g); }, false,
        "Perform Mesh Bed Leveling");
}

void BedMeshCalibrate::initMeshConfig(ConfigWrapper& config)
{
    radius_ = config.getFloatOr("mesh_radius", std::nullopt,
                                std::nullopt, std::nullopt, 0.);
    MeshPoint minPt{0., 0.}, maxPt{0., 0.};
    if (radius_) {
        origin_ = MeshPoint{0., 0.};
        if (auto o = config.getFloatListOr("mesh_origin",
                                           std::vector<double>{0., 0.},
                                           ",", 2)) {
            if (o->size() >= 2)
                origin_ = MeshPoint{(*o)[0], (*o)[1]};
        }
        int64_t cnt = config.getIntOr("round_probe_count", 5, 3,
                                      std::nullopt)
                          .value_or(5);
        // round beds must have an odd number of points along each axis
        if (!(cnt & 1))
            throw ConfigError(
                "bed_mesh: probe_count must be odd for round beds");
        // radius may have precision to .1mm
        *radius_ = std::floor(*radius_ * 10.) / 10.;
        origConfig_.radius = radius_;
        origConfig_.origin = origin_;
        minPt = {-*radius_, -*radius_};
        maxPt = {*radius_, *radius_};
        meshConfig_.xCount = meshConfig_.yCount =
            static_cast<int>(cnt);
    } else {
        // rectangular
        const auto cnts = parseConfigPair(config, "probe_count", 3, 3);
        const auto mn = config.getFloatList("mesh_min", ",", 2);
        const auto mx = config.getFloatList("mesh_max", ",", 2);
        if (mx[0] <= mn[0] || mx[1] <= mn[1])
            throw ConfigError("bed_mesh: invalid min/max points");
        minPt = {mn[0], mn[1]};
        maxPt = {mx[0], mx[1]};
        meshConfig_.xCount = cnts.first;
        meshConfig_.yCount = cnts.second;
    }
    origConfig_.meshMin = meshMin_ = minPt;
    origConfig_.meshMax = meshMax_ = maxPt;
    origConfig_.meshConfig.xCount = meshConfig_.xCount;
    origConfig_.meshConfig.yCount = meshConfig_.yCount;

    const auto pps = parseConfigPair(config, "mesh_pps", 2, 0);
    origConfig_.meshConfig.meshXPPs = meshConfig_.meshXPPs = pps.first;
    origConfig_.meshConfig.meshYPPs = meshConfig_.meshYPPs = pps.second;
    origConfig_.meshConfig.algo = meshConfig_.algo =
        lowerAscii(trimCopy(
            config.getOr("algorithm", "lagrange").value_or("lagrange")));
    origConfig_.meshConfig.tension = meshConfig_.tension =
        config.getFloatOr("bicubic_tension", .2, 0., 2.)
            .value_or(.2);
    // Upstream _verify_algorithm(config.error)
    verifyAlgorithm([](const std::string& msg) { throw ConfigError(msg); });
}

void BedMeshCalibrate::verifyAlgorithm(
    const std::function<void(const std::string&)>& raise)
{
    const int maxProbeCnt = std::max(meshConfig_.xCount, meshConfig_.yCount);
    const int minProbeCnt = std::min(meshConfig_.xCount, meshConfig_.yCount);
    const int maxPps =
        std::max(meshConfig_.meshXPPs, meshConfig_.meshYPPs);
    if (maxPps == 0) {
        // Interpolation disabled
        meshConfig_.algo = "direct";
    } else if (meshConfig_.algo != "lagrange" &&
               meshConfig_.algo != "bicubic") {
        raise(std::format("bed_mesh: Unknown algorithm <%s>",
                          meshConfig_.algo));
    } else if (meshConfig_.algo == "lagrange" && maxProbeCnt > 6) {
        // Lagrange interpolation tends to oscillate when using more
        // than 6 samples
        raise(std::format(
            "bed_mesh: cannot exceed a probe_count of 6 when using "
            "lagrange interpolation. Configured Probe Count: {}, {}",
            meshConfig_.xCount, meshConfig_.yCount));
    } else if (meshConfig_.algo == "bicubic" && minProbeCnt < 4) {
        if (maxProbeCnt > 6) {
            raise(std::format(
                "bed_mesh: invalid probe_count option when using bicubic "
                "interpolation.  Combination of 3 points on one axis with "
                "more than 6 on another is not permitted. "
                "Configured Probe Count: {}, {}",
                meshConfig_.xCount, meshConfig_.yCount));
        } else {
            printer_->log(
                std::format(
                    "bed_mesh: bicubic interpolation with a probe_count of "
                    "less than 4 points detected.  Forcing lagrange "
                    "interpolation. Configured Probe Count: {}, {}",
                    meshConfig_.xCount, meshConfig_.yCount));
            meshConfig_.algo = "lagrange";
        }
    }
}

void BedMeshCalibrate::printGeneratedPoints(
    const std::function<void(const std::string&)>& printFunc,
    bool truncate) const
{
    double xOffset = 0., yOffset = 0.;
    auto probeObj = printer_->lookupObject("probe", nullptr);
    if (probeObj) {
        if (auto* pprobe = dynamic_cast<PrinterProbe*>(probeObj.get())) {
            const auto offsets = pprobe->getOffsets();
            xOffset = offsets[0];
            yOffset = offsets[1];
        }
    }
    printFunc("bed_mesh: generated points\nIndex"
              " |  Tool Adjusted  |   Probe");
    const auto& points = probeMgr_->getBasePoints();
    for (size_t i = 0; i < points.size(); ++i) {
        if (i >= 50 && truncate) {
            const size_t end = points.size() - 1;
            printFunc(std::format("...points {} through {} truncated", i,
                                  end));
            break;
        }
        const auto& [x, y] = points[i];
        const std::string adjPt =
            std::format("({:.1f}, {:.1f})", x - xOffset, y - yOffset);
        const std::string meshPt = std::format("({:.1f}, {:.1f})", x, y);
        printFunc(std::format("  {:<4}| {:<16}| {}", i, adjPt, meshPt));
    }
    if (const auto& zrp = probeMgr_->getZeroRefPos()) {
        printFunc(std::format(
            "bed_mesh: zero_reference_position is ({:.2f}, {:.2f})",
            (*zrp)[0], (*zrp)[1]));
    }
    const auto& substitutes = probeMgr_->getSubstitutes();
    if (!substitutes.empty()) {
        printFunc("bed_mesh: faulty region points");
        for (const auto& [i, v] : substitutes) {
            const auto& pt = points[static_cast<size_t>(i)];
            printFunc(std::format("{} ({:.2f}, {:.2f}), substituted points: {}",
                                  i, pt[0], pt[1], reprPoints(v)));
        }
    }
}

bool BedMeshCalibrate::setAdaptiveMesh(GcodeCommand& gcmd)
{
    if (!gcmd.getInt("ADAPTIVE", 0))
        return false;
    auto eoObj = printer_->lookupObject("exclude_object", nullptr);
    auto* excludeObjects =
        eoObj ? dynamic_cast<ExcludeObject*>(eoObj.get()) : nullptr;
    if (!excludeObjects) {
        gcmd.responder()->respondInfo(
            "Exclude objects not enabled. Using full mesh...");
        return false;
    }
    const StatusMap eoStatus = excludeObjects->getStatus(0.);
    std::vector<double> listOfX, listOfY;
    auto it = eoStatus.items.find("objects");
    if (it != eoStatus.items.end()) {
        if (const auto* arr =
                std::get_if<std::unique_ptr<StatusList>>(&it->second.data)) {
            for (const auto& objVal : (*arr)->items) {
                const auto* objMap =
                    std::get_if<std::unique_ptr<StatusMap>>(&objVal.data);
                if (!objMap)
                    continue;
                auto pit = (*objMap)->items.find("polygon");
                if (pit == (*objMap)->items.end())
                    continue;
                const auto* poly = std::get_if<std::unique_ptr<StatusList>>(
                    &pit->second.data);
                if (!poly)
                    continue;
                for (const auto& ptVal : (*poly)->items) {
                    const auto* ptArr =
                        std::get_if<std::unique_ptr<StatusList>>(
                            &ptVal.data);
                    if (!ptArr || (*ptArr)->items.size() < 2)
                        continue;
                    listOfX.push_back(
                        statusAsDouble((*ptArr)->items[0]));
                    listOfY.push_back(
                        statusAsDouble((*ptArr)->items[1]));
                }
            }
        }
    }
    size_t objectCount = 0;
    if (it != eoStatus.items.end()) {
        if (const auto* arr =
                std::get_if<std::unique_ptr<StatusList>>(&it->second.data))
            objectCount = (*arr)->items.size();
    }
    if (listOfX.empty())
        return false;
    const double margin =
        gcmd.getFloat("ADAPTIVE_MARGIN", adaptiveMargin_);

    // List all exclude_object points by axis and iterate over
    // all polygon points, and pick the min and max or each axis
    const auto [minXI, maxXI] =
        std::minmax_element(listOfX.begin(), listOfX.end());
    const auto [minYI, maxYI] =
        std::minmax_element(listOfY.begin(), listOfY.end());
    // Define bounds of adaptive mesh area
    MeshPoint meshMinA{*minXI, *minYI};
    MeshPoint meshMaxA{*maxXI, *maxYI};
    MeshPoint adjustedMin{meshMinA[0] - margin, meshMinA[1] - margin};
    MeshPoint adjustedMax{meshMaxA[0] + margin, meshMaxA[1] + margin};

    // Force margin to respect original mesh bounds
    adjustedMin[0] = std::max(adjustedMin[0], origConfig_.meshMin[0]);
    adjustedMin[1] = std::max(adjustedMin[1], origConfig_.meshMin[1]);
    adjustedMax[0] = std::min(adjustedMax[0], origConfig_.meshMax[0]);
    adjustedMax[1] = std::min(adjustedMax[1], origConfig_.meshMax[1]);

    MeshPoint adjustedSize{adjustedMax[0] - adjustedMin[0],
                           adjustedMax[1] - adjustedMin[1]};

    // Compute a ratio between the adapted and original sizes
    const double ratio0 =
        adjustedSize[0] /
        (origConfig_.meshMax[0] - origConfig_.meshMin[0]);
    const double ratio1 =
        adjustedSize[1] /
        (origConfig_.meshMax[1] - origConfig_.meshMin[1]);

    gcmd.responder()->respondInfo(
        std::format("Found {} objects", objectCount));
    // Upstream prints the tuples; reproduce readable output.
    gcmd.responder()->respondInfo(
        std::format("Original mesh bounds: ({}, {}), ({}, {})",
                    pyStrDouble(origConfig_.meshMin[0]),
                    pyStrDouble(origConfig_.meshMin[1]),
                    pyStrDouble(origConfig_.meshMax[0]),
                    pyStrDouble(origConfig_.meshMax[1])));
    gcmd.responder()->respondInfo(
        std::format("Original probe count: ({}, {})",
                    origConfig_.meshConfig.xCount,
                    origConfig_.meshConfig.yCount));
    gcmd.responder()->respondInfo(
        std::format("Adapted mesh bounds: ({}, {}), ({}, {})",
                    pyStrDouble(adjustedMin[0]),
                    pyStrDouble(adjustedMin[1]),
                    pyStrDouble(adjustedMax[0]),
                    pyStrDouble(adjustedMax[1])));
    gcmd.responder()->respondInfo(
        std::format("Ratio: ({}, {})", pyStrDouble(ratio0),
                    pyStrDouble(ratio1)));

    int newXProbeCount = static_cast<int>(std::ceil(
        meshConfig_.xCount * ratio0));
    int newYProbeCount = static_cast<int>(std::ceil(
        meshConfig_.yCount * ratio1));

    // There is one case, where we may have to adjust the probe counts:
    // axis0 < 4 and axis1 > 6 (see _verify_algorithm).
    int minNumOfProbes = 3;
    if (std::max(newXProbeCount, newYProbeCount) > 6 &&
        std::min(newXProbeCount, newYProbeCount) < 4)
        minNumOfProbes = 4;

    newXProbeCount = std::max(minNumOfProbes, newXProbeCount);
    newYProbeCount = std::max(minNumOfProbes, newYProbeCount);

    gcmd.responder()->respondInfo(
        std::format("Adapted probe count: ({}, {})", newXProbeCount,
                    newYProbeCount));

    // If the adapted mesh size is too small, adjust it to something
    // useful.
    adjustedSize[0] = std::max(adjustedSize[0],
                               static_cast<double>(newXProbeCount));
    adjustedSize[1] = std::max(adjustedSize[1],
                               static_cast<double>(newYProbeCount));

    if (radius_) {
        const double adaptedRadius =
            std::sqrt(adjustedSize[0] * adjustedSize[0] +
                      adjustedSize[1] * adjustedSize[1]) /
            2.;
        const MeshPoint adaptedOrigin{
            adjustedMin[0] + adjustedSize[0] / 2.,
            adjustedMin[1] + adjustedSize[1] / 2.};
        const double toAdaptedOrigin =
            std::sqrt(adaptedOrigin[0] * adaptedOrigin[0] +
                      adaptedOrigin[1] * adaptedOrigin[1]);
        // If the adapted mesh size is smaller than the default/full
        // mesh, adjust the parameters. Otherwise, just do the full mesh.
        if (adaptedRadius + toAdaptedOrigin < *radius_) {
            radius_ = adaptedRadius;
            origin_ = adaptedOrigin;
            meshMin_ = {-*radius_, -*radius_};
            meshMax_ = {*radius_, *radius_};
            int newProbeCount =
                std::max(newXProbeCount, newYProbeCount);
            // Adaptive meshes require odd number of points
            newProbeCount += 1 - (newProbeCount % 2);
            meshConfig_.xCount = meshConfig_.yCount = newProbeCount;
        }
    } else {
        meshMin_ = adjustedMin;
        meshMax_ = adjustedMax;
        meshConfig_.xCount = newXProbeCount;
        meshConfig_.yCount = newYProbeCount;
    }
    profileName_ = std::nullopt;
    return true;
}

void BedMeshCalibrate::updateConfig(GcodeCommand& gcmd)
{
    // reset default configuration
    radius_ = origConfig_.radius;
    origin_ = origConfig_.origin;
    meshMin_ = origConfig_.meshMin;
    meshMax_ = origConfig_.meshMax;
    meshConfig_ = origConfig_.meshConfig;

    bool needCfgUpdate = false;
    if (radius_) {
        if (hasParam(gcmd, "MESH_RADIUS")) {
            radius_ = gcmd.getFloat("MESH_RADIUS");
            *radius_ = std::floor(*radius_ * 10.) / 10.;
            meshMin_ = {-*radius_, -*radius_};
            meshMax_ = {*radius_, *radius_};
            needCfgUpdate = true;
        }
        if (hasParam(gcmd, "MESH_ORIGIN")) {
            origin_ = parseGcmdCoord(gcmd, "MESH_ORIGIN");
            needCfgUpdate = true;
        }
        if (hasParam(gcmd, "ROUND_PROBE_COUNT")) {
            const int64_t cnt =
                gcmd.getInt("ROUND_PROBE_COUNT", 0, 3, std::nullopt);
            meshConfig_.xCount = meshConfig_.yCount =
                static_cast<int>(cnt);
            needCfgUpdate = true;
        }
    } else {
        if (hasParam(gcmd, "MESH_MIN")) {
            meshMin_ = parseGcmdCoord(gcmd, "MESH_MIN");
            needCfgUpdate = true;
        }
        if (hasParam(gcmd, "MESH_MAX")) {
            meshMax_ = parseGcmdCoord(gcmd, "MESH_MAX");
            needCfgUpdate = true;
        }
        if (hasParam(gcmd, "PROBE_COUNT")) {
            const auto [x, y] = parseGcmdPair(gcmd, "PROBE_COUNT", 3);
            meshConfig_.xCount = x;
            meshConfig_.yCount = y;
            needCfgUpdate = true;
        }
    }

    if (hasParam(gcmd, "MESH_PPS")) {
        const auto [xpps, ypps] = parseGcmdPair(gcmd, "MESH_PPS", 0);
        meshConfig_.meshXPPs = xpps;
        meshConfig_.meshYPPs = ypps;
        needCfgUpdate = true;
    }

    if (hasParam(gcmd, "ALGORITHM")) {
        meshConfig_.algo =
            lowerAscii(trimCopy(gcmd.get("ALGORITHM")));
        needCfgUpdate = true;
    }

    needCfgUpdate = setAdaptiveMesh(gcmd) || needCfgUpdate;
    const std::string probeMethod = gcmd.get("METHOD", "automatic");

    if (needCfgUpdate) {
        // Upstream _verify_algorithm(gcmd.error)
        verifyAlgorithm([](const std::string& msg) {
            throw CommandError(msg);
        });
    }
    try {
        probeMgr_->generatePoints(meshConfig_, meshMin_, meshMax_, radius_,
                                  origin_, probeMethod);
    } catch (const BedMeshError& e) {
        throw CommandError(e.what());
    }
    if (needCfgUpdate) {
        // Upstream logs "Updated Mesh Configuration:\n" + k: v lines
        std::string msg = "Updated Mesh Configuration:\n";
        msg += std::format("x_count :  {}\ny_count :  {}\n"
                           "mesh_x_pps :  {}\nmesh_y_pps :  {}\n"
                           "algo :  {}\ntension :  {}",
                           meshConfig_.xCount, meshConfig_.yCount,
                           meshConfig_.meshXPPs, meshConfig_.meshYPPs,
                           meshConfig_.algo, meshConfig_.tension);
        printer_->log(msg);
    }
}

StatusValue BedMeshCalibrate::dumpCalibration(GcodeCommand* gcmd)
{
    if (gcmd && !gcmd->params().empty())
        updateConfig(*gcmd);
    // cfg = dict(mesh_config) + mesh_min/mesh_max/origin/radius
    StatusMap cfg;
    cfg.items["x_count"] = statusInt(meshConfig_.xCount);
    cfg.items["y_count"] = statusInt(meshConfig_.yCount);
    cfg.items["mesh_x_pps"] = statusInt(meshConfig_.meshXPPs);
    cfg.items["mesh_y_pps"] = statusInt(meshConfig_.meshYPPs);
    cfg.items["algo"] = statusString(meshConfig_.algo);
    cfg.items["tension"] = statusDouble(meshConfig_.tension);
    cfg.items["mesh_min"] = pointToStatus(meshMin_);
    cfg.items["mesh_max"] = pointToStatus(meshMax_);
    cfg.items["origin"] =
        origin_ ? pointToStatus(*origin_) : statusNull();
    cfg.items["radius"] =
        radius_ ? statusDouble(*radius_) : statusNull();

    StatusMap out;
    out.items["points"] = pointsToStatus(probeMgr_->getBasePoints());
    out.items["config"] = statusObject(std::move(cfg));
    out.items["probe_path"] =
        pointsToStatus(probeMgr_->getStdPath());
    // rapid_path: list of (point, is_sample) tuples -> [[x,y],bool]
    StatusList rapid;
    for (const auto& [pt, isSample] : probeMgr_->iterRapidPath()) {
        StatusList entry;
        entry.items.push_back(pointToStatus(pt));
        entry.items.push_back(statusBool(isSample));
        rapid.items.push_back(statusArray(std::move(entry)));
    }
    out.items["rapid_path"] = statusArray(std::move(rapid));
    return statusObject(std::move(out));
}

void BedMeshCalibrate::dumpPoints(
    const std::vector<std::array<double, 3>>& probedPts,
    const std::vector<std::array<double, 3>>& correctedPts) const
{
    const auto& points = probeMgr_->getBasePoints();
    const size_t maxLen = std::max(
        {points.size(), probedPts.size(), correctedPts.size()});
    printer_->log(
        "bed_mesh: calibration point dump\nIndex | Generated Point"
        "       | Probed Point              | Corrected Point");
    // upstream "%.2f, %.2f, %.4f" for probed/corrected points
    auto fmtPt = [](const std::array<double, 3>& p) {
        return std::format("({:.2f}, {:.2f}, {:.4f})", p[0], p[1], p[2]);
    };
    for (size_t i = 0; i < maxLen; ++i) {
        std::string genPt, probedPt, corrPt;
        if (i < points.size())
            genPt = std::format("({:.2f}, {:.2f})", points[i][0],
                                points[i][1]);
        if (i < probedPts.size())
            probedPt = fmtPt(probedPts[i]);
        if (i < correctedPts.size())
            corrPt = fmtPt(correctedPts[i]);
        printer_->log(std::format("  {:<4}| {:<17}| {:<25}| {}", i, genPt,
                                  probedPt, corrPt));
    }
}

std::string BedMeshCalibrate::probeFinalize(
    const std::vector<ProbeResult>& positions)
{
    double zOffset = 0.;
    // positions -> [[round(bed_x,2), round(bed_y,2), bed_z], ...]
    std::vector<std::array<double, 3>> pts;
    pts.reserve(positions.size());
    for (const auto& p : positions)
        pts.push_back({pyRound(p.bedX, 2), pyRound(p.bedY, 2), p.bedZ});
    if (probeMgr_->getZeroRefMode() == ZrefMode::kProbe && !pts.empty()) {
        const auto refPos = pts.back();
        pts.pop_back();
        printer_->log(
            std::format("bed_mesh: z-offset replaced with probed z value at "
                        "position ({:.2f}, {:.2f}, {:.6f})",
                        refPos[0], refPos[1], refPos[2]));
        zOffset = refPos[2];
    }
    const auto& basePoints = probeMgr_->getBasePoints();

    const auto& substitutes = probeMgr_->getSubstitutes();
    std::vector<std::array<double, 3>> probedPts = pts;
    if (!substitutes.empty()) {
        // Replace substituted points with the original generated
        // point.  Its Z Value is the average probed Z of the
        // substituted points.
        std::vector<std::array<double, 3>> correctedPts;
        int idxOffset = 0;
        size_t startIdx = 0;
        for (const auto& [i, subPts] : substitutes) {
            std::array<double, 3> fpt{basePoints[static_cast<size_t>(i)][0],
                                      basePoints[static_cast<size_t>(i)][1],
                                      0.};
            // offset the index to account for additional samples
            // (upstream relies on Python slice clamping; clamp here too)
            const size_t idx =
                std::min(static_cast<size_t>(i + idxOffset), pts.size());
            // Add "normal" points
            correctedPts.insert(correctedPts.end(), pts.begin() + startIdx,
                                pts.begin() + idx);
            double avgZ = 0.;
            for (size_t k = 0; k < subPts.size() && idx + k < pts.size();
                 ++k)
                avgZ += pts[idx + k][2];
            avgZ /= static_cast<double>(subPts.size());
            idxOffset += static_cast<int>(subPts.size()) - 1;
            startIdx = std::min(idx + subPts.size(), pts.size());
            fpt[2] = avgZ;
            printer_->log(
                std::format(
                    "bed_mesh: Replacing value at faulty index {}"
                    " ({:.4f}, {:.4f}): avg value = {:.6f}, "
                    "avg w/ z_offset = {:.6f}",
                    i, fpt[0], fpt[1], avgZ, avgZ - zOffset));
            correctedPts.push_back(fpt);
        }
        correctedPts.insert(correctedPts.end(), pts.begin() + startIdx,
                            pts.end());
        pts = std::move(correctedPts);
    }

    // validate length of result
    if (basePoints.size() != pts.size()) {
        dumpPoints(probedPts, pts);
        throw CommandError(
            std::format("bed_mesh: invalid position list size, "
                        "generated count: {}, probed count: {}",
                        basePoints.size(), pts.size()));
    }

    std::vector<std::vector<double>> probedMatrix;
    std::vector<double> row;
    MeshPoint prevPos = basePoints[0];
    for (size_t k = 0; k < basePoints.size(); ++k) {
        const auto& pos = basePoints[k];
        const auto& result = pts[k];
        // upstream logs a deviation warning when |offset-pos| > .5mm
        if (!pyIsclose(pos[0], result[0], 1e-9, .5) ||
            !pyIsclose(pos[1], result[1], 1e-9, .5)) {
            printer_->log(
                std::format(
                    "bed_mesh: point deviation > .5mm: orig pt = "
                    "({:.2f}, {:.2f}), probed pt = ({:.2f}, {:.2f})",
                    pos[0], pos[1], result[0], result[1]));
        }
        const double zPos = result[2] - zOffset;
        if (!pyIsclose(pos[1], prevPos[1], 1e-9, .1)) {
            // y has changed, append row and start new
            probedMatrix.push_back(row);
            row.clear();
        }
        if (pos[0] > prevPos[0]) {
            // probed in the positive direction
            row.push_back(zPos);
        } else {
            // probed in the negative direction
            row.insert(row.begin(), zPos);
        }
        prevPos = pos;
    }
    // append last row
    probedMatrix.push_back(row);

    const int xCnt = meshConfig_.xCount;
    const int yCnt = meshConfig_.yCount;

    // make sure the y-axis is the correct length
    if (static_cast<int>(probedMatrix.size()) != yCnt)
        throw CommandError(
            std::format("bed_mesh: Invalid y-axis table length\n"
                        "Probed table length: {}",
                        probedMatrix.size()));

    if (radius_) {
        // round bed, extrapolate probed values to create a square mesh
        for (auto& r : probedMatrix) {
            const size_t rowSize = r.size();
            if (!(rowSize & 1)) {
                // an even number of points in a row shouldn't be possible
                throw CommandError(
                    "bed_mesh: incorrect number of points sampled on X\n"
                    "Probed Table:\n" +
                    [&] {
                        std::string s;
                        for (const auto& rr : probedMatrix) {
                            for (double v : rr)
                                s += std::format(" {}", v);
                            s += "\n";
                        }
                        return s;
                    }());
            }
            const int bufCnt = (xCnt - static_cast<int>(rowSize)) / 2;
            if (bufCnt == 0)
                continue;
            std::vector<double> leftBuffer(bufCnt, r.front());
            std::vector<double> rightBuffer(bufCnt, r.back());
            r.insert(r.begin(), leftBuffer.begin(), leftBuffer.end());
            r.insert(r.end(), rightBuffer.begin(), rightBuffer.end());
        }
    }

    //  make sure that the x-axis is the correct length
    for (const auto& r : probedMatrix) {
        if (static_cast<int>(r.size()) != xCnt)
            throw CommandError(
                std::format("bed_mesh: invalid x-axis table length\n"
                            "Probed table length: {}",
                            r.size()));
    }

    // params['min_x'] = min(base_points, key=x)[0] etc.
    MeshParams params;
    params.xCount = meshConfig_.xCount;
    params.yCount = meshConfig_.yCount;
    params.meshXPPs = meshConfig_.meshXPPs;
    params.meshYPPs = meshConfig_.meshYPPs;
    params.algo = meshConfig_.algo;
    params.tension = meshConfig_.tension;
    params.minX = params.maxX = basePoints[0][0];
    params.minY = params.maxY = basePoints[0][1];
    for (const auto& p : basePoints) {
        params.minX = std::min(params.minX, p[0]);
        params.maxX = std::max(params.maxX, p[0]);
        params.minY = std::min(params.minY, p[1]);
        params.maxY = std::max(params.maxY, p[1]);
    }

    auto zMesh = std::make_unique<ZMesh>(
        params, profileName_.value_or(""));
    try {
        zMesh->buildMesh(probedMatrix);
    } catch (const BedMeshError& e) {
        throw CommandError(e.what());
    }
    if (probeMgr_->getZeroRefMode() == ZrefMode::kInMesh) {
        // The reference can be anywhere in the mesh, therefore
        // it is necessary to set the reference after the initial mesh
        // is generated to lookup the correct z value.
        if (const auto& zrp = probeMgr_->getZeroRefPos())
            zMesh->setZeroReference((*zrp)[0], (*zrp)[1]);
    }
    bedmesh_->setMesh(std::move(zMesh));
    gcode_->respondInfo("Mesh Bed Leveling Complete");
    if (profileName_)
        bedmesh_->profileManager().saveProfile(*profileName_);
    return "";
}

void BedMeshCalibrate::cmdBedMeshCalibrate(GcodeCommand& gcmd)
{
    profileName_ = gcmd.get("PROFILE", "default");
    if (trimCopy(*profileName_).empty())
        throw CommandError(
            "Value for parameter 'PROFILE' must be specified");
    bedmesh_->setMesh(nullptr);
    try {
        updateConfig(gcmd);
    } catch (const BedMeshError& e) {
        throw CommandError(e.what());
    }
    auto durable = durableGcmd(*gcode_, gcmd);
    schedule(runGuarded(runCalibration(durable), *printer_, *gcode_,
                        "BED_MESH_CALIBRATE"));
}

Task<void> BedMeshCalibrate::runCalibration(
    std::shared_ptr<GcodeCommand> gcmd)
{
    co_await probeMgr_->startProbe(gcmd);
    co_return;
}

// ---------------------------------------------------------------------------
// ProfileManager
// ---------------------------------------------------------------------------

namespace {

/// PROFILE_OPTIONS order/types from upstream.
const std::vector<std::pair<const char*, char>>& profileOptionKinds()
{
    // 'f' = float, 'i' = int, 's' = str — upstream dict order.
    static const std::vector<std::pair<const char*, char>> kinds = {
        {"min_x", 'f'}, {"max_x", 'f'}, {"min_y", 'f'}, {"max_y", 'f'},
        {"x_count", 'i'}, {"y_count", 'i'},
        {"mesh_x_pps", 'i'}, {"mesh_y_pps", 'i'},
        {"algo", 's'},     {"tension", 'f'},
    };
    return kinds;
}

/// Format a mesh param value the way upstream configfile.set +
/// autosave write would (Python str()).
std::string profileValueString(const std::string& key, const MeshParams& p)
{
    if (key == "min_x") return pyStrDouble(p.minX);
    if (key == "max_x") return pyStrDouble(p.maxX);
    if (key == "min_y") return pyStrDouble(p.minY);
    if (key == "max_y") return pyStrDouble(p.maxY);
    if (key == "x_count") return std::to_string(p.xCount);
    if (key == "y_count") return std::to_string(p.yCount);
    if (key == "mesh_x_pps") return std::to_string(p.meshXPPs);
    if (key == "mesh_y_pps") return std::to_string(p.meshYPPs);
    if (key == "algo") return p.algo;
    if (key == "tension") return pyStrDouble(p.tension);
    return {};
}

MeshParams meshParamsFromConfig(ConfigWrapper& section)
{
    MeshParams p;
    p.minX = section.getFloat("min_x");
    p.maxX = section.getFloat("max_x");
    p.minY = section.getFloat("min_y");
    p.maxY = section.getFloat("max_y");
    p.xCount = static_cast<int>(section.getInt("x_count"));
    p.yCount = static_cast<int>(section.getInt("y_count"));
    p.meshXPPs = static_cast<int>(section.getInt("mesh_x_pps"));
    p.meshYPPs = static_cast<int>(section.getInt("mesh_y_pps"));
    p.algo = section.get("algo");
    p.tension = section.getFloat("tension");
    return p;
}

} // namespace

ProfileManager::ProfileManager(ConfigWrapper& config, BedMesh* bedmesh)
    : printer_(config.getPrinter()), bedmesh_(bedmesh),
      name_(config.getName())
{
    gcode_ = lookupGcode(*printer_);
    if (!gcode_)
        throw ConfigError("gcode object not available");
    // Fetch stored profiles from Config
    for (auto& profile : config.getPrefixSections(name_)) {
        if (profile.getName() == name_)
            continue;
        const std::string& sname = profile.getName();
        const std::string pname =
            sname.size() > name_.size() + 1
                ? sname.substr(name_.size() + 1)
                : sname.substr(name_.size());
        const int64_t version =
            profile.getIntOr("version", 0).value_or(0);
        if (version != 1) {
            printer_->log(
                std::format("bed_mesh: Profile [{}] not compatible with "
                            "this version\nof bed_mesh.  Profile Version: "
                            "{} Current Version: 1 ",
                            pname, version));
            incompatibleProfiles_.push_back(pname);
            continue;
        }
        BedMeshProfile prof;
        const auto lists = profile.getLists("points", {",", "\n"});
        for (const auto& row : lists) {
            std::vector<double> zrow;
            for (const auto& cell : row) {
                try {
                    zrow.push_back(ConfigFile::parseFloat(cell));
                } catch (...) {
                    throw ConfigError(
                        "Unable to parse option 'points' in section '" +
                        sname + "'");
                }
            }
            prof.points.push_back(std::move(zrow));
        }
        prof.meshParams = meshParamsFromConfig(profile);
        profiles_[pname] = std::move(prof);
    }
    gcode_->registerCommand(
        "BED_MESH_PROFILE",
        [this](GcodeCommand& g) { cmdBedMeshProfile(g); }, false,
        "Bed Mesh Persistent Storage management");
}

StatusValue ProfileManager::profilesStatus() const
{
    StatusMap out;
    for (const auto& [name, prof] : profiles_) {
        StatusMap entry;
        // points: matrix of floats
        StatusList rows;
        for (const auto& row : prof.points) {
            StatusList r;
            for (double z : row)
                r.items.push_back(statusDouble(z));
            rows.items.push_back(statusArray(std::move(r)));
        }
        entry.items["points"] = statusArray(std::move(rows));
        entry.items["mesh_params"] =
            meshParamsToStatus(prof.meshParams);
        out.items[name] = statusObject(std::move(entry));
    }
    return statusObject(std::move(out));
}

void ProfileManager::saveProfile(const std::string& profName)
{
    ZMesh* zMesh = bedmesh_->getMesh();
    if (!zMesh) {
        gcode_->respondInfo(
            std::format("Unable to save to profile [{}], the bed has not "
                        "been probed",
                        profName));
        return;
    }
    // get_probed_matrix — rounded copy ([[]] when absent).
    std::vector<std::vector<double>> probedRows;
    if (const auto& pm = zMesh->probedMatrix()) {
        for (const auto& row : *pm) {
            std::vector<double> r;
            for (double z : row)
                r.push_back(pyRound(z, 6));
            probedRows.push_back(std::move(r));
        }
    }
    if (probedRows.empty())
        probedRows.push_back({});
    const MeshParams& meshParams = zMesh->meshParams();
    auto configObj = printer_->lookupObject("configfile", nullptr);
    auto* configfile = dynamic_cast<PrinterConfig*>(configObj.get());
    const std::string cfgName = name_ + " " + profName;
    // set params
    std::string zValues;
    for (const auto& line : probedRows) {
        zValues += "\n  ";
        for (double p : line)
            zValues += std::format("{:.6f}, ", p);
        if (zValues.size() >= 2)
            zValues = zValues.substr(0, zValues.size() - 2);
    }
    if (configfile) {
        configfile->autosave().set(cfgName, "version", "1");
        configfile->autosave().set(cfgName, "points", zValues);
        for (const auto& [key, kind] : profileOptionKinds())
            configfile->autosave().set(
                cfgName, key, profileValueString(key, meshParams));
    }
    // save copy in local storage
    BedMeshProfile prof;
    prof.points = probedRows;
    prof.meshParams = meshParams;
    profiles_[profName] = std::move(prof);
    bedmesh_->updateStatus();
    gcode_->respondInfo(
        std::format("Bed Mesh state has been saved to profile [{}]\n"
                    "for the current session.  The SAVE_CONFIG command "
                    "will\nupdate the printer config file and restart the "
                    "printer.",
                    profName));
}

void ProfileManager::loadProfile(const std::string& profName)
{
    auto it = profiles_.find(profName);
    if (it == profiles_.end())
        throw CommandError(
            std::format("bed_mesh: Unknown profile [{}]", profName));
    const BedMeshProfile& profile = it->second;
    auto zMesh = std::make_unique<ZMesh>(profile.meshParams, profName);
    try {
        zMesh->buildMesh(profile.points);
    } catch (const BedMeshError& e) {
        throw CommandError(e.what());
    }
    bedmesh_->setMesh(std::move(zMesh));
}

void ProfileManager::removeProfile(const std::string& profName)
{
    if (profiles_.count(profName)) {
        auto configObj = printer_->lookupObject("configfile", nullptr);
        if (auto* configfile = dynamic_cast<PrinterConfig*>(
                configObj.get()))
            configfile->autosave().removeSection(name_ + " " + profName);
        profiles_.erase(profName);
        bedmesh_->updateStatus();
        gcode_->respondInfo(
            std::format("Profile [{}] removed from storage for this "
                        "session.\nThe SAVE_CONFIG command will update "
                        "the printer\nconfiguration and restart the "
                        "printer",
                        profName));
    } else {
        gcode_->respondInfo(
            std::format("No profile named [{}] to remove", profName));
    }
}

void ProfileManager::checkIncompatibleProfiles()
{
    if (incompatibleProfiles_.empty())
        return;
    auto configObj = printer_->lookupObject("configfile", nullptr);
    if (auto* configfile = dynamic_cast<PrinterConfig*>(configObj.get())) {
        for (const auto& profile : incompatibleProfiles_)
            configfile->autosave().removeSection(name_ + " " + profile);
    }
    std::string joined;
    for (size_t i = 0; i < incompatibleProfiles_.size(); ++i) {
        if (i)
            joined += '\n';
        joined += incompatibleProfiles_[i];
    }
    gcode_->respondInfo(
        "The following incompatible profiles have been detected\n"
        "and are scheduled for removal:\n" +
        joined +
        "\nThe SAVE_CONFIG command will update the printer config\n"
        "file and restart the printer");
}

void ProfileManager::cmdBedMeshProfile(GcodeCommand& gcmd)
{
    // Upstream options dict order: LOAD, SAVE, REMOVE
    static const char* keys[] = {"LOAD", "SAVE", "REMOVE"};
    for (const char* key : keys) {
        const auto nameParam = optStrParam(gcmd, key);
        if (!nameParam)
            continue;
        if (trimCopy(*nameParam).empty())
            throw CommandError(std::format(
                "Value for parameter '{}' must be specified", key));
        if (*nameParam == "default" && std::string(key) == "SAVE") {
            gcmd.responder()->respondInfo(
                "Profile 'default' is reserved, please choose"
                " another profile name.");
        } else if (std::string(key) == "LOAD") {
            loadProfile(*nameParam);
        } else if (std::string(key) == "SAVE") {
            saveProfile(*nameParam);
        } else {
            removeProfile(*nameParam);
        }
        return;
    }
    gcmd.responder()->respondInfo(
        std::format("Invalid syntax '{}'", gcmd.commandLine()));
}

// ---------------------------------------------------------------------------
// BedMesh
// ---------------------------------------------------------------------------

BedMesh::BedMesh(ConfigWrapper& config)
    : PrinterObject(config.getPrinter()),
      splitter_(config.getFloatOr("split_delta_z", .025, .01)
                    .value_or(.025),
                config.getFloatOr("move_check_distance", 5., 3.)
                    .value_or(5.))
{
    printer_ = config.getPrinter();
    gcode_ = lookupGcode(*printer_);
    if (!gcode_)
        throw ConfigError("gcode object not available");

    printer_->registerEventHandler(
        "klippy:connect",
        [this](const EventArgs&) {
            handleConnect();
            return statusNull();
        });

    horizontalMoveZ_ =
        config.getFloatOr("horizontal_move_z", 5.).value_or(5.);
    transformedGeometryTolerance_ = config
        .getFloatOr("transformed_geometry_tolerance", 1e-4,
                    std::nullopt, std::nullopt, 0.)
        .value_or(1e-4);
    fadeStart_ = config.getFloatOr("fade_start", 1.).value_or(1.);
    fadeEnd_ = config.getFloatOr("fade_end", 0.).value_or(0.);
    fadeDist_ = fadeEnd_ - fadeStart_;
    if (fadeDist_ <= 0.) {
        fadeStart_ = fadeEnd_ = kFadeDisable;
    }
    logFadeComplete_ = false;
    if (auto ft = config.getFloatOr("fade_target", std::nullopt))
        baseFadeTarget_ = *ft;
    fadeTarget_ = 0.;
    toolOffset_ = 0.;

    // Upstream: self.bmc = BedMeshCalibrate(config, self)
    bmc_ = std::make_unique<BedMeshCalibrate>(config, this);
    // Upstream: self.pmgr = ProfileManager(config, self)
    pmgr_ = std::make_unique<ProfileManager>(config, this);

    // register gcodes
    gcode_->registerCommand(
        "BED_MESH_OUTPUT",
        [this](GcodeCommand& g) { cmdBedMeshOutput(g); }, false,
        "Retrieve interpolated grid of probed z-points");
    gcode_->registerCommand(
        "BED_MESH_MAP", [this](GcodeCommand& g) { cmdBedMeshMap(g); },
        false, "Serialize mesh and output to terminal");
    gcode_->registerCommand(
        "BED_MESH_CLEAR", [this](GcodeCommand& g) { cmdBedMeshClear(g); },
        false, "Clear the Mesh so no z-adjustment is made");
    gcode_->registerCommand(
        "BED_MESH_OFFSET",
        [this](GcodeCommand& g) { cmdBedMeshOffset(g); }, false,
        "Add X/Y offsets to the mesh lookup");
    // Upstream registers a webhooks endpoint "bed_mesh/dump_mesh".
    {
        auto webhooksObj = printer_->lookupObject("webhooks");
        auto* wh = dynamic_cast<Webhooks*>(webhooksObj.get());
        if (!wh)
            throw ConfigError(
                "bed_mesh requires a 'webhooks' printer object");
        wh->registerEndpoint(
            "bed_mesh/dump_mesh",
            [this](WebRequest& req) { handleDumpRequest(req); });
    }

    // Register transform
    auto gcmObj = printer_->loadObject(config, "gcode_move");
    gcodeMove_ = dynamic_cast<GCodeMove*>(gcmObj.get());
    if (!gcodeMove_)
        throw ConfigError("bed_mesh requires a 'gcode_move' object");
    gcodeMove_->setMoveTransform(this);

    // initialize status dict
    updateStatus();
}

void BedMesh::handleConnect()
{
    toolhead_ = lookupToolHead(*printer_);
    if (bmc_)
        bmc_->printGeneratedPoints(
            [this](const std::string& s) { printer_->log(s); },
            /*truncate=*/true);
}

void BedMesh::setMesh(std::unique_ptr<ZMesh> mesh)
{
    if (mesh && fadeEnd_ != kFadeDisable) {
        logFadeComplete_ = true;
        if (!baseFadeTarget_) {
            fadeTarget_ = mesh->getZAverage();
        } else {
            fadeTarget_ = *baseFadeTarget_;
            const auto [minZ, maxZ] = mesh->getZRange();
            if (!(minZ <= fadeTarget_ && fadeTarget_ <= maxZ) &&
                fadeTarget_ != 0.) {
                // fade target is non-zero, out of mesh range
                const double errTarget = fadeTarget_;
                zMesh_ = nullptr;
                fadeTarget_ = 0.;
                throw CommandError(
                    std::format("bed_mesh: ERROR, fade_target lies outside "
                                "of mesh z range\nmin: {:.4f}, max: "
                                "{:.4f}, fade_target: {:.4f}",
                                minZ, maxZ, errTarget));
            }
        }
        const auto [minZ, maxZ] = mesh->getZRange();
        if (fadeDist_ <= std::max(std::fabs(minZ), std::fabs(maxZ))) {
            zMesh_ = nullptr;
            fadeTarget_ = 0.;
            throw CommandError(
                std::format("bed_mesh:  Mesh extends outside of the fade "
                            "range, please see the fade_start and "
                            "fade_end options inexample-extras.cfg. fade "
                            "distance: {:.2f} mesh min: {:.4f}mesh max: "
                            "{:.4f}",
                            fadeDist_, minZ, maxZ));
        }
    } else {
        fadeTarget_ = 0.;
    }
    toolOffset_ = 0.;
    zMesh_ = std::move(mesh);
    splitter_.initialize(zMesh_.get(), fadeTarget_);
    // cache the current position before a transform takes place
    if (gcodeMove_)
        gcodeMove_->resetLastPosition();
    updateStatus();
}

bool BedMesh::nativeStartContinuous(const ToolHead& toolhead,
                                      const Coord& logicalStart,
                                      double factor) const
{
    if (!zMesh_ || logicalStart.size() < 4)
        return false;
    std::array<double, 4> expected{};
    for (size_t i = 0; i < 4; ++i)
        expected[i] = logicalStart[i];
    const double meshZ = zMesh_->calcZ(expected[0], expected[1]);
    expected[2] += factor * (meshZ - fadeTarget_) + fadeTarget_;

    const Coord physical = toolhead.getPosition();
    if (physical.size() < 4)
        return false;
    for (size_t i = 0; i < 4; ++i) {
        if (std::abs(expected[i] - physical[i]) > 1e-8)
            return false;
    }
    return true;
}

bool BedMesh::canMoveArc(const Coord& startPos, const Coord& endPos,
                         motion::MotionArcPlane plane) const
{
    ToolHead* th = toolhead_ ? toolhead_ : lookupToolHead(*printer_);
    if (!zMesh_ || plane != motion::MotionArcPlane::XY || !th)
        return false;
    auto* backend = th->motionBackend();
    if (!backend || !backend->supportsNativeNurbs())
        return false;
    const double z0 = startPos.size() > 2 ? startPos[2] : 0.;
    const double z1 = endPos.size() > 2 ? endPos[2] : 0.;
    // Upstream bed-mesh segmentation evaluates the fade factor per linear
    // submove. A single continuous curve can represent that semantics only
    // while the factor is constant over the helical Z travel; varying fade
    // correctly remains on the compatibility rasterization path.
    if (std::abs(getZFactor(z0) - getZFactor(z1)) > 1e-12)
        return false;
    return nativeStartContinuous(*th, startPos, getZFactor(z0));
}

void BedMesh::moveArc(const Coord& startPos, const Coord& endPos,
                      const Coord& center, motion::MotionArcPlane plane,
                      bool clockwise, double speed)
{
    if (!canMoveArc(startPos, endPos, plane))
        throw CommandError(
            "bed_mesh: native transformed arcs are unavailable for this move");
    const double z1 = endPos.size() > 2 ? endPos[2] : 0.;
    const double factor = getZFactor(z1);
    auto curve = compileTransformedArc(startPos, endPos, center, plane,
                                       clockwise, factor);
    if (!curve)
        throw CommandError(
            "bed_mesh: unable to certify transformed arc geometry");
    ToolHead* th = toolhead_ ? toolhead_ : lookupToolHead(*printer_);
    if (!th)
        throw CommandError("bed_mesh: toolhead object not available");
    th->moveNurbs(*curve, speed);
    lastPosition_ = endPos;
}

std::optional<motion::MotionNurbsCurveData>
BedMesh::compileTransformedLine(const Coord& prevPos, const Coord& nextPos,
                                double factor) const
{
    if (!zMesh_ || prevPos.size() < 4 || nextPos.size() < 4)
        return std::nullopt;

    std::array<double, 4> a{}, b{};
    for (size_t i = 0; i < 4; ++i) {
        a[i] = prevPos[i];
        b[i] = nextPos[i];
    }

    auto logicalAt = [&](double lambda) {
        std::array<double, 4> p{};
        for (size_t i = 0; i < 4; ++i)
            p[i] = a[i] + lambda * (b[i] - a[i]);
        return p;
    };
    auto physicalAt = [&](double lambda) {
        auto p = logicalAt(lambda);
        const double meshZ = zMesh_->calcZ(p[0], p[1]);
        p[2] += factor * (meshZ - fadeTarget_) + fadeTarget_;
        return p;
    };

    // Cell-boundary crossings in the machine coordinate frame. calc_z adds
    // meshOffsets before lookup, so the machine-frame line coordinate is
    // gridCoordinate - offset.
    std::vector<double> br{0., 1.};
    const double dx = b[0] - a[0];
    const double dy = b[1] - a[1];
    const auto addCrossings = [&](double start, double delta, int count,
                                  bool xAxis) {
        if (std::abs(delta) <= 1e-13)
            return;
        for (int i = 0; i < count; ++i) {
            const double grid = xAxis ? zMesh_->xGridCoordinate(i)
                                      : zMesh_->yGridCoordinate(i);
            const double machineGrid =
                grid - zMesh_->meshOffsets()[xAxis ? 0 : 1];
            const double lambda = (machineGrid - start) / delta;
            if (lambda > 1e-11 && lambda < 1. - 1e-11)
                br.push_back(lambda);
        }
    };
    addCrossings(a[0], dx, zMesh_->meshXCount(), true);
    addCrossings(a[1], dy, zMesh_->meshYCount(), false);
    std::sort(br.begin(), br.end());
    std::vector<double> knots1d;
    for (double v : br) {
        if (knots1d.empty() || v - knots1d.back() > 1e-10)
            knots1d.push_back(v);
    }
    if (knots1d.size() < 2 || knots1d.front() != 0. || knots1d.back() != 1.)
        return std::nullopt;

    motion::MotionNurbsCurveData out;
    out.degree = 2;
    out.certifiedDeviationMm = 0.;
    out.controlPoints.reserve(2 * (knots1d.size() - 1) + 1);
    out.weights.reserve(out.controlPoints.capacity());

    for (size_t span = 0; span + 1 < knots1d.size(); ++span) {
        const double l0 = knots1d[span];
        const double l1 = knots1d[span + 1];
        const double lm = 0.5 * (l0 + l1);
        const auto p0 = physicalAt(l0);
        const auto pm = physicalAt(lm);
        const auto p1 = physicalAt(l1);
        std::array<double, 4> pc{};
        for (size_t axis = 0; axis < 4; ++axis) {
            // Quadratic Bézier interpolation of an exactly quadratic
            // coordinate: B(1/2)=P0/4+P1control/2+P2/4.
            pc[axis] = 2. * pm[axis] - 0.5 * (p0[axis] + p1[axis]);
        }
        if (span == 0) {
            out.controlPoints.push_back(p0);
            out.weights.push_back(1.);
        }
        out.controlPoints.push_back(pc);
        out.weights.push_back(1.);
        out.controlPoints.push_back(p1);
        out.weights.push_back(1.);
    }

    out.knots = {0., 0., 0.};
    for (size_t i = 1; i + 1 < knots1d.size(); ++i) {
        out.knots.push_back(knots1d[i]);
        out.knots.push_back(knots1d[i]);
    }
    out.knots.insert(out.knots.end(), {1., 1., 1.});
    if (out.knots.size() != out.controlPoints.size() + out.degree + 1)
        return std::nullopt;
    return out;
}

std::optional<motion::MotionNurbsCurveData>
BedMesh::compileTransformedArc(const Coord& prevPos, const Coord& nextPos,
                               const Coord& centerPos,
                               motion::MotionArcPlane plane, bool clockwise,
                               double factor) const
{
    if (!zMesh_ || plane != motion::MotionArcPlane::XY ||
        prevPos.size() < 4 || nextPos.size() < 4 || centerPos.size() < 2)
        return std::nullopt;

    constexpr double pi = 3.14159265358979323846;
    constexpr double twoPi = 2. * pi;
    std::array<double, 4> a{}, b{};
    for (size_t i = 0; i < 4; ++i) {
        a[i] = prevPos[i];
        b[i] = nextPos[i];
    }
    const double cx = centerPos[0];
    const double cy = centerPos[1];
    const double sx = a[0] - cx;
    const double sy = a[1] - cy;
    const double ex = b[0] - cx;
    const double ey = b[1] - cy;
    const double radius = std::hypot(sx, sy);
    const double endRadius = std::hypot(ex, ey);
    if (!(radius > 1e-12) || std::abs(endRadius - radius) > 1e-6)
        return std::nullopt;

    const double startAngle = std::atan2(sy, sx);
    double sweep = std::atan2(sx * ey - sy * ex,
                              sx * ex + sy * ey);
    if (sweep < 0.)
        sweep += twoPi;
    if (clockwise)
        sweep -= twoPi;
    if (sweep == 0. && a[0] == b[0] && a[1] == b[1])
        sweep = clockwise ? -twoPi : twoPi;
    if (std::abs(sweep) <= 1e-12)
        return std::nullopt;

    struct State {
        std::array<double, 4> pos{};
        std::array<double, 4> deriv{}; // d/d normalized angular progress sigma
    };
    const auto exactState = [&](double sigma, int derivativeSide) {
        State st;
        const double theta = startAngle + sweep * sigma;
        const double ct = std::cos(theta);
        const double snt = std::sin(theta);
        st.pos[0] = cx + radius * ct;
        st.pos[1] = cy + radius * snt;
        st.pos[2] = a[2] + sigma * (b[2] - a[2]);
        st.pos[3] = a[3] + sigma * (b[3] - a[3]);

        st.deriv[0] = -radius * snt * sweep;
        st.deriv[1] = radius * ct * sweep;
        st.deriv[2] = b[2] - a[2];
        st.deriv[3] = b[3] - a[3];

        double gx = 0., gy = 0., meshZ = 0.;
        if (derivativeSide != 0) {
            // At a mesh-cell boundary use the one-sided cell interior. The
            // nudge is only for selecting/evaluating the bilinear cell; the
            // exact circular derivatives remain those at sigma itself.
            const double eps = 1e-8 * derivativeSide;
            const double thetaN = theta + sweep * eps;
            const auto zg = zMesh_->calcZAndGradient(
                cx + radius * std::cos(thetaN),
                cy + radius * std::sin(thetaN));
            meshZ = zMesh_->calcZ(st.pos[0], st.pos[1]);
            gx = zg[1];
            gy = zg[2];
        } else {
            const auto zg =
                zMesh_->calcZAndGradient(st.pos[0], st.pos[1]);
            meshZ = zg[0];
            gx = zg[1];
            gy = zg[2];
        }
        st.pos[2] += factor * (meshZ - fadeTarget_) + fadeTarget_;
        st.deriv[2] += factor * (gx * st.deriv[0] + gy * st.deriv[1]);
        return st;
    };

    // Uniform angular seed spans keep the base circle approximation far
    // below the certificate target before adaptive mesh refinement.
    std::vector<double> br{0., 1.};
    const int uniformSpans = std::max(
        1, static_cast<int>(std::ceil(std::abs(sweep) / (pi / 12.))));
    for (int i = 1; i < uniformSpans; ++i)
        br.push_back(static_cast<double>(i) / uniformSpans);

    const auto sigmaForTheta = [&](double theta) -> std::optional<double> {
        const double raw = theta - startAngle;
        double delta = std::fmod(raw, twoPi);
        if (sweep > 0.) {
            if (delta < 0.)
                delta += twoPi;
        } else {
            if (delta > 0.)
                delta -= twoPi;
        }
        const double sigma = delta / sweep;
        if (sigma > 1e-10 && sigma < 1. - 1e-10)
            return sigma;
        return std::nullopt;
    };
    const auto addCircleGridCrossings = [&](bool vertical, double machineGrid) {
        std::vector<double> solutions;
        if (vertical) {
            const double q = (machineGrid - cx) / radius;
            if (q < -1. - 1e-12 || q > 1. + 1e-12)
                return;
            const double alpha = std::acos(std::clamp(q, -1., 1.));
            solutions = {alpha, -alpha};
        } else {
            const double q = (machineGrid - cy) / radius;
            if (q < -1. - 1e-12 || q > 1. + 1e-12)
                return;
            const double alpha = std::asin(std::clamp(q, -1., 1.));
            solutions = {alpha, pi - alpha};
        }
        for (const double base : solutions) {
            for (int k = -1; k <= 1; ++k) {
                if (const auto sigma = sigmaForTheta(base + k * twoPi))
                    br.push_back(*sigma);
            }
        }
    };
    for (int i = 0; i < zMesh_->meshXCount(); ++i)
        addCircleGridCrossings(
            true, zMesh_->xGridCoordinate(i) - zMesh_->meshOffsets()[0]);
    for (int i = 0; i < zMesh_->meshYCount(); ++i)
        addCircleGridCrossings(
            false, zMesh_->yGridCoordinate(i) - zMesh_->meshOffsets()[1]);

    std::sort(br.begin(), br.end());
    std::vector<double> seed;
    for (double v : br) {
        if (seed.empty() || v - seed.back() > 1e-9)
            seed.push_back(v);
    }
    if (seed.size() < 2 || seed.front() != 0. || seed.back() != 1.)
        return std::nullopt;

    struct Span {
        double a = 0., b = 0.;
        std::array<std::array<double, 4>, 4> cp{};
    };
    const auto makeSpan = [&](double sa, double sb) {
        Span span;
        span.a = sa;
        span.b = sb;
        const double h = sb - sa;
        const State s0 = exactState(sa, +1);
        const State s1 = exactState(sb, -1);
        for (size_t axis = 0; axis < 4; ++axis) {
            span.cp[0][axis] = s0.pos[axis];
            span.cp[3][axis] = s1.pos[axis];
            span.cp[1][axis] = s0.pos[axis] + h * s0.deriv[axis] / 3.;
            span.cp[2][axis] = s1.pos[axis] - h * s1.deriv[axis] / 3.;
        }
        return span;
    };
    const auto evalSpan = [](const Span& span, double u) {
        const double v = 1. - u;
        std::array<double, 4> p{};
        for (size_t axis = 0; axis < 4; ++axis)
            p[axis] = v * v * v * span.cp[0][axis] +
                      3. * v * v * u * span.cp[1][axis] +
                      3. * v * u * u * span.cp[2][axis] +
                      u * u * u * span.cp[3][axis];
        return p;
    };
    struct MeshTrigCoefficients {
        double harmonic1Cos = 0.; ///< coefficient of cos(theta)
        double harmonic1Sin = 0.; ///< coefficient of sin(theta)
        double harmonic2SinCos = 0.; ///< coefficient of sin(theta)cos(theta)
    };

    /// Exact trigonometric coefficients of the bilinear mesh height along
    /// the circular XY projection inside one arrangement region. With
    /// tx=qx+px*cos(theta), ty=qy+py*sin(theta) and
    /// z=z00+ax*tx+ay*ty+axy*tx*ty, substitution gives
    /// z=const+A*cos+B*sin+C*sin*cos. Outside the mesh the clamped
    /// coordinate is constant (p=0), so the same formula covers the
    /// exterior regions exactly within each region.
    const auto meshTrigCoefficientsAt = [&](double midX, double midY) {
        MeshTrigCoefficients out;
        const auto& matrixOpt = zMesh_->meshMatrix();
        if (!matrixOpt || zMesh_->meshXCount() < 2 ||
            zMesh_->meshYCount() < 2)
            return out;
        const auto& tbl = *matrixOpt;
        const auto axisTrig = [&](bool xAxis, double machineCenter,
                                  double machineMid) {
            struct AxisTrig {
                double q = 0.;
                double p = 0.;
                int idx = 0;
            } r;
            const int count =
                xAxis ? zMesh_->meshXCount() : zMesh_->meshYCount();
            const double grid0 = xAxis ? zMesh_->xGridCoordinate(0)
                                       : zMesh_->yGridCoordinate(0);
            const double grid1 = xAxis ? zMesh_->xGridCoordinate(1)
                                       : zMesh_->yGridCoordinate(1);
            const double spacing = grid1 - grid0;
            if (!(spacing > 0.))
                return r;
            const double gridLast =
                (xAxis ? zMesh_->xGridCoordinate(count - 1)
                       : zMesh_->yGridCoordinate(count - 1));
            const double offset = zMesh_->meshOffsets()[xAxis ? 0 : 1];
            const double midGrid = machineMid + offset;
            if (midGrid < grid0) {
                r.idx = 0;
                r.q = 0.;
                r.p = 0.;
                return r;
            }
            if (midGrid > gridLast) {
                r.idx = count - 2;
                r.q = 1.;
                r.p = 0.;
                return r;
            }
            int idx = static_cast<int>(
                std::floor((midGrid - grid0) / spacing));
            idx = static_cast<int>(pyConstrain(idx, 0, count - 2));
            const double cellOrigin =
                (xAxis ? zMesh_->xGridCoordinate(idx)
                       : zMesh_->yGridCoordinate(idx));
            r.idx = idx;
            r.q = (machineCenter + offset - cellOrigin) / spacing;
            r.p = radius / spacing;
            return r;
        };
        const auto xt = axisTrig(true, cx, midX);
        const auto yt = axisTrig(false, cy, midY);
        const double z00 = tbl[static_cast<size_t>(yt.idx)]
                              [static_cast<size_t>(xt.idx)];
        const double z10 = tbl[static_cast<size_t>(yt.idx)]
                              [static_cast<size_t>(xt.idx + 1)];
        const double z01 = tbl[static_cast<size_t>(yt.idx + 1)]
                              [static_cast<size_t>(xt.idx)];
        const double z11 = tbl[static_cast<size_t>(yt.idx + 1)]
                              [static_cast<size_t>(xt.idx + 1)];
        const double ax = z10 - z00;
        const double ay = z01 - z00;
        const double axy = z11 - z10 - z01 + z00;
        out.harmonic1Cos = xt.p * (ax + axy * yt.q);
        out.harmonic1Sin = yt.p * (ay + axy * xt.q);
        out.harmonic2SinCos = axy * xt.p * yt.p;
        return out;
    };

    /// Rigorous cubic-Hermite certificate. Inside one mesh-arrangement
    /// region every coordinate is smooth in normalized angular progress
    /// sigma: x/y are first-order trigonometric, logical Z/E are linear
    /// (zero interpolation error), and mesh Z is the trigonometric
    /// polynomial above. For scalar cubic Hermite interpolation,
    /// |f-H| <= max|f''''| h^4/384. The mesh component has
    /// z''''=sweep^4*(A cos+B sin+16C sin cos); a conservative amplitude
    /// is |A|+|B|+8|C| because |sin cos|<=1/2. Component-wise x/y bounds
    /// are combined as a Euclidean upper bound. The remainder formula
    /// covers every sigma, so no sampling-gap closure is needed.
    const auto certifySpan = [&](const Span& span) {
        const double h = span.b - span.a;
        const double midSigma = 0.5 * (span.a + span.b);
        const auto mid = exactState(midSigma, 0).pos;
        const auto mesh = meshTrigCoefficientsAt(mid[0], mid[1]);
        const double meshAmp =
            std::abs(mesh.harmonic1Cos) + std::abs(mesh.harmonic1Sin) +
            8. * std::abs(mesh.harmonic2SinCos);
        const double scale =
            std::pow(std::abs(sweep) * h, 4.) / 384.;
        const double xyBound = scale * radius;
        const double zBound = scale * std::abs(factor) * meshAmp;
        return std::sqrt(2. * xyBound * xyBound + zBound * zBound);
    };

    std::vector<Span> spans;
    bool certificationFailed = false;
    std::function<void(double, double, int)> fitRecursive =
        [&](double sa, double sb, int depth) {
            Span span = makeSpan(sa, sb);
            const double err = certifySpan(span);
            if (err <= transformedGeometryTolerance_) {
                spans.push_back(span);
                return;
            }
            if (depth >= 12) {
                certificationFailed = true;
                return;
            }
            const double sm = 0.5 * (sa + sb);
            fitRecursive(sa, sm, depth + 1);
            fitRecursive(sm, sb, depth + 1);
        };
    for (size_t i = 0; i + 1 < seed.size(); ++i)
        fitRecursive(seed[i], seed[i + 1], 0);
    if (spans.empty() || certificationFailed)
        return std::nullopt;
    std::sort(spans.begin(), spans.end(),
              [](const Span& a, const Span& b) { return a.a < b.a; });

    double certified = 0.;
    for (const auto& span : spans)
        certified = std::max(certified, certifySpan(span));
    if (certified > transformedGeometryTolerance_ * 1.000001)
        return std::nullopt;

    motion::MotionNurbsCurveData out;
    out.degree = 3;
    out.certifiedDeviationMm = certified;
    out.controlPoints.reserve(3 * spans.size() + 1);
    out.weights.reserve(out.controlPoints.capacity());
    for (size_t i = 0; i < spans.size(); ++i) {
        const auto& span = spans[i];
        const size_t first = i == 0 ? 0 : 1;
        for (size_t j = first; j < 4; ++j) {
            out.controlPoints.push_back(span.cp[j]);
            out.weights.push_back(1.);
        }
    }
    out.knots = {0., 0., 0., 0.};
    for (size_t i = 0; i + 1 < spans.size(); ++i) {
        out.knots.insert(out.knots.end(),
                         {spans[i].b, spans[i].b, spans[i].b});
    }
    out.knots.insert(out.knots.end(), {1., 1., 1., 1.});
    if (out.knots.size() != out.controlPoints.size() + out.degree + 1)
        return std::nullopt;
    return out;
}

double BedMesh::getZFactor(double zPos) const
{
    zPos += toolOffset_;
    if (zPos >= fadeEnd_)
        return 0.;
    if (zPos >= fadeStart_)
        return (fadeEnd_ - zPos) / fadeDist_;
    return 1.;
}

Coord BedMesh::getPosition() const
{
    // Return last, non-transformed position
    if (!toolhead_)
        return Coord(lastPosition_.begin(), lastPosition_.end());
    if (!zMesh_) {
        // No mesh calibrated, so send toolhead position
        const Coord pos = toolhead_->getPosition();
        lastPosition_.assign(pos.begin(), pos.end());
        if (lastPosition_.size() > 2)
            lastPosition_[2] -= fadeTarget_;
    } else {
        // return current position minus the current z-adjustment
        const Coord curPos = toolhead_->getPosition();
        const double x = curPos.size() > 0 ? curPos[0] : 0.;
        const double y = curPos.size() > 1 ? curPos[1] : 0.;
        const double z = curPos.size() > 2 ? curPos[2] : 0.;
        const double maxAdj = zMesh_->calcZ(x, y);
        double factor = 1.;
        const double zAdj = maxAdj - fadeTarget_;
        const double fadeZPos = z + toolOffset_;
        if (std::min(fadeZPos, fadeZPos - maxAdj) >= fadeEnd_) {
            // Fade out is complete, no factor
            factor = 0.;
        } else if (std::max(fadeZPos, fadeZPos - maxAdj) >= fadeStart_) {
            // Likely in the process of fading out adjustment.
            // Because we don't yet know the gcode z position, use
            // algebra to calculate the factor from the toolhead pos
            factor = (fadeEnd_ + fadeTarget_ - fadeZPos) /
                     (fadeDist_ - zAdj);
            factor = pyConstrain(factor, 0., 1.);
        }
        const double finalZAdj = factor * zAdj + fadeTarget_;
        lastPosition_ = {x, y, z - finalZAdj};
        for (size_t i = 3; i < curPos.size(); ++i)
            lastPosition_.push_back(curPos[i]);
    }
    return Coord(lastPosition_.begin(), lastPosition_.end());
}

void BedMesh::move(const Coord& newPos, double speed)
{
    const double z = newPos.size() > 2 ? newPos[2] : 0.;
    const double factor = getZFactor(z);
    if (!zMesh_ || factor == 0.) {
        // No mesh calibrated, or mesh leveling phased out.
        if (logFadeComplete_) {
            logFadeComplete_ = false;
            printer_->log(std::format(
                "bed_mesh fade complete: Current Z: {:.4f} fade_target: "
                "{:.4f} ",
                z, fadeTarget_));
        }
        std::vector<double> pos;
        pos.reserve(newPos.size());
        if (newPos.size() > 0)
            pos.push_back(newPos[0]);
        if (newPos.size() > 1)
            pos.push_back(newPos[1]);
        pos.push_back((newPos.size() > 2 ? newPos[2] : 0.) + fadeTarget_);
        for (size_t i = 3; i < newPos.size(); ++i)
            pos.push_back(newPos[i]);
        if (toolhead_)
            toolhead_->move(Coord(pos.begin(), pos.end()), speed);
    } else {
        bool emittedNative = false;
        ToolHead* th = toolhead_ ? toolhead_ : lookupToolHead(*printer_);
        if (th) {
            if (auto* backend = th->motionBackend();
                backend != nullptr && backend->supportsNativeNurbs()) {
                if (auto curve =
                        compileTransformedLine(lastPosition_, newPos, factor);
                    curve && nativeStartContinuous(*th, lastPosition_, factor)) {
                    th->moveNurbs(*curve, speed);
                    emittedNative = true;
                }
            }
        }
        if (!emittedNative) {
            splitter_.buildMove(lastPosition_, newPos, factor);
            while (!splitter_.traverseComplete()) {
                const auto splitMove = splitter_.split();
                if (splitMove) {
                    if (th)
                        th->move(Coord(splitMove->begin(),
                                       splitMove->end()),
                                 speed);
                } else {
                    throw CommandError("Mesh Leveling: Error splitting move ");
                }
            }
        }
    }
    lastPosition_ = newPos;
}

void BedMesh::updateStatus()
{
    StatusMap status;
    status.items["profile_name"] = statusString("");
    status.items["mesh_min"] = pointToStatus({0., 0.});
    status.items["mesh_max"] = pointToStatus({0., 0.});
    status.items["probed_matrix"] = matrixToStatus(std::nullopt);
    status.items["mesh_matrix"] = matrixToStatus(std::nullopt);
    if (pmgr_)
        status.items["profiles"] = pmgr_->profilesStatus();
    else
        status.items["profiles"] = statusObject(StatusMap{});
    if (zMesh_) {
        const MeshParams& params = zMesh_->meshParams();
        status.items["profile_name"] =
            statusString(zMesh_->profileName());
        status.items["mesh_min"] =
            pointToStatus({params.minX, params.minY});
        status.items["mesh_max"] =
            pointToStatus({params.maxX, params.maxY});
        status.items["probed_matrix"] = matrixToStatus(zMesh_->probedMatrix());
        status.items["mesh_matrix"] = matrixToStatus(zMesh_->meshMatrix());
    }
    status_ = std::move(status);
}

StatusMap BedMesh::getStatus(double /*eventtime*/)
{
    return cloneStatusMap(status_);
}

void BedMesh::cmdBedMeshOutput(GcodeCommand& gcmd)
{
    auto* responder = gcmd.responder();
    if (gcmd.getInt("PGP", 0)) {
        // Print Generated Points instead of mesh
        bmc_->printGeneratedPoints(
            [responder](const std::string& s) {
                responder->respondInfo(s);
            },
            /*truncate=*/false);
    } else if (!zMesh_) {
        responder->respondInfo("Bed has not been probed");
    } else {
        zMesh_->printProbedMatrix([responder](const std::string& s) {
            responder->respondInfo(s);
        });
        zMesh_->printMesh(
            [responder](const std::string& s) { responder->respondRaw(s); },
            horizontalMoveZ_);
    }
}

void BedMesh::cmdBedMeshMap(GcodeCommand& gcmd)
{
    if (zMesh_) {
        const MeshParams& params = zMesh_->meshParams();
        // upstream: json.dumps({'mesh_min': (min_x,min_y),
        //   'mesh_max': (max_x,max_y), 'z_positions': probed_matrix})
        std::map<std::string, klippy::JsonValue> obj;
        obj["mesh_min"] = klippy::JsonValue(std::vector<klippy::JsonValue>{
            klippy::JsonValue(params.minX), klippy::JsonValue(params.minY)});
        obj["mesh_max"] = klippy::JsonValue(std::vector<klippy::JsonValue>{
            klippy::JsonValue(params.maxX), klippy::JsonValue(params.maxY)});
        std::vector<klippy::JsonValue> zpos;
        if (const auto& pm = zMesh_->probedMatrix()) {
            for (const auto& row : *pm) {
                std::vector<klippy::JsonValue> r;
                for (double z : row)
                    r.push_back(klippy::JsonValue(pyRound(z, 6)));
                zpos.push_back(
                    klippy::JsonValue(std::move(r)));
            }
        } else {
            zpos.push_back(klippy::JsonValue(std::vector<klippy::JsonValue>{}));
        }
        obj["z_positions"] = klippy::JsonValue(std::move(zpos));
        const klippy::JsonValue out(std::move(obj));
        gcmd.responder()->respondRaw("mesh_map_output " + out.dump());
    } else {
        gcmd.responder()->respondInfo("Bed has not been probed");
    }
}

void BedMesh::cmdBedMeshClear(GcodeCommand& /*gcmd*/)
{
    setMesh(nullptr);
}

void BedMesh::cmdBedMeshOffset(GcodeCommand& gcmd)
{
    if (zMesh_) {
        std::array<std::optional<double>, 2> offsets{std::nullopt,
                                                     std::nullopt};
        const char* axes[] = {"X", "Y"};
        for (int i = 0; i < 2; ++i)
            offsets[static_cast<size_t>(i)] = optFloat(gcmd, axes[i]);
        zMesh_->setMeshOffsets(offsets);
        const auto toolOffset = optFloat(gcmd, "ZFADE");
        if (toolOffset)
            toolOffset_ = *toolOffset;
        if (gcodeMove_)
            gcodeMove_->resetLastPosition();
    } else {
        gcmd.responder()->respondInfo("No mesh loaded to offset");
    }
}

StatusMap BedMesh::dumpMeshResponse(const StatusMap& meshArgs)
{
    const double eventtime = printer_->reactor().monotonic();
    StatusMap result;

    StatusMap currentMesh;
    if (zMesh_) {
        currentMesh.items["name"] = statusString(zMesh_->profileName());
        currentMesh.items["probed_matrix"] =
            matrixToStatus(zMesh_->probedMatrix());
        currentMesh.items["mesh_matrix"] =
            matrixToStatus(zMesh_->meshMatrix());
        currentMesh.items["mesh_params"] =
            meshParamsToStatus(zMesh_->meshParams());
    }
    result.items["current_mesh"] = statusObject(std::move(currentMesh));
    result.items["profiles"] = pmgr_->profilesStatus();

    std::shared_ptr<GcodeCommand> gcmd;
    if (!meshArgs.items.empty()) {
        ParamMap params;
        for (const auto& [key, value] : meshArgs.items)
            params.set(key, statusValueToParamString(value));
        gcmd = gcode_->createGcodeCommand("", "", params);
        // Upstream `with self.gcode.get_mutex()` around dump_calibration.
        // The endpoint callback is synchronous, so the coroutine-style
        // lock() cannot be used; tryLock() acquires when uncontended and
        // reports contention instead of upstream's greenlet queue wait
        // (see ReactorMutex::tryLock docs).
        auto guard = gcode_->getMutex().tryLock();
        if (!guard)
            throw CommandError("timed out waiting for gcode mutex");
        result.items["calibration"] = bmc_->dumpCalibration(gcmd.get());
    } else {
        result.items["calibration"] = bmc_->dumpCalibration();
    }

    std::array<double, 3> offsets{0., 0., 0.};
    auto probeObj = printer_->lookupObject("probe", nullptr);
    if (probeObj) {
        if (auto* pprobe = dynamic_cast<PrinterProbe*>(probeObj.get()))
            offsets = pprobe->getOffsets();
    }
    StatusList probeOffsets;
    for (double v : offsets)
        probeOffsets.items.push_back(statusDouble(v));
    result.items["probe_offsets"] = statusArray(std::move(probeOffsets));

    auto thObj = printer_->lookupObject("toolhead", nullptr);
    if (thObj) {
        if (auto* th = dynamic_cast<ToolHead*>(thObj.get())) {
            const StatusMap thSts = th->getStatus(eventtime);
            for (const char* key : {"axis_minimum", "axis_maximum"}) {
                auto it = thSts.items.find(key);
                if (it != thSts.items.end())
                    result.items[key] = cloneStatusValue(it->second);
            }
        }
    }
    return result;
}

void BedMesh::handleDumpRequest(WebRequest& req)
{
    static const StatusMap kEmptyMeshArgs;
    const StatusMap& meshArgs = req.getDict("mesh_args", &kEmptyMeshArgs);
    req.send(statusObject(dumpMeshResponse(meshArgs)));
}

void registerBedMeshModule(ModuleRegistry& registry)
{
    registry.registerModule(
        "bed_mesh", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<BedMesh>(config);
        });
}

} // namespace tether::klipper::host
