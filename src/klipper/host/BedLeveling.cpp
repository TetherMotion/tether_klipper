/**
 * @file BedLeveling.cpp
 * @brief KLIPPY-043 — host ports of bed_tilt.py, bed_screws.py,
 *        screws_tilt_adjust.py, z_tilt.py, quad_gantry_level.py and
 *        skew_correction.py (see BedLeveling.hpp for the mapping notes).
 */

#include "tether/klipper/host/BedLeveling.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <format>
#include <numbers>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <utility>

#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMove.hpp"
#include "tether/klipper/host/Kinematics.hpp"
#include "tether/klipper/host/ManualProbe.hpp"
#include "tether/klipper/host/MCUStepper.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Probe.hpp"
#include "tether/klipper/host/StatusTypes.hpp"
#include "tether/klipper/host/ToolHead.hpp"

namespace tether::klipper::host {
namespace {

ToolHead* lookupToolHeadObj(Printer& printer)
{
    auto obj = printer.lookupObject("toolhead", nullptr);
    return obj ? dynamic_cast<ToolHead*>(obj.get()) : nullptr;
}

GcodeDispatch* lookupGcodeObj(Printer& printer)
{
    auto obj = printer.lookupObject("gcode", nullptr);
    return obj ? dynamic_cast<GcodeDispatch*>(obj.get()) : nullptr;
}

/// Durable copy of a live gcode command for use inside reactor Tasks.
std::shared_ptr<GcodeCommand> durableGcmd(GcodeDispatch& gcode,
                                          GcodeCommand& gcmd)
{
    return gcode.createGcodeCommand(gcmd.command(), gcmd.commandLine(),
                                    gcmd.params());
}

std::string trimCopy(const std::string& s)
{
    const size_t b = s.find_first_not_of(" \t\n\r\f\v");
    if (b == std::string::npos)
        return {};
    const size_t e = s.find_last_not_of(" \t\n\r\f\v");
    return s.substr(b, e - b + 1);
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

/// Report an async command failure the way GcodeDispatch does for a
/// synchronous CommandError (same mapping as Probe.cpp's runGuarded).
void reportAsyncCommandError(Printer& printer, GcodeDispatch& gcode,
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
    reportAsyncCommandError(printer, gcode, msg);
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
        reportAsyncCommandError(printer, gcode, e.what());
        co_return;
    }
    catch (const std::exception& e)
    {
        reportAsyncInternalError(printer, gcode, cmdName, e.what());
        co_return;
    }
}

/// Upstream gcmd.error(msg) — CommandError carries the message verbatim
/// (upstream embeds "Error on '<line>':" manually where needed).
[[noreturn]] void throwCmdError(const std::string& msg)
{
    throw CommandError(msg);
}

/// Python str(float) for autosave values: integral doubles keep ".0"
/// (std::format("{}") would emit "0" where upstream writes "0.0").
std::string pyFloatStr(double v)
{
    std::string s = std::format("{}", v);
    if (s.find_first_of(".eEnN") == std::string::npos)
        s += ".0";
    return s;
}

/// Parse a getlists('name', seps=(',', '\n'), count=2) float-pair list.
std::vector<std::array<double, 2>> parseFloatPairLists(
    ConfigWrapper& config, const std::string& option,
    const std::string& parseError)
{
    const auto lists = config.getLists(option, {",", "\n"}, 2);
    std::vector<std::array<double, 2>> out;
    out.reserve(lists.size());
    for (const auto& l : lists) {
        if (l.size() < 2)
            throw ConfigError(parseError);
        try
        {
            out.push_back({ConfigFile::parseFloat(l[0]),
                           ConfigFile::parseFloat(l[1])});
        }
        catch (const std::exception&)
        {
            throw ConfigError(parseError);
        }
    }
    return out;
}

/// Parse screwN config entries shared by bed_screws and
/// screws_tilt_adjust (returns coord+name pairs in screw order).
template <typename Screw>
std::vector<Screw> parseScrews(ConfigWrapper& config,
                               bool withFineAdjust,
                               std::vector<Screw>* fineOut)
{
    std::vector<Screw> screws;
    for (int i = 1; i <= 99; ++i) {
        const std::string prefix = "screw" + std::to_string(i);
        if (!config.getOr(prefix, std::nullopt).has_value())
            break;
        const auto coord = config.getFloatList(prefix, ",", 2);
        const std::string dfltName =
            std::format("screw at {:.3f},{:.3f}", coord[0], coord[1]);
        const std::string name =
            config.getOr(prefix + "_name", dfltName).value_or(dfltName);
        Screw s;
        s.coord = {coord[0], coord[1]};
        s.name = name;
        screws.push_back(std::move(s));
        if (withFineAdjust) {
            const std::string pfa = prefix + "_fine_adjust";
            if (config.getOr(pfa, std::nullopt).has_value()) {
                const auto fcoord = config.getFloatList(pfa, ",", 2);
                Screw f;
                f.coord = {fcoord[0], fcoord[1]};
                f.name = name;
                fineOut->push_back(std::move(f));
            }
        }
    }
    return screws;
}

// ---------------------------------------------------------------------------
// mathutil.solve_linear_equations port
// ---------------------------------------------------------------------------

using Matrix = std::vector<std::vector<double>>;

Matrix matTransp(const Matrix& a)
{
    if (a.empty())
        return {};
    const size_t cols = a[0].size();
    Matrix out(cols);
    for (size_t i = 0; i < cols; ++i)
        for (const auto& row : a)
            out[i].push_back(row[i]);
    return out;
}

/// mat_mul_transp(a) = a * a^T (symmetric; lower-left computed).
Matrix matMulTransp(const Matrix& a)
{
    Matrix res(a.size());
    for (size_t i = 0; i < a.size(); ++i) {
        for (size_t j = 0; j <= i; ++j) {
            const size_t n = std::min(a[i].size(), a[j].size());
            double s = 0.;
            for (size_t k = 0; k < n; ++k)
                s += a[i][k] * a[j][k];
            res[i].push_back(s);
        }
    }
    for (size_t i = 0; i < res.size(); ++i)
        for (size_t j = i + 1; j < res.size(); ++j)
            res[i].push_back(res[j][i]);
    return res;
}

std::optional<Matrix> matMatMul(const Matrix& a, const Matrix& b)
{
    if (a.empty() || a[0].empty() || b.empty() ||
        a[0].size() != b.size())
        return std::nullopt;
    const Matrix bt = matTransp(b);
    Matrix out(a.size(), std::vector<double>(bt.size(), 0.));
    for (size_t i = 0; i < a.size(); ++i)
        for (size_t j = 0; j < bt.size(); ++j) {
            const size_t n = std::min(a[i].size(), bt[j].size());
            double s = 0.;
            for (size_t k = 0; k < n; ++k)
                s += a[i][k] * bt[j][k];
            out[i][j] = s;
        }
    return out;
}

/// Upstream gaussian_solve(a, rhs, allow_underdetermined).
std::optional<Matrix> gaussianSolve(Matrix m, Matrix res,
                                    bool allowUnderdetermined)
{
    const size_t rowsM = m.size();
    // LU-decomposition through Gaussian elimination (bottom-up).
    for (size_t ii = rowsM; ii-- > 0;) {
        const size_t i = ii;
        // Find a pivot and swap the corresponding rows (first max wins,
        // matching Python list.index(max(...))).
        size_t piv = 0;
        double best = std::abs(m[0][i]);
        for (size_t k = 1; k <= i; ++k) {
            const double v = std::abs(m[k][i]);
            if (v > best) {
                best = v;
                piv = k;
            }
        }
        if (i != piv) {
            std::swap(m[i], m[piv]);
            std::swap(res[i], res[piv]);
        }
        // Scale the i-th row (and drop last column)
        const double diag = m[i][i];
        double recipr;
        if (std::abs(diag) < 1e-10) {
            if (!allowUnderdetermined)
                return std::nullopt;
            recipr = 0.;
        }
        else {
            recipr = 1. / diag;
        }
        std::vector<double> m_i(m[i].begin(), m[i].begin() + i);
        for (auto& v : m_i)
            v *= recipr;
        for (auto& v : res[i])
            v *= recipr;
        // Zero-out the last column in rows prior to i, drop last column.
        for (size_t j = 0; j < i; ++j) {
            const double c = m[j][i];
            for (size_t k = 0; k < i; ++k)
                m[j][k] -= c * m_i[k];
            m[j].resize(i);
            for (size_t k = 0; k < res[j].size(); ++k)
                res[j][k] -= c * res[i][k];
        }
        m[i] = std::move(m_i);
    }
    // Solve the system with the lower-triangular matrix.
    Matrix rest = matTransp(res);
    if (rest.empty())
        return res;
    for (auto& restK : rest)
        for (size_t i = 1; i < rowsM; ++i) {
            double s = 0.;
            for (size_t k = 0; k < i; ++k)
                s += m[i][k] * restK[k];
            restK[i] -= s;
        }
    return matTransp(rest);
}

} // namespace

std::optional<Matrix> solveLinearEquations(
    const std::vector<std::vector<double>>& eqs,
    const std::vector<std::vector<double>>& ans,
    bool allowUnderdetermined)
{
    const Matrix eqst = matTransp(eqs);
    const Matrix eqstEqs = matMulTransp(eqst);
    auto eqstAns = matMatMul(eqst, ans);
    if (!eqstAns)
        return std::nullopt;
    return gaussianSolve(eqstEqs, std::move(*eqstAns), allowUnderdetermined);
}

// ---------------------------------------------------------------------------
// z_tilt.py shared helpers
// ---------------------------------------------------------------------------

ZAdjustHelper::ZAdjustHelper(ConfigWrapper& config, size_t zCount)
    : printer_(config.getPrinter()), name_(config.getName()), zCount_(zCount)
{
    printer_->registerEventHandler(
        "klippy:connect", [this](const EventArgs&) -> StatusValue {
            handleConnect();
            return statusNull();
        });
}

void ZAdjustHelper::handleConnect()
{
    ToolHead* th = lookupToolHeadObj(*printer_);
    Kinematics* kin = th ? th->getKinematics() : nullptr;
    if (!kin)
        throw ConfigError("toolhead kinematics not available");
    for (MCUStepper* s : kin->getSteppers())
        if (s->isActiveAxis('z'))
            zSteppers_.push_back(s);
    // Upstream message quirk: reports len(z_steppers), not z_count.
    if (zSteppers_.size() != zCount_)
        throw ConfigError(std::format(
            "{} z_positions needs exactly {} items", name_,
            zSteppers_.size()));
    if (zSteppers_.size() < 2)
        throw ConfigError(name_ + " requires multiple z steppers");
}

void ZAdjustHelper::adjustSteppers(const std::vector<double>& adjustments,
                                   double speed)
{
    auto thObj = printer_->lookupObject("toolhead");
    auto* toolhead = dynamic_cast<ToolHead*>(thObj.get());
    if (!toolhead)
        throw ConfigError("toolhead object not available");
    auto gcObj = printer_->lookupObject("gcode");
    auto* gcode = dynamic_cast<GcodeDispatch*>(gcObj.get());
    if (!gcode)
        throw ConfigError("gcode object not available");

    Coord curpos = toolhead->getPosition();
    // Report on movements
    std::string msg = "Making the following Z adjustments:\n";
    {
        std::string joined;
        for (size_t i = 0; i < zSteppers_.size(); ++i) {
            if (i)
                joined += '\n';
            joined += std::format("{} = {:.6f}", zSteppers_[i]->getName(),
                                  adjustments.at(i));
        }
        msg += joined;
    }
    gcode->respondInfo(msg);
    // Disable Z stepper movements
    toolhead->flushStepGeneration();
    for (MCUStepper* s : zSteppers_)
        s->setTrapq(nullptr);
    if (zSteppers_.empty())
        throw ConfigError(name_ + " has no z steppers");
    // Move each z stepper (sorted from lowest to highest) until they match
    std::vector<std::pair<double, MCUStepper*>> positions;
    positions.reserve(zSteppers_.size());
    for (size_t i = 0; i < zSteppers_.size(); ++i)
        positions.emplace_back(-adjustments.at(i), zSteppers_[i]);
    std::stable_sort(positions.begin(), positions.end(),
                     [](const auto& a, const auto& b) {
                         return a.first < b.first;
                     });
    const double firstStepperOffset = positions.front().first;
    const double zLow = curpos.at(2) - firstStepperOffset;
    for (size_t i = 0; i + 1 < positions.size(); ++i) {
        MCUStepper* stepper = positions[i].second;
        const double nextStepperOffset = positions[i + 1].first;
        toolhead->flushStepGeneration();
        stepper->setTrapq(toolhead->getTrapq());
        curpos.at(2) = zLow + nextStepperOffset;
        try
        {
            toolhead->move(curpos, speed);
            toolhead->setPosition(curpos);
        }
        catch (...)
        {
            toolhead->flushStepGeneration();
            for (MCUStepper* s : zSteppers_)
                s->setTrapq(toolhead->getTrapq());
            throw;
        }
    }
    // Z should now be level - do final cleanup
    toolhead->flushStepGeneration();
    positions.back().second->setTrapq(toolhead->getTrapq());
    curpos.at(2) += firstStepperOffset;
    toolhead->setPosition(curpos);
}

ZAdjustStatus::ZAdjustStatus(Printer& printer)
{
    printer.registerEventHandler(
        "stepper_enable:motor_off",
        [this](const EventArgs&) -> StatusValue {
            applied_ = false;
            return statusNull();
        });
}

std::string ZAdjustStatus::checkRetryResult(const std::string& retryResult)
{
    if (retryResult == "done")
        applied_ = true;
    return retryResult;
}

StatusMap ZAdjustStatus::getStatus(double /*eventtime*/) const
{
    StatusMap out;
    out.items["applied"] = statusBool(applied_);
    return out;
}

RetryHelper::RetryHelper(ConfigWrapper& config, std::string errorMsgExtra)
    : printer_(config.getPrinter()), errorMsgExtra_(std::move(errorMsgExtra))
{
    gcode_ = lookupGcodeObj(*printer_);
    if (!gcode_)
        throw ConfigError("gcode object not available");
    defaultMaxRetries_ = static_cast<int>(
        config.getIntOr("retries", int64_t{0}, int64_t{0}).value_or(0));
    defaultRetryTolerance_ =
        config.getFloatOr("retry_tolerance", 0., std::nullopt, std::nullopt,
                          0., std::nullopt)
            .value_or(0.);
}

void RetryHelper::start(GcodeCommand& gcmd)
{
    maxRetries_ = static_cast<int>(
        gcmd.getInt("RETRIES", defaultMaxRetries_, 0, 30));
    retryTolerance_ =
        gcmd.getFloat("RETRY_TOLERANCE", defaultRetryTolerance_, 0., 1.);
    currentRetry_ = 0;
    previous_.reset();
    increasing_ = 0;
}

bool RetryHelper::checkIncrease(double error)
{
    if (previous_ && error > *previous_ + 0.0000001)
        ++increasing_;
    else if (increasing_ > 0)
        --increasing_;
    previous_ = error;
    return increasing_ > 1;
}

std::string RetryHelper::checkRetry(const std::vector<double>& zPositions)
{
    if (maxRetries_ == 0)
        return "done";
    if (zPositions.empty())
        throw CommandError("Too many retries"); // unreachable upstream too
    const auto [mn, mx] = std::minmax_element(zPositions.begin(),
                                              zPositions.end());
    // Python round(x, 6) — round-half-even at 1e-6 (nearbyint default
    // rounding mode is to-nearest-even).
    const double error =
        std::nearbyint((*mx - *mn) * 1e6) / 1e6;
    gcode_->respondInfo(std::format(
        "Retries: {}/{} {}: {:.6f} tolerance: {:.6f}", currentRetry_,
        maxRetries_, valueLabel_, error, retryTolerance_));
    if (checkIncrease(error))
        throwCmdError("Retries aborting: " + valueLabel_ +
                      " is increasing. " + errorMsgExtra_);
    if (error <= retryTolerance_)
        return "done";
    ++currentRetry_;
    if (currentRetry_ > maxRetries_)
        throwCmdError("Too many retries");
    return "retry";
}

// ---------------------------------------------------------------------------
// bed_tilt.py
// ---------------------------------------------------------------------------

BedTilt::BedTilt(ConfigWrapper& config)
    : printer_(config.getPrinter())
{
    xAdjust_ = config.getFloatOr("x_adjust", 0.).value_or(0.);
    yAdjust_ = config.getFloatOr("y_adjust", 0.).value_or(0.);
    zAdjust_ = config.getFloatOr("z_adjust", 0.).value_or(0.);
    if (config.getOr("points", std::nullopt).has_value())
        calibrate_ = std::make_unique<BedTiltCalibrate>(config, *this);
    printer_->registerEventHandler(
        "klippy:connect", [this](const EventArgs&) -> StatusValue {
            handleConnect();
            return statusNull();
        });
    // Register move transform with g-code class
    auto obj = printer_->loadObject(config, "gcode_move");
    gcodeMove_ = dynamic_cast<GCodeMove*>(obj.get());
    if (!gcodeMove_)
        throw ConfigError("gcode_move object not available");
    gcodeMove_->setMoveTransform(this);
}

void BedTilt::handleConnect()
{
    auto obj = printer_->lookupObject("toolhead");
    toolhead_ = dynamic_cast<ToolHead*>(obj.get());
    if (!toolhead_)
        throw ConfigError("toolhead object not available");
}

ToolHead* BedTilt::toolhead() const
{
    if (toolhead_)
        return toolhead_;
    return lookupToolHeadObj(*printer_);
}

Coord BedTilt::getPosition() const
{
    ToolHead* th = toolhead();
    if (!th)
        throw ConfigError("toolhead object not available");
    Coord pos = th->getPosition();
    const double x = pos.at(0), y = pos.at(1), z = pos.at(2);
    pos.at(2) = z - (x * xAdjust_ + y * yAdjust_ + zAdjust_);
    return pos;
}

void BedTilt::move(const Coord& newPos, double speed)
{
    ToolHead* th = toolhead();
    if (!th)
        throw ConfigError("toolhead object not available");
    Coord pos = newPos;
    const double x = pos.at(0), y = pos.at(1), z = pos.at(2);
    pos.at(2) = z + (x * xAdjust_ + y * yAdjust_ + zAdjust_);
    th->move(pos, speed);
}

void BedTilt::updateAdjust(double xAdjust, double yAdjust,
                           double zAdjust)
{
    xAdjust_ = xAdjust;
    yAdjust_ = yAdjust;
    zAdjust_ = zAdjust;
    gcodeMove_->resetLastPosition();
    if (auto config = printer_->configObject()) {
        config->autosave().set("bed_tilt", "x_adjust",
                               std::format("{:.6f}", xAdjust_));
        config->autosave().set("bed_tilt", "y_adjust",
                               std::format("{:.6f}", yAdjust_));
        config->autosave().set("bed_tilt", "z_adjust",
                               std::format("{:.6f}", zAdjust_));
    }
}

BedTiltCalibrate::BedTiltCalibrate(ConfigWrapper& config,
                                   BedTilt& bedTilt)
    : printer_(config.getPrinter()), bedTilt_(&bedTilt)
{
    gcode_ = lookupGcodeObj(*printer_);
    if (!gcode_)
        throw ConfigError("gcode object not available");
    probeHelper_ = std::make_unique<ProbePointsHelper>(
        config, [this](const std::vector<ProbeResult>& positions) {
            return probeFinalize(positions);
        });
    probeHelper_->minimumPoints(3);
    gcode_->registerCommand(
        "BED_TILT_CALIBRATE",
        [this](GcodeCommand& gcmd) { cmdBedTiltCalibrate(gcmd); }, false,
        "Bed tilt calibration script");
}

std::string BedTiltCalibrate::probeFinalize(
    const std::vector<ProbeResult>& positions)
{
    printer_->log("Calculating bed_tilt with: " +
                  std::format("{}", positions.size()) + " points");
    // Find best fit for: a + b*bed_x + c*bed_y = bed_z
    Matrix eqs, ans;
    for (const auto& pos : positions) {
        eqs.push_back({1., pos.bedX, pos.bedY});
        ans.push_back({pos.bedZ});
    }
    auto res = solveLinearEquations(eqs, ans);
    if (!res)
        throwCmdError("Unable to calculate tilt");
    const double zAdjust = (*res)[0][0];
    const double xAdjust = (*res)[1][0];
    const double yAdjust = (*res)[2][0];
    // Update current bed_tilt calculations
    bedTilt_->updateAdjust(xAdjust, yAdjust, zAdjust);
    // Log and report results
    const std::string msg =
        std::format("x_adjust: {:.6f} y_adjust: {:.6f} z_adjust: {:.6f}",
                    xAdjust, yAdjust, zAdjust);
    printer_->setRolloverInfo("bed_tilt", "bed_tilt: " + msg);
    gcode_->respondInfo(
        msg + "\nThe above parameters have been applied to the current\n"
              "session. The SAVE_CONFIG command will update the printer\n"
              "config file and restart the printer.");
    return {};
}

void BedTiltCalibrate::cmdBedTiltCalibrate(GcodeCommand& gcmd)
{
    auto durable = durableGcmd(*gcode_, gcmd);
    schedule(runGuarded(runProbe(durable), *printer_, *gcode_,
                        gcmd.command()));
}

Task<void> BedTiltCalibrate::runProbe(std::shared_ptr<GcodeCommand> gcmd)
{
    co_await probeHelper_->startProbe(gcmd);
    co_return;
}

// ---------------------------------------------------------------------------
// bed_screws.py
// ---------------------------------------------------------------------------

BedScrews::BedScrews(ConfigWrapper& config)
    : printer_(config.getPrinter())
{
    gcode_ = lookupGcodeObj(*printer_);
    if (!gcode_)
        throw ConfigError("gcode object not available");
    reset();
    std::vector<Screw> fine;
    adjust_ = parseScrews<Screw>(config, true, &fine);
    fine_ = std::move(fine);
    if (adjust_.size() < 3)
        throw ConfigError("bed_screws: Must have at least three screws");
    numberOfScrews_ = adjust_.size();
    speed_ = config.getFloatOr("speed", 50., std::nullopt, std::nullopt,
                               0., std::nullopt)
                 .value_or(50.);
    liftSpeed_ =
        config.getFloatOr("probe_speed", 5., std::nullopt, std::nullopt,
                          0., std::nullopt)
            .value_or(5.);
    horizontalMoveZ_ =
        config.getFloatOr("horizontal_move_z", 5.).value_or(5.);
    probeZ_ = config.getFloatOr("probe_height", 0.).value_or(0.);
    gcode_->registerCommand(
        "BED_SCREWS_ADJUST", [this](GcodeCommand& gcmd) {
            cmdBedScrewsAdjust(gcmd);
        },
        false, "Tool to help adjust bed leveling screws");
}

void BedScrews::reset()
{
    state_.reset();
    currentScrew_ = 0;
    acceptedScrews_ = 0;
}

StatusMap BedScrews::getStatus(double /*eventtime*/)
{
    StatusMap out;
    out.items["is_active"] = statusBool(state_.has_value());
    out.items["state"] = state_ ? statusString(*state_) : statusNull();
    out.items["current_screw"] = statusInt(static_cast<int64_t>(currentScrew_));
    out.items["accepted_screws"] = statusInt(acceptedScrews_);
    return out;
}

void BedScrews::move(const std::array<std::optional<double>, 3>& coord,
                     double speed)
{
    ToolHead* th = lookupToolHeadObj(*printer_);
    if (!th)
        throw ConfigError("toolhead object not available");
    try
    {
        th->manualMove({coord[0], coord[1], coord[2]}, speed);
    }
    catch (const CommandError&)
    {
        unregisterCommands();
        reset();
        throw;
    }
}

void BedScrews::moveToScrew(const std::string& state, size_t screw)
{
    const auto& screws = (state == "fine") ? fine_ : adjust_;
    const Screw& sc = screws.at(screw);
    // Move up, over, and then down
    move({std::nullopt, std::nullopt, horizontalMoveZ_}, liftSpeed_);
    move({sc.coord[0], sc.coord[1], horizontalMoveZ_}, speed_);
    move({sc.coord[0], sc.coord[1], probeZ_}, liftSpeed_);
    // Update state
    state_ = state;
    currentScrew_ = screw;
    // Register commands
    gcode_->respondInfo(
        "Adjust " + sc.name +
        ". Then run ACCEPT, ADJUSTED, or ABORT\n"
        "Use ADJUSTED if a significant screw adjustment is made");
    gcode_->registerCommand(
        "ACCEPT", [this](GcodeCommand& gcmd) { cmdAccept(gcmd); }, false,
        "Accept bed screw position");
    gcode_->registerCommand(
        "ADJUSTED", [this](GcodeCommand& gcmd) { cmdAdjusted(gcmd); },
        false, "Accept bed screw position after notable adjustment");
    gcode_->registerCommand(
        "ABORT", [this](GcodeCommand& gcmd) { cmdAbort(gcmd); }, false,
        "Abort bed screws tool");
}

void BedScrews::unregisterCommands()
{
    gcode_->registerCommand("ACCEPT", GcodeHandler{});
    gcode_->registerCommand("ADJUSTED", GcodeHandler{});
    gcode_->registerCommand("ABORT", GcodeHandler{});
}

void BedScrews::cmdBedScrewsAdjust(GcodeCommand& gcmd)
{
    (void)gcmd;
    if (state_)
        throwCmdError("Already in bed_screws helper; use ABORT to exit");
    // reset accepted screws
    acceptedScrews_ = 0;
    move({std::nullopt, std::nullopt, horizontalMoveZ_}, speed_);
    moveToScrew("adjust", 0);
}

void BedScrews::cmdAccept(GcodeCommand& gcmd)
{
    (void)gcmd;
    unregisterCommands();
    ++acceptedScrews_;
    const auto& screws = (state_ && *state_ == "fine") ? fine_ : adjust_;
    if (currentScrew_ + 1 < screws.size() &&
        acceptedScrews_ < static_cast<int>(numberOfScrews_)) {
        // Continue with next screw
        moveToScrew(*state_, currentScrew_ + 1);
        return;
    }
    if (acceptedScrews_ < static_cast<int>(numberOfScrews_)) {
        // Retry coarse adjustments
        moveToScrew("adjust", 0);
        return;
    }
    if (*state_ == "adjust" && !fine_.empty()) {
        // Reset accepted screws for fine adjustment
        acceptedScrews_ = 0;
        // Perform fine screw adjustments
        moveToScrew("fine", 0);
        return;
    }
    // Done
    reset();
    move({std::nullopt, std::nullopt, horizontalMoveZ_}, liftSpeed_);
    gcmd.responder()->respondInfo("Bed screws tool completed successfully");
}

void BedScrews::cmdAdjusted(GcodeCommand& gcmd)
{
    unregisterCommands();
    acceptedScrews_ = -1;
    cmdAccept(gcmd);
}

void BedScrews::cmdAbort(GcodeCommand& gcmd)
{
    (void)gcmd;
    unregisterCommands();
    reset();
}

// ---------------------------------------------------------------------------
// screws_tilt_adjust.py
// ---------------------------------------------------------------------------

ScrewsTiltAdjust::ScrewsTiltAdjust(ConfigWrapper& config)
    : printer_(config.getPrinter())
{
    gcode_ = lookupGcodeObj(*printer_);
    if (!gcode_)
        throw ConfigError("gcode object not available");
    screws_ = parseScrews<Screw>(config, false, nullptr);
    if (screws_.size() < 3)
        throw ConfigError("screws_tilt_adjust: Must have at least three "
                          "screws");
    static const std::vector<std::pair<std::string, int>> kThreads = {
        {"CW-M3", 0},  {"CCW-M3", 1}, {"CW-M4", 2},  {"CCW-M4", 3},
        {"CW-M5", 4},  {"CCW-M5", 5}, {"CW-M6", 6},  {"CCW-M6", 7}};
    thread_ = config
                  .getChoiceOr("screw_thread", kThreads,
                               std::optional<std::string>{"CW-M3"})
                  .value_or(0);
    // Initialize ProbePointsHelper (screw coords are the default points)
    std::vector<std::array<double, 2>> points;
    points.reserve(screws_.size());
    for (const auto& s : screws_)
        points.push_back(s.coord);
    probeHelper_ = std::make_unique<ProbePointsHelper>(
        config, [this](const std::vector<ProbeResult>& positions) {
            return probeFinalize(positions);
        },
        std::move(points));
    probeHelper_->minimumPoints(3);
    gcode_->registerCommand(
        "SCREWS_TILT_CALCULATE",
        [this](GcodeCommand& gcmd) { cmdScrewsTiltCalculate(gcmd); }, false,
        "Tool to help adjust bed leveling screws by calculating the "
        "number of turns to level it.");
}

StatusMap ScrewsTiltAdjust::getStatus(double /*eventtime*/)
{
    StatusMap out;
    out.items["error"] = statusBool(maxDiffError_);
    out.items["max_deviation"] =
        maxDiff_ ? statusDouble(*maxDiff_) : statusNull();
    StatusMap results;
    for (const auto& [key, r] : results_) {
        StatusMap m;
        m.items["z"] = statusDouble(r.z);
        m.items["sign"] = statusString(r.sign);
        m.items["adjust"] = statusString(r.adjust);
        m.items["is_base"] = statusBool(r.isBase);
        results.items[key] = statusObject(std::move(m));
    }
    out.items["results"] = statusObject(std::move(results));
    return out;
}

void ScrewsTiltAdjust::cmdScrewsTiltCalculate(GcodeCommand& gcmd)
{
    // MAX_DEVIATION (upstream get_float(..., None))
    if (gcmd.params().find("MAX_DEVIATION") != nullptr)
        maxDiff_ = gcmd.getFloat("MAX_DEVIATION");
    else
        maxDiff_.reset();
    // Option to force all turns to be in the given direction
    if (const std::string* d = gcmd.params().find("DIRECTION")) {
        std::string direction = *d;
        for (char& c : direction)
            c = static_cast<char>(std::toupper(
                static_cast<unsigned char>(c)));
        if (direction != "CW" && direction != "CCW")
            throwCmdError(
                "Error on '" + gcmd.commandLine() +
                "': DIRECTION must be either CW or CCW");
        direction_ = direction;
    }
    else {
        direction_.reset();
    }
    auto durable = durableGcmd(*gcode_, gcmd);
    schedule(runGuarded(runProbe(durable), *printer_, *gcode_,
                        gcmd.command()));
}

std::string ScrewsTiltAdjust::probeFinalize(
    const std::vector<ProbeResult>& positions)
{
    results_.clear();
    maxDiffError_ = false;
    // Factors used for CW-M3, CCW-M3, CW-M4, CCW-M4, CW-M5, CCW-M5, CW-M6
    // and CCW-M6
    static constexpr std::array<double, 8> kThreadsFactor = {
        0.5, 0.5, 0.7, 0.7, 0.8, 0.8, 1.0, 1.0};
    const bool isClockwiseThread = (thread_ & 1) == 0;
    std::vector<double> screwDiff;
    // Process the read Z values
    size_t iBase = 0;
    double zBase = 0.;
    if (positions.empty())
        throwCmdError("probe returned no positions");
    if (direction_) {
        // Lowest or highest screw is the base position used for comparison
        const bool useMax =
            (isClockwiseThread && *direction_ == "CW") ||
            (!isClockwiseThread && *direction_ == "CCW");
        // First extremum wins (Python max/min with key returns the
        // first occurrence).
        iBase = 0;
        zBase = positions[0].bedZ;
        for (size_t i = 1; i < positions.size(); ++i) {
            const double z = positions[i].bedZ;
            if ((useMax && z > zBase) || (!useMax && z < zBase)) {
                iBase = i;
                zBase = z;
            }
        }
    }
    else {
        // First screw is the base position used for comparison
        iBase = 0;
        zBase = positions[0].bedZ;
    }
    // Provide the user some information on how to read the results
    gcode_->respondInfo(
        "01:20 means 1 full turn and 20 minutes, "
        "CW=clockwise, CCW=counter-clockwise");
    for (size_t i = 0; i < screws_.size(); ++i) {
        const ProbeResult& pos = positions.at(i);
        const double z = pos.bedZ;
        const Screw& screw = screws_[i];
        ScrewResult res;
        res.z = z;
        if (i == iBase) {
            // Show the results
            gcode_->respondInfo(std::format(
                "{} : x={:.1f}, y={:.1f}, z={:.5f}",
                screw.name + " (base)", screw.coord[0], screw.coord[1], z));
            res.sign = isClockwiseThread ? "CW" : "CCW";
            res.adjust = "00:00";
            res.isBase = true;
        }
        else {
            // Calculate how knob must be adjusted for other positions
            const double diff = zBase - z;
            screwDiff.push_back(std::abs(diff));
            double adjust = 0.;
            if (std::abs(diff) >= 0.001) {
                const double factor =
                    (thread_ >= 0 && thread_ < 8)
                        ? kThreadsFactor[static_cast<size_t>(thread_)]
                        : 0.5;
                adjust = diff / factor;
            }
            if (isClockwiseThread)
                res.sign = adjust >= 0. ? "CW" : "CCW";
            else
                res.sign = adjust >= 0. ? "CCW" : "CW";
            adjust = std::abs(adjust);
            const int fullTurns = static_cast<int>(std::trunc(adjust));
            const double decimalPart = adjust - fullTurns;
            const int minutes = static_cast<int>(
                std::nearbyint(decimalPart * 60.));
            res.adjust =
                std::format("{:02d}:{:02d}", fullTurns, minutes);
            // Show the results
            gcode_->respondInfo(std::format(
                "{} : x={:.1f}, y={:.1f}, z={:.5f} : adjust {} {:02d}:{:02d}",
                screw.name, screw.coord[0], screw.coord[1], z, res.sign,
                fullTurns, minutes));
            res.isBase = false;
        }
        results_["screw" + std::to_string(i + 1)] = res;
    }
    // Upstream `if self.max_diff and ...` — a 0.0 MAX_DEVIATION is
    // falsy and disables the check entirely.
    if (maxDiff_.has_value() && *maxDiff_ != 0. &&
        std::any_of(screwDiff.begin(), screwDiff.end(),
                    [&](double d) { return d > *maxDiff_; })) {
        maxDiffError_ = true;
        throwCmdError(std::format(
            "bed level exceeds configured limits ({}mm)! "
            "Adjust screws and restart print.",
            *maxDiff_));
    }
    return {};
}

Task<void> ScrewsTiltAdjust::runProbe(std::shared_ptr<GcodeCommand> gcmd)
{
    co_await probeHelper_->startProbe(gcmd);
    co_return;
}

// ---------------------------------------------------------------------------
// z_tilt.py
// ---------------------------------------------------------------------------

ZTilt::ZTilt(ConfigWrapper& config)
    : printer_(config.getPrinter()),
      retryHelper_(config),
      zStatus_(*config.getPrinter())
{
    zPositions_ = parseFloatPairLists(
        config, "z_positions",
        "Unable to parse option 'z_positions' in section '" +
            config.getName() + "'");
    gcode_ = lookupGcodeObj(*printer_);
    if (!gcode_)
        throw ConfigError("gcode object not available");
    probeHelper_ = std::make_unique<ProbePointsHelper>(
        config, [this](const std::vector<ProbeResult>& positions) {
            return probeFinalize(positions);
        });
    probeHelper_->minimumPoints(2);
    zHelper_ = std::make_unique<ZAdjustHelper>(config, zPositions_.size());
    gcode_->registerCommand(
        "Z_TILT_ADJUST", [this](GcodeCommand& gcmd) {
            cmdZTiltAdjust(gcmd);
        },
        false, "Adjust the Z tilt");
}

StatusMap ZTilt::getStatus(double eventtime)
{
    return zStatus_.getStatus(eventtime);
}

void ZTilt::cmdZTiltAdjust(GcodeCommand& gcmd)
{
    zStatus_.reset();
    retryHelper_.start(gcmd);
    auto durable = durableGcmd(*gcode_, gcmd);
    schedule(runGuarded(runProbe(durable), *printer_, *gcode_,
                        gcmd.command()));
}

std::string ZTilt::probeFinalize(const std::vector<ProbeResult>& positions)
{
    printer_->log("Calculating bed tilt with: " +
                  std::format("{}", positions.size()) + " points");
    // Find best fit for: a + b*bed_x + c*bed_y = bed_z
    Matrix eqs, ans;
    for (const auto& pos : positions) {
        eqs.push_back({1., pos.bedX, pos.bedY});
        ans.push_back({pos.bedZ});
    }
    auto res = solveLinearEquations(eqs, ans,
                                    /*allowUnderdetermined=*/true);
    if (!res || (*res).size() < 3 || (*res)[0].empty())
        throwCmdError("Unable to calculate tilt");
    const double zAdjust = (*res)[0][0];
    const double xAdjust = (*res)[1][0];
    const double yAdjust = (*res)[2][0];
    printer_->log(std::format(
        "Calculated bed tilt parameters: x_adjust={:.6f} "
        "y_adjust={:.6f} z_adjust={:.6f}",
        xAdjust, yAdjust, zAdjust));
    std::vector<double> adjustments;
    adjustments.reserve(zPositions_.size());
    for (const auto& [x, y] : zPositions_)
        adjustments.push_back(x * xAdjust + y * yAdjust + zAdjust);
    zHelper_->adjustSteppers(adjustments, probeHelper_->getLiftSpeed());
    std::vector<double> zs;
    zs.reserve(positions.size());
    for (const auto& p : positions)
        zs.push_back(p.bedZ);
    return zStatus_.checkRetryResult(retryHelper_.checkRetry(zs));
}

Task<void> ZTilt::runProbe(std::shared_ptr<GcodeCommand> gcmd)
{
    co_await probeHelper_->startProbe(gcmd);
    co_return;
}

// ---------------------------------------------------------------------------
// quad_gantry_level.py
// ---------------------------------------------------------------------------

QuadGantryLevel::QuadGantryLevel(ConfigWrapper& config)
    : printer_(config.getPrinter()),
      retryHelper_(config, "Possibly Z motor numbering is wrong"),
      zStatus_(*config.getPrinter())
{
    maxAdjust_ = config.getFloatOr("max_adjust", 4., std::nullopt,
                                   std::nullopt, 0., std::nullopt)
                     .value_or(4.);
    horizontalMoveZ_ =
        config.getFloatOr("horizontal_move_z", 5.).value_or(5.);
    gcode_ = lookupGcodeObj(*printer_);
    if (!gcode_)
        throw ConfigError("gcode object not available");
    probeHelper_ = std::make_unique<ProbePointsHelper>(
        config, [this](const std::vector<ProbeResult>& positions) {
            return probeFinalize(positions);
        });
    if (probeHelper_->probePoints().size() != 4)
        throw ConfigError(
            "Need exactly 4 probe points for quad_gantry_level");
    zHelper_ = std::make_unique<ZAdjustHelper>(config, 4);
    gantryCorners_ = parseFloatPairLists(
        config, "gantry_corners",
        "Unable to parse option 'gantry_corners' in section '" +
            config.getName() + "'");
    if (gantryCorners_.size() < 2)
        throw ConfigError(
            "quad_gantry_level requires at least two gantry_corners");
    gcode_->registerCommand(
        "QUAD_GANTRY_LEVEL", [this](GcodeCommand& gcmd) {
            cmdQuadGantryLevel(gcmd);
        },
        false,
        "Conform a moving, twistable gantry to the shape of a stationary "
        "bed");
}

StatusMap QuadGantryLevel::getStatus(double eventtime)
{
    return zStatus_.getStatus(eventtime);
}

void QuadGantryLevel::cmdQuadGantryLevel(GcodeCommand& gcmd)
{
    zStatus_.reset();
    retryHelper_.start(gcmd);
    auto durable = durableGcmd(*gcode_, gcmd);
    schedule(runGuarded(runProbe(durable), *printer_, *gcode_,
                        gcmd.command()));
}

std::pair<double, double> QuadGantryLevel::linefit(
    const std::array<double, 2>& p1, const std::array<double, 2>& p2)
{
    if (p1[1] == p2[1])
        // Straight line
        return {0., p1[1]};
    if (p1[0] == p2[0])
        // Upstream raises ZeroDivisionError here; surface a command
        // error instead of propagating inf/NaN into step generation.
        throwCmdError("quad_gantry_level probe points are degenerate");
    const double m = (p2[1] - p1[1]) / (p2[0] - p1[0]);
    const double b = p1[1] - m * p1[0];
    return {m, b};
}

double QuadGantryLevel::plot(const std::pair<double, double>& f, double x)
{
    return f.first * x + f.second;
}

std::string QuadGantryLevel::probeFinalize(
    const std::vector<ProbeResult>& positions)
{
    if (positions.size() != 4)
        throwCmdError("probe returned unexpected point count");
    // Mirror our perspective so the adjustments make sense
    // from the perspective of the gantry
    std::vector<double> zPositions(positions.size());
    for (size_t i = 0; i < positions.size(); ++i)
        zPositions[i] = horizontalMoveZ_ - positions[i].bedZ;
    std::string pointsMessage = "Gantry-relative probe points:\n";
    {
        std::string joined;
        for (size_t i = 0; i < zPositions.size(); ++i) {
            if (i)
                joined += ' ';
            joined += std::format("{}: {:.6f}", i, zPositions[i]);
        }
        pointsMessage += joined + "\n";
    }
    gcode_->respondInfo(pointsMessage);
    // Calculate slope along X axis between probe point 0 and 3
    const auto slopeXpp03 =
        linefit({positions[0].bedX, zPositions[0]},
                {positions[3].bedX, zPositions[3]});
    // Calculate slope along X axis between probe point 1 and 2
    const auto slopeXpp12 =
        linefit({positions[1].bedX, zPositions[1]},
                {positions[2].bedX, zPositions[2]});
    printer_->log(std::format("quad_gantry_level f1: ({:.6f},{:.6f}) "
                              "f2: ({:.6f},{:.6f})",
                              slopeXpp03.first, slopeXpp03.second,
                              slopeXpp12.first, slopeXpp12.second));
    // Calculate gantry slope along Y axis between stepper 0 and 1
    const auto slopeYs01 = linefit(
        {positions[0].bedY,
         plot(slopeXpp03, gantryCorners_[0][0])},
        {positions[1].bedY,
         plot(slopeXpp12, gantryCorners_[0][0])});
    // Calculate gantry slope along Y axis between stepper 2 and 3
    const auto slopeYs23 = linefit(
        {positions[0].bedY,
         plot(slopeXpp03, gantryCorners_[1][0])},
        {positions[1].bedY,
         plot(slopeXpp12, gantryCorners_[1][0])});
    printer_->log(std::format("quad_gantry_level af: ({:.6f},{:.6f}) "
                              "bf: ({:.6f},{:.6f})",
                              slopeYs01.first, slopeYs01.second,
                              slopeYs23.first, slopeYs23.second));
    // Calculate z height of each stepper
    std::vector<double> zHeight(4);
    zHeight[0] = plot(slopeYs01, gantryCorners_[0][1]);
    zHeight[1] = plot(slopeYs01, gantryCorners_[1][1]);
    zHeight[2] = plot(slopeYs23, gantryCorners_[1][1]);
    zHeight[3] = plot(slopeYs23, gantryCorners_[0][1]);

    static const char* kNames[4] = {"z", "z1", "z2", "z3"};
    std::string apos = "Actuator Positions:\n";
    {
        std::string joined;
        for (size_t i = 0; i < 4; ++i) {
            if (i)
                joined += ' ';
            joined += std::format("{}: {:.6f}", kNames[i], zHeight[i]);
        }
        apos += joined;
    }
    gcode_->respondInfo(apos);

    const double zAve =
        std::accumulate(zHeight.begin(), zHeight.end(), 0.) /
        static_cast<double>(zHeight.size());
    gcode_->respondInfo(std::format("Average: {:.6f}", zAve));
    std::vector<double> zAdjust(4);
    for (size_t i = 0; i < 4; ++i)
        zAdjust[i] = zAve - zHeight[i];

    // A non-finite adjustment (e.g. from degenerate probe geometry)
    // must never reach adjustSteppers — NaN comparisons make the
    // max_adjust check below pass silently and the resulting NaN move
    // queues unbounded step data.  max_element alone is not enough:
    // a NaN entry that is not the running maximum is skipped silently.
    for (double a : zAdjust)
        if (!std::isfinite(a))
            throwCmdError(
                "Aborting quad_gantry_level: non-finite Z adjustment");
    const double adjustMax = *std::max_element(zAdjust.begin(),
                                               zAdjust.end());
    if (adjustMax > maxAdjust_)
        throwCmdError(std::format(
            "Aborting quad_gantry_level required adjustment {:.6f} "
            "is greater than max_adjust {:.6f}",
            adjustMax, maxAdjust_));

    const double speed = probeHelper_->getLiftSpeed();
    zHelper_->adjustSteppers(zAdjust, speed);
    return zStatus_.checkRetryResult(retryHelper_.checkRetry(zPositions));
}

Task<void> QuadGantryLevel::runProbe(std::shared_ptr<GcodeCommand> gcmd)
{
    co_await probeHelper_->startProbe(gcmd);
    co_return;
}

// ---------------------------------------------------------------------------
// skew_correction.py
// ---------------------------------------------------------------------------

double calcSkewFactor(double ac, double bd, double ad)
{
    const double side =
        std::sqrt(2. * ac * ac + 2. * bd * bd - 4. * ad * ad) / 2.;
    const double arg = (ac * ac - side * side - ad * ad) / (2. * side * ad);
    if (arg < -1. || arg > 1.)
        // Upstream math.acos raises ValueError -> internal command error.
        throwCmdError("math domain error");
    return std::tan(std::numbers::pi / 2. - std::acos(arg));
}

PrinterSkew::PrinterSkew(ConfigWrapper& config)
    : printer_(config.getPrinter()), name_(config.getName())
{
    gcode_ = lookupGcodeObj(*printer_);
    if (!gcode_)
        throw ConfigError("gcode object not available");
    loadStorage(config);
    printer_->registerEventHandler(
        "klippy:connect", [this](const EventArgs&) -> StatusValue {
            handleConnect();
            return statusNull();
        });
    gcode_->registerCommand(
        "GET_CURRENT_SKEW", [this](GcodeCommand& gcmd) {
            cmdGetCurrentSkew(gcmd);
        },
        false, "Report current printer skew");
    gcode_->registerCommand(
        "CALC_MEASURED_SKEW", [this](GcodeCommand& gcmd) {
            cmdCalcMeasuredSkew(gcmd);
        },
        false, "Calculate skew from measured print");
    gcode_->registerCommand(
        "SET_SKEW", [this](GcodeCommand& gcmd) { cmdSetSkew(gcmd); },
        false, "Set skew based on lengths of measured object");
    gcode_->registerCommand(
        "SKEW_PROFILE", [this](GcodeCommand& gcmd) {
            cmdSkewProfile(gcmd);
        },
        false, "Profile management for skew_correction");
}

StatusMap PrinterSkew::getStatus(double /*eventtime*/)
{
    StatusMap out;
    out.items["current_profile_name"] =
        statusString(currentProfileName_);
    return out;
}

void PrinterSkew::handleConnect()
{
    auto obj = printer_->lookupObject("gcode_move");
    auto* gcodeMove = dynamic_cast<GCodeMove*>(obj.get());
    if (!gcodeMove)
        throw ConfigError("gcode_move object not available");
    nextTransform_ = gcodeMove->setMoveTransform(this, /*force=*/true);
}

void PrinterSkew::loadStorage(ConfigWrapper& config)
{
    // Upstream config.get_prefix_sections(self.name), minus the primary
    // [skew_correction] section itself.
    for (auto& section : config.getPrefixSections(name_)) {
        const std::string& sname = section.getName();
        if (sname == name_)
            continue;
        const size_t sp = sname.find(' ');
        if (sp == std::string::npos)
            continue; // upstream split(' ',1)[1] would fail here
        const std::string profName = sname.substr(sp + 1);
        skewProfiles_[profName] = {
            section.getFloat("xy_skew"), section.getFloat("xz_skew"),
            section.getFloat("yz_skew")};
    }
}

Coord PrinterSkew::calcSkew(const Coord& pos) const
{
    Coord out = pos;
    const double x = pos.at(0), y = pos.at(1), z = pos.at(2);
    out.at(0) = x - y * xyFactor_ -
                z * (xzFactor_ - (xyFactor_ * yzFactor_));
    out.at(1) = y - z * yzFactor_;
    return out;
}

Coord PrinterSkew::calcUnskew(const Coord& pos) const
{
    Coord out = pos;
    const double x = pos.at(0), y = pos.at(1), z = pos.at(2);
    out.at(0) = x + y * xyFactor_ + z * xzFactor_;
    out.at(1) = y + z * yzFactor_;
    return out;
}

void PrinterSkew::updateSkew(double xyFactor, double xzFactor,
                             double yzFactor)
{
    xyFactor_ = xyFactor;
    xzFactor_ = xzFactor;
    yzFactor_ = yzFactor;
    // Upstream lookup_object('gcode_move') — required.
    auto obj = printer_->lookupObject("gcode_move");
    if (auto* gcodeMove = dynamic_cast<GCodeMove*>(obj.get()))
        gcodeMove->resetLastPosition();
}

void PrinterSkew::move(const Coord& newPos, double speed)
{
    if (!nextTransform_)
        throw ConfigError("gcode_move transform not initialized");
    nextTransform_->move(calcSkew(newPos), speed);
}

Coord PrinterSkew::getPosition() const
{
    if (!nextTransform_)
        throw ConfigError("gcode_move transform not initialized");
    return calcUnskew(nextTransform_->getPosition());
}

void PrinterSkew::cmdGetCurrentSkew(GcodeCommand& gcmd)
{
    static const std::array<std::string, 3> kPlanes = {"XY", "XZ", "YZ"};
    const std::array<double, 3> factors = {xyFactor_, xzFactor_,
                                           yzFactor_};
    std::string out = "Current Printer Skew:";
    for (size_t i = 0; i < 3; ++i) {
        out += '\n' + kPlanes[i];
        out += std::format(" Skew: {:.6f} radians, {:.2f} degrees",
                           factors[i], factors[i] * 180. / std::numbers::pi);
    }
    gcmd.responder()->respondInfo(out);
}

void PrinterSkew::cmdCalcMeasuredSkew(GcodeCommand& gcmd)
{
    // Upstream get_float(name, above=0.) — required, strictly > 0.
    auto getAbove = [&gcmd](const std::string& name) {
        const double v = gcmd.getFloat(name);
        if (!(v > 0.))
            throwCmdError("Error on '" + gcmd.commandLine() + "': " + name +
                          " must be above 0.0");
        return v;
    };
    const double ac = getAbove("AC");
    const double bd = getAbove("BD");
    const double ad = getAbove("AD");
    const double factor = calcSkewFactor(ac, bd, ad);
    gcmd.responder()->respondInfo(
        std::format("Calculated Skew: {:.6f} radians, {:.2f} degrees",
                    factor, factor * 180. / std::numbers::pi));
}

void PrinterSkew::cmdSetSkew(GcodeCommand& gcmd)
{
    if (gcmd.getInt("CLEAR", 0) != 0) {
        updateSkew(0., 0., 0.);
        return;
    }
    static const std::array<std::string, 3> kPlanes = {"XY", "XZ", "YZ"};
    for (const auto& plane : kPlanes) {
        const std::string* lengths = gcmd.params().find(plane);
        if (lengths == nullptr)
            continue;
        // Upstream: lengths.strip().split(",", 2) -> 3 floats.
        std::vector<double> vals;
        bool ok = true;
        {
            std::string s = trimCopy(*lengths);
            size_t pos = 0;
            while (true) {
                const size_t comma = s.find(',', pos);
                std::string part = trimCopy(
                    s.substr(pos, comma == std::string::npos
                                    ? std::string::npos
                                    : comma - pos));
                try
                {
                    vals.push_back(ConfigFile::parseFloat(part));
                }
                catch (...)
                {
                    ok = false;
                    break;
                }
                if (comma == std::string::npos)
                    break;
                pos = comma + 1;
            }
        }
        if (!ok || vals.size() != 3)
            throwCmdError(
                "skew_correction: improperly formatted entry for plane [" +
                plane + "]\n" + gcmd.commandLine());
        const double factor = calcSkewFactor(vals[0], vals[1], vals[2]);
        // Upstream setattr(self, factor, ...) — direct member write, no
        // reset_last_position (unlike _update_skew).
        const std::string attr = plane == "XY"   ? "xy"
                                 : plane == "XZ" ? "xz"
                                                 : "yz";
        if (attr == "xy")
            xyFactor_ = factor;
        else if (attr == "xz")
            xzFactor_ = factor;
        else
            yzFactor_ = factor;
    }
}

void PrinterSkew::cmdSkewProfile(GcodeCommand& gcmd)
{
    auto respond = [&gcmd](const std::string& msg) {
        gcmd.responder()->respondInfo(msg);
    };
    if (const std::string* load = gcmd.params().find("LOAD")) {
        currentProfileName_ = *load;
        const auto it = skewProfiles_.find(*load);
        if (it == skewProfiles_.end()) {
            respond(std::format(
                "skew_correction:  Load failed, unknown profile [{}]",
                *load));
            return;
        }
        updateSkew(it->second[0], it->second[1], it->second[2]);
    }
    else if (const std::string* save = gcmd.params().find("SAVE")) {
        const std::string& name = *save;
        const std::string cfgName = name_ + " " + name;
        if (auto config = printer_->configObject()) {
            config->autosave().set(cfgName, "xy_skew",
                                   pyFloatStr(xyFactor_));
            config->autosave().set(cfgName, "xz_skew",
                                   pyFloatStr(xzFactor_));
            config->autosave().set(cfgName, "yz_skew",
                                   pyFloatStr(yzFactor_));
        }
        // Copy to local storage
        skewProfiles_[name] = {xyFactor_, xzFactor_, yzFactor_};
        respond(std::format(
            "Skew Correction state has been saved to profile [{}]\n"
            "for the current session.  The SAVE_CONFIG command will\n"
            "update the printer config file and restart the printer.",
            name));
    }
    else if (const std::string* remove = gcmd.params().find("REMOVE")) {
        const std::string& name = *remove;
        if (skewProfiles_.count(name)) {
            if (auto config = printer_->configObject())
                config->autosave().removeSection("skew_correction " + name);
            skewProfiles_.erase(name);
            respond(std::format(
                "Profile [{}] removed from storage for this session.\n"
                "The SAVE_CONFIG command will update the printer\n"
                "configuration and restart the printer",
                name));
        }
        else {
            respond(std::format(
                "skew_correction: No profile named [{}] to remove", name));
        }
    }
}

// ---------------------------------------------------------------------------
// Module registration
// ---------------------------------------------------------------------------

void registerBedLevelingModules(ModuleRegistry& registry)
{
    registry.registerModule(
        "bed_tilt", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<BedTilt>(config);
        });
    registry.registerModule(
        "bed_screws", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<BedScrews>(config);
        });
    registry.registerModule(
        "screws_tilt_adjust", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<ScrewsTiltAdjust>(config);
        });
    registry.registerModule(
        "z_tilt", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<ZTilt>(config);
        });
    registry.registerModule(
        "quad_gantry_level", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<QuadGantryLevel>(config);
        });
    registry.registerModule(
        "skew_correction", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<PrinterSkew>(config);
        });
}

} // namespace tether::klipper::host
