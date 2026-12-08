/**
 * @file GenericCartesianKinematics.cpp
 * @brief KLIPPY-060 — klippy/kinematics/generic_cartesian.py port.
 */

#include "tether/klipper/host/kinematics/GenericCartesianKinematics.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <set>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/kinematics/IDEXModes.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/motion/Move.hpp"

namespace tether::klipper::host {
namespace {

using Matrix = std::vector<std::vector<double>>;

// -- mathutil.py ports (same algorithms as ShaperDefs.cpp) -------------------

Matrix matTransp(const Matrix& a)
{
    if (a.empty())
        return {};
    const size_t rows = a[0].size(), cols = a.size();
    Matrix out(rows, std::vector<double>(cols));
    for (size_t i = 0; i < rows; ++i)
        for (size_t j = 0; j < cols; ++j)
            out[i][j] = a[j][i];
    return out;
}

std::optional<Matrix> matMatMul(const Matrix& a, const Matrix& b)
{
    if (a.empty() || b.empty() || a[0].size() != b.size())
        return std::nullopt;
    const Matrix bt = matTransp(b);
    Matrix out(a.size(), std::vector<double>(bt.size(), 0.));
    for (size_t i = 0; i < a.size(); ++i)
        for (size_t j = 0; j < bt.size(); ++j) {
            double s = 0.;
            for (size_t k = 0; k < a[i].size(); ++k)
                s += a[i][k] * bt[j][k];
            out[i][j] = s;
        }
    return out;
}

Matrix matMulTransp(const Matrix& a)
{
    const size_t n = a.size();
    if (n == 0)
        return {};
    Matrix res(n);
    for (size_t i = 0; i < n; ++i) {
        res[i].resize(i + 1, 0.);
        for (size_t j = 0; j <= i; ++j) {
            double s = 0.;
            for (size_t k = 0; k < a[i].size(); ++k)
                s += a[i][k] * a[j][k];
            res[i][j] = s;
        }
    }
    for (size_t i = 0; i < n; ++i)
        for (size_t j = i + 1; j < n; ++j)
            res[i].push_back(res[j][i]);
    return res;
}

std::optional<Matrix> gaussianSolve(Matrix a, Matrix res,
                                    bool allowUnderdetermined = false)
{
    const size_t rowsM = a.size();
    if (rowsM == 0)
        return res;
    for (size_t ii = rowsM; ii-- > 0;) {
        size_t j = 0;
        double best = -1.;
        for (size_t k = 0; k <= ii; ++k) {
            const double v = std::fabs(a[k][ii]);
            if (v > best) {
                best = v;
                j = k;
            }
        }
        if (ii != j) {
            std::swap(a[ii], a[j]);
            std::swap(res[ii], res[j]);
        }
        std::vector<double>& m_i = a[ii];
        double recipr;
        if (std::fabs(m_i[ii]) < 1e-10) {
            if (!allowUnderdetermined)
                return std::nullopt;
            recipr = 0.;
        } else {
            recipr = 1. / m_i[ii];
        }
        const size_t keep = ii;
        for (size_t k = 0; k < keep; ++k)
            m_i[k] *= recipr;
        for (size_t k = 0; k < res[ii].size(); ++k)
            res[ii][k] *= recipr;
        for (size_t jj = 0; jj < ii; ++jj) {
            const double c = a[jj][ii];
            for (size_t k = 0; k < keep; ++k)
                a[jj][k] -= c * m_i[k];
            for (size_t k = 0; k < res[jj].size(); ++k)
                res[jj][k] -= c * res[ii][k];
        }
    }
    Matrix rest = matTransp(res);
    if (rest.empty())
        return res;
    const size_t ncols = rest[0].size();
    for (auto& rest_k : rest)
        for (size_t i = 1; i < rowsM && i < ncols; ++i) {
            double s = 0.;
            for (size_t k = 0; k < i; ++k)
                s += a[i][k] * rest_k[k];
            rest_k[i] -= s;
        }
    return matTransp(rest);
}

/// mathutil.pseudo_inverse: mt = transp(m); mtm = mt*mt^T; solve(mtm, mt).
std::optional<Matrix> pseudoInverse(const Matrix& m)
{
    const Matrix mt = matTransp(m);
    const Matrix mtm = matMulTransp(mt);
    return gaussianSolve(mtm, mt);
}

/// mathutil.matrix_dot on two length-3 rows.
double matrixDot(const std::array<double, 3>& a,
                 const std::array<double, 3>& b)
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

/// Upstream itertools.product(*zip(pcs, dcs)) — every combination
/// picking one element from each (pc, dc) pair.
std::vector<std::vector<GenericCarriage*>> carriageCombos(
    const std::vector<GenericCarriage*>& pcs,
    const std::vector<GenericCarriage*>& dcs)
{
    std::vector<std::vector<GenericCarriage*>> combos(1);
    for (size_t i = 0; i < pcs.size(); ++i) {
        std::vector<std::vector<GenericCarriage*>> next;
        for (const auto& combo : combos) {
            for (GenericCarriage* c : {pcs[i], dcs[i]}) {
                auto extended = combo;
                extended.push_back(c);
                next.push_back(std::move(extended));
            }
        }
        combos = std::move(next);
    }
    return combos;
}

/// Upstream config.get_name().split()[-1] for section names.
std::string lastSectionToken(const std::string& section)
{
    const auto pos = section.find_last_of(" \t");
    return pos == std::string::npos ? section : section.substr(pos + 1);
}

/// Upstream printer.lookup_object('dual_carriage') — raises when absent.
DualCarriages* lookupDcModule(Printer* printer)
{
    auto obj = printer->lookupObject("dual_carriage");
    auto* dc = dynamic_cast<DualCarriages*>(obj.get());
    if (dc == nullptr)
        throw ConfigError("dual_carriage object has unexpected type");
    return dc;
}

std::string lowerStr(std::string s)
{
    for (auto& c : s)
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

} // namespace

// ---------------------------------------------------------------------------
// GenericMainCarriage (upstream generic_cartesian.MainCarriage)
// ---------------------------------------------------------------------------

GenericMainCarriage::GenericMainCarriage(ConfigWrapper& config)
    : rail_(std::make_shared<GenericPrinterRail>(config))
    , printer_(config.getPrinter())
{
    const std::string carriageName = rail_->getName(true);
    static const std::vector<std::pair<std::string, std::string>>
        validAxes = {{"x", "x"}, {"y", "y"}, {"z", "z"}};
    const bool namedAxis =
        carriageName == "x" || carriageName == "y" ||
        carriageName == "z";
    // Upstream: getchoice('axis', VALID_AXES, carriage_name) when the
    // carriage is named after an axis, else getchoice('axis', VALID_AXES).
    std::string axisName;
    if (namedAxis)
        axisName = config.getChoiceOr("axis", validAxes,
                           std::optional<std::string>(carriageName))
                       .value_or(carriageName);
    else
        axisName = config.getChoice("axis", validAxes);
    axisName_ = axisName;
    axis_ = axisName[0] - 'x';
}

std::string GenericMainCarriage::getName() const
{
    return rail_->getName(true);
}

void GenericMainCarriage::addStepper(KinematicStepper& kinStepper)
{
    rail_->addStepper(kinStepper.stepperPtr());
}

bool GenericMainCarriage::isActive()
{
    if (dualCarriage_ == nullptr)
        return true;
    DualCarriages* dcModule = lookupDcModule(printer_);
    return dcModule->isActive(rail_.get());
}

// ---------------------------------------------------------------------------
// GenericExtraCarriage (upstream generic_cartesian.ExtraCarriage)
// ---------------------------------------------------------------------------

GenericExtraCarriage::GenericExtraCarriage(
    ConfigWrapper& config,
    const std::map<std::string, GenericCarriage*>& carriages)
{
    name_ = lastSectionToken(config.getName());
    // Upstream getchoice('primary_carriage', carriages) — returns the
    // mapped carriage object.
    std::vector<std::pair<std::string, GenericCarriage*>> choices;
    for (const auto& [cname, c] : carriages)
        choices.emplace_back(cname, c);
    primaryCarriage_ = config.getChoice("primary_carriage", choices);
    endstopPin_ = config.get("endstop_pin");
}

void GenericExtraCarriage::addStepper(KinematicStepper& kinStepper)
{
    primaryCarriage_->getRail()->addStepper(
        kinStepper.stepperPtr(), endstopPin_, name_);
}

// ---------------------------------------------------------------------------
// GenericDualCarriage (upstream generic_cartesian.DualCarriage)
// ---------------------------------------------------------------------------

GenericDualCarriage::GenericDualCarriage(ConfigWrapper& config)
    : rail_(std::make_shared<GenericPrinterRail>(config))
    , printer_(config.getPrinter())
{
    primaryCarriageName_ = config.getOr("primary_carriage", std::nullopt);
    static const std::vector<std::pair<std::string, std::string>>
        validAxes = {{"x", "x"}, {"y", "y"}, {"z", "z"}};
    if (!primaryCarriageName_.has_value()) {
        axisName_ = config.getChoice("axis", validAxes);
        axis_ = (*axisName_)[0] - 'x';
        safeDist_ = std::nullopt;
    } else {
        // Upstream getchoice('axis', VALID_AXES + [None], None): absent
        // -> None (valid); present -> must be x/y/z.
        if (config.fileconfig()->hasOption(config.getName(), "axis"))
            axisName_ = config.getChoice("axis", validAxes);
        else
            axisName_ = std::nullopt;
        safeDist_ = config.getFloatOr("safe_distance", std::nullopt, 0.);
    }
}

std::string GenericDualCarriage::getName() const
{
    return rail_->getName(true);
}

void GenericDualCarriage::addStepper(KinematicStepper& kinStepper)
{
    rail_->addStepper(kinStepper.stepperPtr());
}

bool GenericDualCarriage::isActive()
{
    DualCarriages* dcModule = lookupDcModule(printer_);
    return dcModule->isActive(rail_.get());
}

void GenericDualCarriage::resolvePrimaryCarriage(
    const std::map<std::string, GenericCarriage*>& carriages)
{
    if (!primaryCarriageName_.has_value())
        return;
    auto it = carriages.find(*primaryCarriageName_);
    if (it == carriages.end())
        throw ConfigError("primary_carriage = '" +
                          *primaryCarriageName_ + "' for '" + getName() +
                          "' is not a valid choice");
    primaryCarriage_ = it->second;
    // axis_name = self.axis_name or primary_carriage.axis_name
    std::string axisName =
        axisName_.has_value()
            ? *axisName_
            : std::string(1, static_cast<char>(
                  'x' + primaryCarriage_->getAxis()));
    if (axisName[0] - 'x' != primaryCarriage_->getAxis())
        throw ConfigError(
            "Mismatching axes between carriage '" +
            primaryCarriage_->getName() + "' (axis=" +
            std::string(1, static_cast<char>(
                'x' + primaryCarriage_->getAxis())) +
            ") and dual_carriage '" +
            getName() + "' (axis=" + axisName + ")");
    axis_ = axisName[0] - 'x';
    if (primaryCarriage_->getDualCarriage() != nullptr)
        throw ConfigError(
            "Multiple dual carriages ('" +
            primaryCarriage_->getDualCarriage()->getName() + "', '" +
            getName() + "') for carriage '" +
            primaryCarriage_->getName() + "'");
    // Upstream primary_carriage.set_dual_carriage(self)
    if (auto* main = dynamic_cast<GenericMainCarriage*>(primaryCarriage_))
        main->setDualCarriage(this);
    axis_ = primaryCarriage_->getAxis();
    if (axis_ > 1)
        throw ConfigError("Invalid axis '" +
                          std::string(1, static_cast<char>('x' + axis_)) +
                          "' for dual_carriage '" + getName() + "'");
}

// ---------------------------------------------------------------------------
// GenericCartesianKinematics
// ---------------------------------------------------------------------------

GenericCartesianKinematics::GenericCartesianKinematics(
    ToolHead& toolhead, ConfigWrapper& config)
    : toolhead_(&toolhead)
    , printer_(config.getPrinter())
{
    loadKinematics(config);
    for (auto* s : getSteppers())
        s->setTrapq(toolhead_->getTrapq());
    if (!dcCarriages_.empty()) {
        // Upstream dc_axes / pcs / dcs / rails / axes / safe_dist setup.
        std::set<int> dcAxes;
        for (auto* dc : dcCarriages_)
            dcAxes.insert(dc->getAxis());
        std::vector<GenericCarriage*> pcs, dcs;
        std::vector<GenericPrinterRail*> primaryRails, dualRails;
        std::vector<int> axes;
        std::vector<std::optional<double>> safeDist;
        for (auto* pc : primaryCarriages_) {
            if (!dcAxes.count(pc->getAxis()))
                continue;
            pcs.push_back(pc);
            dcs.push_back(pc->getDualCarriage());
        }
        for (auto* dc : dcCarriages_) {
            if (dc->getPrimaryCarriage() != nullptr)
                continue;
            pcs.push_back(dc);
            dcs.push_back(dc->getDualCarriage());
        }
        for (size_t i = 0; i < pcs.size(); ++i) {
            primaryRails.push_back(pcs[i]->getRail());
            dualRails.push_back(dcs[i] ? dcs[i]->getRail() : nullptr);
            axes.push_back(pcs[i]->getAxis());
            safeDist.push_back(dcs[i] ? dcs[i]->getSafeDist()
                                      : std::nullopt);
        }
        dcModule_ = DualCarriages::create(*printer_, primaryRails,
                                          dualRails, axes, safeDist);
        // Activate every primary/dual combination and verify the
        // kinematics stays solvable (upstream itertools.product loop).
        const Coord zeroPos{0., 0., 0.};
        for (const auto& combo : carriageCombos(pcs, dcs)) {
            for (auto* c : combo) {
                if (c == nullptr)
                    continue;
                auto* wrapper =
                    dcModule_->getDcRailWrapper(c->getRail());
                if (wrapper == nullptr)
                    throw ConfigError(
                        "dual_carriage rail not found for carriage '" +
                        c->getName() + "'");
                wrapper->activate(kDcPrimary, zeroPos);
                GenericCarriage* dc = c->getDualCarriage();
                if (dc != nullptr) {
                    auto* dcWrapper =
                        dcModule_->getDcRailWrapper(dc->getRail());
                    if (dcWrapper == nullptr)
                        throw ConfigError(
                            "dual_carriage rail not found for carriage '" +
                            dc->getName() + "'");
                    dcWrapper->inactivate(zeroPos);
                }
            }
            checkKinematics([](const std::string& msg) {
                throw ConfigError(msg);
            });
        }
        for (auto* dc : dcCarriages_)
            dcModule_->getDcRailWrapper(dc->getRail())->inactivate(zeroPos);
        for (auto* pc : primaryCarriages_) {
            if (!dcAxes.count(pc->getAxis()))
                continue;
            dcModule_->getDcRailWrapper(pc->getRail())
                ->activate(kDcPrimary, zeroPos);
        }
    } else {
        checkKinematics([](const std::string& msg) {
            throw ConfigError(msg);
        });
    }
    // Setup boundary checks
    const auto [maxVelocity, maxAccel] = toolhead_->getMaxVelocity();
    maxZVelocity_ = config.getFloatOr(
                        "max_z_velocity", maxVelocity, std::nullopt,
                        maxVelocity, 0., std::nullopt, true)
                        .value();
    maxZAccel_ = config.getFloatOr("max_z_accel", maxAccel, std::nullopt,
                                   maxAccel, 0., std::nullopt, true)
                     .value();
    // Register gcode commands
    auto gcode = dynamic_cast<GcodeDispatch*>(
        printer_->lookupObject("gcode").get());
    if (gcode == nullptr)
        throw ConfigError("gcode object not available");
    gcode->registerCommand(
        "SET_STEPPER_CARRIAGES",
        [this](GcodeCommand& gcmd) { cmdSetStepperCarriages(gcmd); },
        false, "Set stepper carriages");
}

void GenericCartesianKinematics::loadKinematics(ConfigWrapper& config)
{
    // -- primary carriages -------------------------------------------------
    std::vector<std::unique_ptr<GenericMainCarriage>> mains;
    for (ConfigWrapper mcconfig : config.getPrefixSections("carriage "))
        mains.push_back(
            std::make_unique<GenericMainCarriage>(mcconfig));
    for (int axis = 0; axis < 3; ++axis) {
        std::vector<std::string> dups;
        for (auto& pc : mains)
            if (pc->getAxis() == axis)
                dups.push_back(pc->getName());
        if (dups.size() > 1) {
            std::string joined;
            for (size_t i = 0; i < dups.size(); ++i) {
                if (i)
                    joined += ", ";
                joined += dups[i];
            }
            throw ConfigError("Axis '" + std::string(1, static_cast<char>('x' + axis)) +
                              "' is set for multiple primary carriages (" +
                              joined + ")");
        } else if (dups.empty()) {
            throw ConfigError("No carriage defined for axis '" +
                              std::string(1, static_cast<char>('x' + axis)) + "'");
        }
    }
    // -- dual carriages ------------------------------------------------------
    std::vector<std::unique_ptr<GenericDualCarriage>> dcs;
    for (ConfigWrapper dcconfig :
         config.getPrefixSections("dual_carriage "))
        dcs.push_back(
            std::make_unique<GenericDualCarriage>(dcconfig));
    // -- carriage namespace (primary + dual) --------------------------------
    // Upstream `carriages` is an insertion-ordered dict (primary carriages
    // in config order, then dual carriages); iteration order matters for
    // set_position/_get_kinematics_coeffs, so keep an ordered list plus a
    // name lookup map.
    std::map<std::string, GenericCarriage*> carriages;
    std::vector<GenericCarriage*> orderedCarriages;
    auto registerCarriage = [&](GenericCarriage* c) {
        const std::string name = c->getName();
        if (carriages.count(name))
            throw ConfigError("Redefinition of carriage " + name);
        carriages[name] = c;
        orderedCarriages.push_back(c);
    };
    for (auto& pc : mains)
        registerCarriage(pc.get());
    for (auto& dc : dcs)
        registerCarriage(dc.get());
    for (auto& dc : dcs)
        dc->resolvePrimaryCarriage(carriages);
    // self.carriages = primary + dual (upstream dict snapshot before
    // extra carriages are added).
    carriages_ = orderedCarriages;
    // -- extra carriages -----------------------------------------------------
    for (ConfigWrapper ecconfig :
         config.getPrefixSections("extra_carriage ")) {
        auto ec = std::make_unique<GenericExtraCarriage>(ecconfig,
                                                         carriages);
        const std::string name = ec->getName();
        if (carriages.count(name))
            throw ConfigError("Redefinition of carriage " + name);
        carriages[name] = ec.get();
        orderedCarriages.push_back(ec.get());
        carriageStorage_.push_back(std::move(ec));
    }
    // Keep owning storage for mains/dcs too.
    for (auto& pc : mains) {
        primaryCarriages_.push_back(pc.get());
        carriageStorage_.push_back(std::move(pc));
    }
    for (auto& dc : dcs) {
        dcCarriages_.push_back(dc.get());
        carriageStorage_.push_back(std::move(dc));
    }
    allCarriages_ = carriages;
    allCarriagesOrdered_ = orderedCarriages;
    // -- steppers -------------------------------------------------------------
    loadSteppers(config);
    checkCarriagesReferences();
    checkMultiMcuHoming();
}

void GenericCartesianKinematics::loadSteppers(ConfigWrapper& config)
{
    for (ConfigWrapper sconfig : config.getPrefixSections("stepper "))
        kinSteppers_.push_back(std::make_unique<KinematicStepper>(
            sconfig, allCarriages_));
}

void GenericCartesianKinematics::checkCarriagesReferences()
{
    // Upstream: every configured carriage must be referenced by some
    // stepper's 'carriages' specification.
    auto remaining = allCarriages_;
    for (const auto& ks : kinSteppers_)
        for (auto* c : ks->getCarriages())
            remaining.erase(c->getName());
    if (!remaining.empty()) {
        std::string names;
        bool first = true;
        for (auto* c : allCarriagesOrdered_) {
            if (!remaining.count(c->getName()))
                continue;
            if (!first)
                names += ", ";
            names += c->getName();
            first = false;
        }
        throw ConfigError("Carriage(s) " + names +
                          " must be referenced by some stepper(s)");
    }
}

void GenericCartesianKinematics::checkMultiMcuHoming()
{
    // Upstream _check_multi_mcu_homing over self.carriages (primary+dual).
    for (auto* carriage : carriages_) {
        for (const auto& [endstop, esName] :
             carriage->getRail()->getEndstops()) {
            std::set<const Mcu*> stepperMcus;
            for (auto* s : endstop->getSteppers()) {
                // Only steppers that belong to this carriage's rail.
                auto railSteppers = carriage->getRail()->getSteppers();
                if (std::find(railSteppers.begin(), railSteppers.end(),
                              s) == railSteppers.end())
                    continue;
                stepperMcus.insert(s->getMcu());
            }
            if (stepperMcus.size() > 1)
                throw ConfigError(
                    "Multi-mcu homing not supported on multi-mcu shared "
                    "carriage " +
                    esName);
        }
    }
}

std::vector<MCUStepper*>
GenericCartesianKinematics::getSteppers() const
{
    std::vector<MCUStepper*> out;
    for (const auto& ks : kinSteppers_)
        out.push_back(ks->getStepper());
    return out;
}

std::pair<std::vector<std::array<double, 3>>, std::vector<double>>
GenericCartesianKinematics::getKinematicsCoeffs() const
{
    // Upstream _get_kinematics_coeffs.
    std::map<std::string, std::array<double, 3>> matr;
    std::map<std::string, std::array<double, 3>> offs;
    for (const auto& ks : kinSteppers_) {
        matr[ks->getName()] = ks->getKinCoeffs();
        offs[ks->getName()] = {0., 0., 0.};
    }
    if (dcModule_ == nullptr) {
        std::vector<std::array<double, 3>> rows;
        std::vector<double> offRows(kinSteppers_.size(), 0.);
        for (const auto& ks : kinSteppers_)
            rows.push_back(matr[ks->getName()]);
        return {rows, offRows};
    }
    const std::vector<int>& dcAxes = dcModule_->getAxes();
    // orig_matr = deepcopy(matr)
    auto origMatr = matr;
    for (auto* c : carriages_) {
        const int axis = c->getAxis();
        if (std::find(dcAxes.begin(), dcAxes.end(), axis) ==
            dcAxes.end())
            continue;
        const auto [m, o] = dcModule_->getTransform(c->getRail());
        for (auto* s : c->getRail()->getSteppers()) {
            matr[s->getName()][axis] *= m;
            offs[s->getName()][axis] += o;
        }
    }
    std::vector<std::array<double, 3>> rows;
    std::vector<double> offRows;
    for (const auto& ks : kinSteppers_) {
        const std::string& name = ks->getName();
        rows.push_back(matr[name]);
        offRows.push_back(matrixDot(origMatr[name], offs[name]));
    }
    return {rows, offRows};
}

void GenericCartesianKinematics::checkKinematics(
    const KinReportError& reportError) const
{
    // Upstream _check_kinematics: mtm = mat_transp(matr) * matr must be
    // nonsingular for independent axis motion.
    const auto [matr, offs] = getKinematicsCoeffs();
    (void)offs;
    Matrix m(matr.size());
    for (size_t i = 0; i < matr.size(); ++i)
        m[i] = {matr[i][0], matr[i][1], matr[i][2]};
    const Matrix mt = matTransp(m);
    auto mtm = matMatMul(mt, m);
    if (!mtm)
        reportError(
            "Verify configured stepper(s) and their 'carriages' "
            "specifications, the current configuration does not allow "
            "independent movements of all printer axes.");
    Matrix rhs(mtm->size());
    for (auto& r : rhs)
        r = {};
    if (!gaussianSolve(*mtm, std::move(rhs)))
        reportError(
            "Verify configured stepper(s) and their 'carriages' "
            "specifications, the current configuration does not allow "
            "independent movements of all printer axes.");
}

Coord GenericCartesianKinematics::calcPosition(
    const StepperPositions& stepperPositions)
{
    // Upstream calc_position: pos = (spos - offs) * pinv^T.
    const auto [matr, offs] = getKinematicsCoeffs();
    const size_t n = kinSteppers_.size();
    std::vector<double> diff(n);
    for (size_t i = 0; i < n; ++i) {
        const double sp =
            stepperPositions.at(kinSteppers_[i]->getName());
        diff[i] = sp - offs[i];
    }
    Matrix m(n);
    for (size_t i = 0; i < n; ++i)
        m[i] = {matr[i][0], matr[i][1], matr[i][2]};
    auto pinv = pseudoInverse(m);
    Coord pos(3, 0.);
    if (pinv) {
        // pinv is 3 x n; pos[j] = sum_i diff[i] * pinv[j][i]
        for (size_t j = 0; j < 3; ++j) {
            double s = 0.;
            for (size_t i = 0; i < n; ++i)
                s += diff[i] * (*pinv)[j][i];
            pos[j] = s;
        }
        // Upstream sets pos[i] = None for all-zero pinv rows; the Coord
        // port has no null entries — NaN marks "not determined".
        for (size_t j = 0; j < 3; ++j) {
            bool any = false;
            for (size_t i = 0; i < n; ++i)
                any = any || (*pinv)[j][i] != 0.;
            if (!any)
                pos[j] = std::numeric_limits<double>::quiet_NaN();
        }
    } else {
        // Degenerate kinematics — leave zeros (upstream would produce
        // None entries via the empty pinv path; unreachable after
        // _check_kinematics).
    }
    return pos;
}

void GenericCartesianKinematics::updateLimits(
    int axis, std::pair<double, double> range)
{
    if (axis < 0 || axis > 2)
        return;
    auto& [l, h] = limits_[axis];
    if (l <= h)
        limits_[axis] = range;
}

void GenericCartesianKinematics::setPosition(const Coord& newPos,
                                             const std::string& homingAxes)
{
    for (auto& ks : kinSteppers_)
        ks->setPosition(newPos);
    for (char axisName : homingAxes) {
        const auto axisIt = std::string("xyz").find(axisName);
        if (axisIt == std::string::npos)
            continue;
        const int axis = static_cast<int>(axisIt);
        for (auto* c : carriages_) {
            if (c->getAxis() == axis && c->isActive()) {
                limits_[axis] = c->getRail()->getRange();
                break;
            }
        }
    }
}

void GenericCartesianKinematics::clearHomingState(
    const std::string& clearAxes)
{
    for (int axis = 0; axis < 3; ++axis) {
        if (clearAxes.find("xyz"[axis]) != std::string::npos)
            limits_[axis] = {1.0, -1.0};
    }
}

Task<void> GenericCartesianKinematics::homeAxis(
    HomingState& homingState, int axis, GenericPrinterRail* rail)
{
    // Determine movement
    const auto [positionMin, positionMax] = rail->getRange();
    const HomingInfo hi = rail->getHomingInfo();
    std::vector<std::optional<double>> homePos(4), forcePos(4);
    homePos[axis] = hi.positionEndstop;
    forcePos = homePos;
    if (hi.positiveDir)
        forcePos[axis] =
            hi.positionEndstop - 1.5 * (hi.positionEndstop - positionMin);
    else
        forcePos[axis] =
            hi.positionEndstop + 1.5 * (positionMax - hi.positionEndstop);
    // Perform homing
    co_await homingState.homeRails({rail}, forcePos, homePos);
    co_return;
}

Task<void> GenericCartesianKinematics::home(HomingState& homingState)
{
    // Upstream: self._check_kinematics(self.printer.command_error)
    checkKinematics([](const std::string& msg) {
        throw CommandError(msg);
    });
    // primary_carriages = {c.get_axis(): c for c in primary_carriages}
    std::map<int, GenericMainCarriage*> primaryByAxis;
    for (auto* pc : primaryCarriages_)
        primaryByAxis[pc->getAxis()] = pc;
    for (int axis : homingState.getAxes()) {
        if (axis < 0 || axis > 2)
            continue;
        if (dcModule_ != nullptr &&
            std::find(dcModule_->getAxes().begin(),
                      dcModule_->getAxes().end(),
                      axis) != dcModule_->getAxes().end()) {
            co_await dcModule_->home(homingState, axis);
        } else {
            auto it = primaryByAxis.find(axis);
            if (it == primaryByAxis.end())
                continue;
            co_await homeAxis(homingState, axis, it->second->getRail());
        }
    }
    co_return;
}

void GenericCartesianKinematics::checkEndstops(const motion::Move& move)
{
    for (int i = 0; i < 3; ++i) {
        if (move.axesD[i] != 0. &&
            (move.endPos[i] < limits_[i].first ||
             move.endPos[i] > limits_[i].second)) {
            if (limits_[i].first > limits_[i].second)
                move.moveError("Must home axis first");
            move.moveError();
        }
    }
}

void GenericCartesianKinematics::checkMove(motion::Move& move)
{
    const auto& [l0, h0] = limits_[0];
    const auto& [l1, h1] = limits_[1];
    if (move.endPos[0] < l0 || move.endPos[0] > h0 ||
        move.endPos[1] < l1 || move.endPos[1] > h1) {
        checkEndstops(move);
    }
    if (move.axesD[2] == 0.) {
        // Normal XY move - use defaults
        return;
    }
    // Move with Z - update velocity and accel for slower Z axis
    checkEndstops(move);
    const double zRatio = move.moveD / std::abs(move.axesD[2]);
    move.limitSpeed(maxZVelocity_ * zRatio, maxZAccel_ * zRatio);
}

StatusMap GenericCartesianKinematics::getStatus(double /*eventtime*/)
{
    StatusMap res;
    std::string homedAxes;
    for (int i = 0; i < 3; ++i)
        if (limits_[i].first <= limits_[i].second)
            homedAxes += "xyz"[i];
    res.items["homed_axes"] = statusString(homedAxes);
    // Upstream ranges: per-axis min of position_min / max of
    // position_max across all carriages (primary + dual) on that axis.
    Coord axesMin(3, 0.), axesMax(3, 0.);
    for (int axis = 0; axis < 3; ++axis) {
        double lo = std::numeric_limits<double>::max();
        double hi = std::numeric_limits<double>::lowest();
        for (auto* c : carriages_) {
            if (c->getAxis() != axis)
                continue;
            const auto [rlo, rhi] = c->getRail()->getRange();
            lo = std::min(lo, rlo);
            hi = std::max(hi, rhi);
        }
        axesMin[axis] = lo;
        axesMax[axis] = hi;
    }
    StatusList mins, maxs;
    for (double v : axesMin)
        mins.items.push_back(statusDouble(v));
    for (double v : axesMax)
        maxs.items.push_back(statusDouble(v));
    res.items["axis_minimum"] = statusArray(std::move(mins));
    res.items["axis_maximum"] = statusArray(std::move(maxs));
    return res;
}

void GenericCartesianKinematics::cmdSetStepperCarriages(
    GcodeCommand& gcmd)
{
    ToolHead* toolhead = dynamic_cast<ToolHead*>(
        printer_->lookupObject("toolhead").get());
    if (toolhead == nullptr)
        throw CommandError("toolhead object not available");
    toolhead->flushStepGeneration();
    const std::string stepperName = gcmd.get("STEPPER");
    KinematicStepper* stepper = nullptr;
    int matches = 0;
    for (auto& ks : kinSteppers_) {
        if (ks->getName() == stepperName ||
            ks->getName(true) == stepperName) {
            stepper = ks.get();
            ++matches;
        }
    }
    if (matches != 1)
        throw CommandError("Invalid STEPPER '" + stepperName +
                           "' specified");
    const std::string carriagesStr =
        lowerStr(gcmd.get("CARRIAGES"));
    const bool validate = gcmd.getInt("DISABLE_CHECKS", 0) == 0;
    const auto oldCarriages = stepper->getCarriages();
    const auto oldKinCoeffs = stepper->getKinCoeffs();
    const KinReportError reportError = [](const std::string& msg) {
        throw CommandError(msg);
    };
    stepper->updateCarriages(carriagesStr, allCarriages_, reportError);
    const auto& newCarriages = stepper->getCarriages();
    if (newCarriages != oldCarriages) {
        stepper->updateKinCoeffs(oldKinCoeffs);
        throw CommandError(
            "SET_STEPPER_CARRIAGES cannot add or remove carriages that "
            "the stepper controls");
    }
    const Coord pos = toolhead->getPosition();
    stepper->setPosition(pos);
    if (!validate)
        return;
    if (dcModule_) {
        const auto dcState = dcModule_->saveDualCarriageState();
        // Upstream pcs = [dc.get_dual_carriage() for dc in dc_carriages]
        std::vector<GenericCarriage*> pcs, dcs;
        for (auto* dc : dcCarriages_) {
            pcs.push_back(dc->getDualCarriage());
            dcs.push_back(dc);
        }
        for (const auto& combo : carriageCombos(pcs, dcs)) {
            for (auto* c : combo) {
                if (c == nullptr)
                    continue;
                auto* wrapper =
                    dcModule_->getDcRailWrapper(c->getRail());
                if (wrapper == nullptr)
                    throw CommandError(
                        "dual_carriage rail not found for carriage '" +
                        c->getName() + "'");
                wrapper->activate(kDcPrimary, pos);
                GenericCarriage* dc = c->getDualCarriage();
                if (dc == nullptr)
                    continue;
                auto* dcWrapper =
                    dcModule_->getDcRailWrapper(dc->getRail());
                if (dcWrapper == nullptr)
                    throw CommandError(
                        "dual_carriage rail not found for carriage '" +
                        dc->getName() + "'");
                dcWrapper->inactivate(pos);
            }
            checkKinematics(reportError);
        }
        dcModule_->restoreDualCarriageState(dcState, false, 0.);
    } else {
        checkKinematics(reportError);
    }
}

std::unique_ptr<Kinematics> loadGenericCartesianKinematics(
    ToolHead& toolhead, ConfigWrapper& config)
{
    return std::make_unique<GenericCartesianKinematics>(toolhead, config);
}

} // namespace tether::klipper::host
