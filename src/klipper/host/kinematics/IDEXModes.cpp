/**
 * @file IDEXModes.cpp
 * @brief KLIPPY-060 — klippy/kinematics/idex_modes.py port.
 */

#include "tether/klipper/host/kinematics/IDEXModes.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <set>
#include <stdexcept>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/kinematics/KinStepperKinematics.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/motion/Move.hpp"

namespace tether::klipper::host {
namespace {

/// Upstream ENC_AXES = [b'x', b'y'] — axis index -> transform axis char.
constexpr char kEncAxisChar(int axis) { return axis == 0 ? 'x' : 'y'; }

ToolHead* lookupToolHead(Printer* printer)
{
    return dynamic_cast<ToolHead*>(
        printer->lookupObject("toolhead").get());
}

std::string upper(std::string s)
{
    for (auto& c : s)
        c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    return s;
}

/// Extract a string StatusValue (homed_axes) — returns "" when absent
/// or not a string.
std::string statusStringOf(const StatusMap& st, const std::string& key)
{
    auto it = st.items.find(key);
    if (it == st.items.end())
        return "";
    if (const auto* s = std::get_if<std::string>(&it->second.data))
        return *s;
    return "";
}

std::vector<std::optional<double>> toOptionalVec(const Coord& c)
{
    std::vector<std::optional<double>> out(c.size());
    for (size_t i = 0; i < c.size(); ++i)
        out[i] = c[i];
    return out;
}

} // namespace

// ---------------------------------------------------------------------------
// DualCarriagesRail (upstream idex_modes.DualCarriagesRail)
// ---------------------------------------------------------------------------

DualCarriagesRail::DualCarriagesRail(
    Printer& printer, GenericPrinterRail* rail,
    GenericPrinterRail* dualRail, int axis,
    std::optional<double> safeDist, bool active)
    : printer_(&printer)
    , rail_(rail)
    , dualRail_(dualRail)
    , axis_(axis)
    , safeDist_(safeDist)
    , mode_(active ? kDcPrimary : kDcInactive)
    , offset_(0.)
    , scale_(active ? 1. : 0.)
{
    // Upstream captures the *current* (dual-carriage-wrapped) stepper
    // kinematics — _init_steppers runs before rail construction.
    for (auto* s : rail_->getSteppers())
        sks_.push_back(s->getStepperKinematics());
}

void DualCarriagesRail::applyTransform()
{
    for (auto* sk : sks_)
        kinematics::dualCarriageSetTransform(sk, kEncAxisChar(axis_),
                                             scale_, offset_);
    printer_->sendEvent("dual_carriage:update_kinematics");
}

void DualCarriagesRail::activate(
    const std::string& mode, const Coord& position,
    const std::optional<Coord>& oldPosition)
{
    const Coord& ref = oldPosition ? *oldPosition : position;
    const double oldAxisPosition = getAxisPosition(ref);
    scale_ = (mode == kDcMirror) ? -1. : 1.;
    offset_ = oldAxisPosition - position[axis_] * scale_;
    applyTransform();
    mode_ = mode;
}

void DualCarriagesRail::inactivate(const Coord& position)
{
    offset_ = getAxisPosition(position);
    scale_ = 0.;
    applyTransform();
    mode_ = kDcInactive;
}

void DualCarriagesRail::overrideAxisScaling(double newScale,
                                            const Coord& position)
{
    const double oldAxisPosition = getAxisPosition(position);
    scale_ = std::copysign(newScale, scale_);
    offset_ = oldAxisPosition - position[axis_] * scale_;
    applyTransform();
}

// ---------------------------------------------------------------------------
// DualCarriages (upstream idex_modes.DualCarriages)
// ---------------------------------------------------------------------------

DualCarriages::DualCarriages(
    Printer& printer,
    const std::vector<GenericPrinterRail*>& primaryRails,
    const std::vector<GenericPrinterRail*>& dualRails,
    const std::vector<int>& axes,
    const std::vector<std::optional<double>>& safeDist)
    : PrinterObject(&printer)
    , printer_(&printer)
{
    initSteppers([&] {
        std::vector<GenericPrinterRail*> all;
        for (auto* r : primaryRails)
            if (r)
                all.push_back(r);
        for (auto* r : dualRails)
            if (r)
                all.push_back(r);
        return all;
    }());

    auto safe = safeDist;
    safe.resize(std::max(primaryRails.size(), dualRails.size()));
    for (size_t i = 0; i < dualRails.size(); ++i) {
        if (dualRails[i] == nullptr || safe[i].has_value())
            continue;
        auto* pc = primaryRails[i];
        safe[i] = std::min(
            std::abs(pc->positionMin() - dualRails[i]->positionMin()),
            std::abs(pc->positionMax() - dualRails[i]->positionMax()));
    }

    std::vector<bool> activated(3, false);
    for (size_t i = 0; i < primaryRails.size(); ++i) {
        auto* c = primaryRails[i];
        const int axis = axes[i];
        const bool activate = !activated[axis];
        activated[axis] = true;
        auto dcRail = std::make_unique<DualCarriagesRail>(
            printer, c, dualRails[i], axis,
            i < safe.size() ? safe[i] : std::nullopt, activate);
        primaryRails_.push_back(std::move(dcRail));
    }
    for (size_t i = 0; i < dualRails.size(); ++i) {
        auto* c = dualRails[i];
        if (c == nullptr) {
            dualRails_.push_back(nullptr);
            continue;
        }
        dualRails_.push_back(std::make_unique<DualCarriagesRail>(
            printer, c, primaryRails[i], axes[i],
            i < safe.size() ? safe[i] : std::nullopt, false));
    }
    for (auto& dc : primaryRails_)
        dcRails_.emplace_back(dc->getName(), dc.get());
    for (auto& dc : dualRails_)
        if (dc)
            dcRails_.emplace_back(dc->getName(), dc.get());

    std::set<int> axisSet(axes.begin(), axes.end());
    axes_.assign(axisSet.begin(), axisSet.end());

    printer_->registerEventHandler("klippy:ready",
                                   [this](const EventArgs&) {
                                       handleReady();
                                       return statusNull();
                                   });
    auto* gcode = dynamic_cast<GcodeDispatch*>(
        printer_->lookupObject("gcode", nullptr).get());
    if (gcode) {
        gcode->registerCommand(
            "SET_DUAL_CARRIAGE",
            [this](GcodeCommand& gcmd) { cmdSetDualCarriage(gcmd); });
        gcode->registerCommand(
            "SAVE_DUAL_CARRIAGE_STATE",
            [this](GcodeCommand& gcmd) {
                cmdSaveDualCarriageState(gcmd);
            });
        gcode->registerCommand(
            "RESTORE_DUAL_CARRIAGE_STATE",
            [this](GcodeCommand& gcmd) {
                cmdRestoreDualCarriageState(gcmd);
            });
    }
}

void DualCarriages::restoreWrappedSteppers()
{
    if (steppersRestored_)
        return;
    steppersRestored_ = true;
    // Restore the original stepper kinematics (upstream relies on gc;
    // explicit restore keeps the wrappers from dangling). Runs from
    // preDestroy while all printer objects — steppers and the
    // motion_queuing SyncEmitters — are still alive; the destructor
    // path is only a fallback for objects destroyed without ~Printer.
    for (auto& w : wrappedSteppers_) {
        auto cur = w.stepper->setStepperKinematics(w.origSk.sk,
                                                   w.origSk.freeFn);
        if (cur.sk && cur.freeFn)
            cur.freeFn(cur.sk);
    }
}

void DualCarriages::preDestroy() { restoreWrappedSteppers(); }

DualCarriages::~DualCarriages() { restoreWrappedSteppers(); }

std::shared_ptr<DualCarriages> DualCarriages::create(
    Printer& printer,
    const std::vector<GenericPrinterRail*>& primaryRails,
    const std::vector<GenericPrinterRail*>& dualRails,
    const std::vector<int>& axes,
    const std::vector<std::optional<double>>& safeDist)
{
    auto dc = std::make_shared<DualCarriages>(
        printer, primaryRails, dualRails, axes, safeDist);
    // Upstream self.printer.add_object('dual_carriage', self)
    printer.addObject("dual_carriage", dc);
    return dc;
}

void DualCarriages::initSteppers(
    const std::vector<GenericPrinterRail*>& rails)
{
    // Upstream _init_steppers: unique steppers across all carriages.
    std::vector<MCUStepper*> steppers;
    for (auto* rail : rails) {
        if (rail == nullptr)
            continue;
        auto cSteppers = rail->getSteppers();
        if (cSteppers.empty())
            throw ConfigError(
                "At least one stepper must be associated with carriage: " +
                rail->getName());
        for (auto* s : cSteppers)
            if (std::find(steppers.begin(), steppers.end(), s) ==
                steppers.end())
                steppers.push_back(s);
    }
    for (auto* s : steppers) {
        auto sk = kinematics::dualCarriageAlloc();
        // Swap in the wrapper; the returned handle owns the original
        // kinematics (kept alive for the wrapper's callbacks).
        auto prev = s->setStepperKinematics(sk,
                                            kinematics::dualCarriageFree);
        if (prev.sk == nullptr)
            throw ConfigError(
                "stepper '" + s->getName() +
                "' has no kinematics for dual carriage");
        kinematics::dualCarriageSetSk(sk, prev.sk);
        wrappedSteppers_.push_back({s, prev});
    }
}

GenericPrinterRail* DualCarriages::getPrimaryRail(int axis) const
{
    for (const auto& [name, dc] : dcRails_) {
        (void)name;
        if (dc->mode() == kDcPrimary && dc->axis() == axis)
            return dc->rail();
    }
    return nullptr;
}

DualCarriagesRail* DualCarriages::getDcRailWrapper(
    GenericPrinterRail* rail) const
{
    for (const auto& [name, dc] : dcRails_) {
        (void)name;
        if (dc->rail() == rail)
            return dc;
    }
    return nullptr;
}

std::pair<double, double> DualCarriages::getTransform(
    GenericPrinterRail* rail) const
{
    auto* dc = getDcRailWrapper(rail);
    if (dc != nullptr)
        return {dc->scale(), dc->offset()};
    return {0., 0.};
}

bool DualCarriages::isActive(GenericPrinterRail* rail) const
{
    auto* dc = getDcRailWrapper(rail);
    return dc != nullptr && dc->isActive();
}

void DualCarriages::toggleActiveDcRail(DualCarriagesRail* targetDc)
{
    ToolHead* toolhead = lookupToolHead(printer_);
    toolhead->flushStepGeneration();
    const Coord pos = toolhead->getPosition();
    Kinematics* kin = toolhead->getKinematics();
    const int axis = targetDc->axis();
    for (const auto& [name, dc] : dcRails_) {
        (void)name;
        if (dc != targetDc && dc->axis() == axis && dc->isActive())
            dc->inactivate(pos);
    }
    if (targetDc->mode() != kDcPrimary) {
        Coord newPos = pos;
        newPos[axis] = targetDc->getAxisPosition(pos);
        targetDc->activate(kDcPrimary, newPos, pos);
        toolhead->setPosition(newPos);
    }
    kin->updateLimits(axis, targetDc->rail()->getRange());
}

Task<void> DualCarriages::home(HomingState& homingState, int axis)
{
    Kinematics* kin = lookupToolHead(printer_)->getKinematics();
    std::vector<DualCarriagesRail*> homingRails;
    for (auto& dc : primaryRails_)
        if (dc->axis() == axis)
            homingRails.push_back(dc.get());
    for (auto* dcRail : homingRails) {
        std::vector<DualCarriagesRail*> dcs;
        for (const auto& [name, dc] : dcRails_) {
            (void)name;
            if (dcRail->rail() == dc->rail() ||
                dcRail->rail() == dc->dualRail())
                dcs.push_back(dc);
        }
        if (dcs.size() > 1 &&
            (getDcOrder(dcs[0], dcs[1]) > 0) !=
                dcs[0]->rail()->getHomingInfo().positiveDir) {
            // The second carriage must home first, because the carriages
            // home in the same direction and the first carriage homes on
            // the second one, so reversing the order
            std::reverse(dcs.begin(), dcs.end());
        }
        for (auto* dc : dcs) {
            toggleActiveDcRail(dc);
            co_await kin->homeAxis(homingState, dc->axis(), dc->rail());
        }
    }
    // Restore the first rail as primary after all homed
    if (!homingRails.empty())
        activateDcMode(homingRails[0], kDcPrimary);
    co_return;
}

StatusMap DualCarriages::getStatus(double /*eventtime*/)
{
    StatusMap res;
    StatusMap carriages;
    for (const auto& [name, dc] : dcRails_)
        carriages.items[dc->getName()] = statusString(dc->mode());
    res.items["carriages"] = statusObject(std::move(carriages));
    if (dcRails_.size() == 2) {
        size_t i = 0;
        for (const auto& [name, dc] : dcRails_) {
            (void)name;
            res.items[std::string("carriage_") + std::to_string(i)] =
                statusString(dc->mode());
            ++i;
        }
    }
    return res;
}

int DualCarriages::getDcOrder(const DualCarriagesRail* firstDc,
                              const DualCarriagesRail* secondDc)
{
    if (firstDc == secondDc)
        return 0;
    // Check the relative order of the first and second carriages and
    // return -1 if the first carriage position is always smaller
    // than the second one and 1 otherwise
    GenericPrinterRail* firstRail = firstDc->rail();
    GenericPrinterRail* secondRail = secondDc->rail();
    const HomingInfo& firstHoming = firstRail->getHomingInfo();
    const HomingInfo& secondHoming = secondRail->getHomingInfo();
    if (firstHoming.positiveDir != secondHoming.positiveDir) {
        // Carriages home away from each other
        return firstHoming.positiveDir ? 1 : -1;
    }
    // Carriages home in the same direction
    if (firstRail->positionEndstop() >
        secondRail->positionEndstop())
        return 1;
    return -1;
}

std::pair<double, double> DualCarriages::getKinRange(
    ToolHead& toolhead, int axis)
{
    const Coord pos = toolhead.getPosition();
    const double axisPos = pos[axis];
    double rangeMin = -1e10, rangeMax = 1e10;
    for (const auto& [carriageName, carriage] : dcRails_) {
        (void)carriageName;
        if (carriage->axis() != axis)
            continue;
        std::vector<DualCarriagesRail*> dcs;
        dcs.push_back(carriage);
        for (const auto& [name, dc] : dcRails_) {
            (void)name;
            if (carriage->rail() == dc->dualRail())
                dcs.push_back(dc);
        }
        std::vector<double> axesPos;
        for (auto* dc : dcs)
            axesPos.push_back(dc->getAxisPosition(pos));
        // Check how dcs[0] affects the motion range
        if (!dcs[0]->isActive()) {
            continue;
        } else if (dcs[0]->mode() == kDcPrimary) {
            rangeMin =
                std::max(rangeMin, dcs[0]->rail()->positionMin());
            rangeMax =
                std::min(rangeMax, dcs[0]->rail()->positionMax());
        } else if (dcs[0]->mode() == kDcCopy) {
            rangeMin = std::max(rangeMin,
                                axisPos + dcs[0]->rail()->positionMin() -
                                    axesPos[0]);
            rangeMax = std::min(rangeMax,
                                axisPos + dcs[0]->rail()->positionMax() -
                                    axesPos[0]);
        } else if (dcs[0]->mode() == kDcMirror) {
            rangeMin = std::max(rangeMin,
                                axisPos + axesPos[0] -
                                    dcs[0]->rail()->positionMax());
            rangeMax = std::min(rangeMax,
                                axisPos + axesPos[0] -
                                    dcs[0]->rail()->positionMin());
        }
        const auto& safeDist = dcs[0]->safeDist();
        if (!safeDist.has_value() || dcs.size() == 1)
            continue;
        if (dcs[0]->mode() == dcs[1]->mode() ||
            (dcs[0]->mode() == kDcPrimary &&
             dcs[1]->mode() == kDcCopy) ||
            (dcs[0]->mode() == kDcCopy &&
             dcs[1]->mode() == kDcPrimary)) {
            // dcs[0] and dcs[1] carriages move in the same direction and
            // cannot collide with each other
            continue;
        }

        // Compute how much dcs[0] can move towards dcs[1]
        const double dcsDist = axesPos[1] - axesPos[0];
        double safeMoveDist;
        if (getDcOrder(dcs[0], dcs[1]) > 0)
            safeMoveDist = dcsDist + *safeDist;
        else
            safeMoveDist = dcsDist - *safeDist;
        if (dcs[1]->isActive())
            safeMoveDist *= 0.5;

        if (dcs[0]->mode() == kDcPrimary || dcs[0]->mode() == kDcCopy) {
            if (getDcOrder(dcs[0], dcs[1]) > 0)
                rangeMin =
                    std::max(rangeMin, axisPos + safeMoveDist);
            else
                rangeMax =
                    std::min(rangeMax, axisPos + safeMoveDist);
        } else { // dcs[0]->mode() == MIRROR
            if (getDcOrder(dcs[0], dcs[1]) > 0)
                rangeMax =
                    std::min(rangeMax, axisPos - safeMoveDist);
            else
                rangeMin =
                    std::max(rangeMin, axisPos - safeMoveDist);
        }
    }

    if (rangeMin > rangeMax) {
        // During multi-MCU homing it is possible that the carriage
        // position will end up below position_min or above position_max
        // ... return an empty range instead.
        return {rangeMin, rangeMin};
    }
    return {rangeMin, rangeMax};
}

void DualCarriages::activateDcMode(DualCarriagesRail* dc,
                                   const std::string& mode)
{
    ToolHead* toolhead = lookupToolHead(printer_);
    toolhead->flushStepGeneration();
    Kinematics* kin = toolhead->getKinematics();
    const int axis = dc->axis();
    if (mode == kDcInactive) {
        dc->inactivate(toolhead->getPosition());
    } else if (mode == kDcPrimary) {
        toggleActiveDcRail(dc);
    } else {
        dc->activate(mode, toolhead->getPosition());
    }
    kin->updateLimits(axis, getKinRange(*toolhead, axis));
}

void DualCarriages::handleReady()
{
    for (auto& dc : primaryRails_)
        dc->applyTransform();
    for (auto& dc : dualRails_)
        if (dc)
            dc->applyTransform();
}

// -- G-code commands ---------------------------------------------------------

void DualCarriages::cmdSetDualCarriage(GcodeCommand& gcmd)
{
    const auto* carriageStr = gcmd.params().find("CARRIAGE");
    if (carriageStr == nullptr)
        throw CommandError("CARRIAGE must be specified");
    DualCarriagesRail* dcRail = nullptr;
    for (const auto& [name, dc] : dcRails_) {
        (void)name;
        if (dc->getName() == *carriageStr) {
            dcRail = dc;
            break;
        }
    }
    if (dcRail == nullptr && dcRails_.size() == 2) {
        // Upstream int(carriage_str.strip()) — full-string parse.
        const std::string stripped = *carriageStr;
        try {
            size_t pos = 0;
            const int index = std::stoi(stripped, &pos);
            if (pos == stripped.size() && !stripped.empty()) {
                if (index < 0 || index > 1)
                    throw CommandError(
                        std::string("Invalid CARRIAGE=") +
                        std::to_string(index) + " index");
                dcRail = (index ? dualRails_[0].get()
                                : primaryRails_[0].get());
            }
        } catch (const std::invalid_argument&) {
        } catch (const std::out_of_range&) {
        }
    }
    if (dcRail == nullptr)
        throw CommandError("Invalid CARRIAGE=" + *carriageStr +
                           " specified");
    std::string mode = upper(gcmd.get("MODE", "PRIMARY"));
    static const std::vector<std::string> validModes = {
        kDcInactive, kDcPrimary, kDcCopy, kDcMirror};
    if (std::find(validModes.begin(), validModes.end(), mode) ==
        validModes.end())
        throw CommandError("Invalid mode=" + mode + " specified");
    if (mode == kDcCopy || mode == kDcMirror) {
        GenericPrinterRail* primary = getPrimaryRail(dcRail->axis());
        if (primary == nullptr || primary == dcRail->rail())
            throw CommandError(
                "Must activate another carriage as PRIMARY first");
        const double curtime = printer_->reactor().monotonic();
        Kinematics* kin = lookupToolHead(printer_)->getKinematics();
        const char axis = static_cast<char>('x' + dcRail->axis());
        const std::string homed =
            statusStringOf(kin->getStatus(curtime), "homed_axes");
        if (homed.find(axis) == std::string::npos)
            throw CommandError(
                std::string("Axis ") +
                static_cast<char>(std::toupper(axis)) +
                " must be homed prior to enabling mode=" + mode);
    }
    if (mode == kDcInactive) {
        std::vector<DualCarriagesRail*> activeDcs;
        for (const auto& [name, dc] : dcRails_) {
            (void)name;
            if (dc->isActive() && dc->axis() == dcRail->axis())
                activeDcs.push_back(dc);
        }
        if (activeDcs.size() == 1 && activeDcs[0] == dcRail)
            throw CommandError(
                std::string("Cannot deactivate the only active carriage"
                            " for axis ") +
                static_cast<char>('X' + dcRail->axis()));
    }
    activateDcMode(dcRail, mode);
}

void DualCarriages::cmdSaveDualCarriageState(GcodeCommand& gcmd)
{
    const std::string stateName = gcmd.get("NAME", "default");
    savedStates_[stateName] = saveDualCarriageState();
}

DualCarriages::SavedState DualCarriages::saveDualCarriageState()
{
    const Coord pos = lookupToolHead(printer_)->getPosition();
    SavedState state;
    for (const auto& [name, dc] : dcRails_) {
        state.carriageModes[dc->getName()] = dc->mode();
        state.carriagePositions[dc->getName()] =
            dc->getAxisPosition(pos);
    }
    state.toolheadPosition = pos;
    return state;
}

void DualCarriages::cmdRestoreDualCarriageState(GcodeCommand& gcmd)
{
    const std::string stateName = gcmd.get("NAME", "default");
    auto it = savedStates_.find(stateName);
    if (it == savedStates_.end())
        throw CommandError("Unknown DUAL_CARRIAGE state: " + stateName);
    const double moveSpeed =
        gcmd.getFloat("MOVE_SPEED", 0., std::nullopt, std::nullopt,
                      0. /* above */);
    const int move = static_cast<int>(gcmd.getInt("MOVE", 1));
    restoreDualCarriageState(it->second, move != 0, moveSpeed);
}

void DualCarriages::restoreDualCarriageState(
    const SavedState& savedState, bool move, double moveSpeed)
{
    ToolHead* toolhead = lookupToolHead(printer_);
    toolhead->flushStepGeneration();
    Coord movePos = toolhead->getPosition();
    std::vector<DualCarriagesRail*> dcs;
    for (const auto& [name, dc] : dcRails_) {
        (void)name;
        dcs.push_back(dc);
    }
    if (move) {
        double homingSpeed = 99999999.;
        std::vector<Coord> curPos;
        for (auto* dc : dcs) {
            toggleActiveDcRail(dc);
            homingSpeed =
                std::min(homingSpeed, dc->rail()->getHomingInfo().speed);
            curPos.push_back(toolhead->getPosition());
        }
        std::vector<double> dl(dcs.size());
        for (size_t i = 0; i < dcs.size(); ++i)
            dl[i] = savedState.carriagePositions.at(dcs[i]->getName()) -
                    curPos[i][dcs[i]->axis()];
        for (int axis : axes_) {
            std::vector<size_t> dcInd;
            for (size_t i = 0; i < dcs.size(); ++i)
                if (dcs[i]->axis() == axis)
                    dcInd.push_back(i);
            size_t primaryInd = dcInd.front();
            double maxAbsDl = -1.;
            for (size_t i : dcInd) {
                const double ad = std::abs(dl[i]);
                if (ad > maxAbsDl) {
                    maxAbsDl = ad;
                    primaryInd = i;
                }
            }
            auto* primaryDc = dcs[primaryInd];
            toggleActiveDcRail(primaryDc);
            movePos[axis] =
                savedState.carriagePositions.at(primaryDc->getName());
            for (size_t secondaryInd : dcInd) {
                if (secondaryInd == primaryInd)
                    continue;
                if (std::min(std::abs(dl[primaryInd]),
                             std::abs(dl[secondaryInd])) <
                    .000000001)
                    continue;
                const std::string dcMode =
                    (dl[primaryInd] * dl[secondaryInd] > 0.) ? kDcCopy
                                                          : kDcMirror;
                dcs[secondaryInd]->activate(
                    dcMode, curPos[primaryInd]);
                dcs[secondaryInd]->overrideAxisScaling(
                    std::abs(dl[secondaryInd] / dl[primaryInd]),
                    curPos[primaryInd]);
            }
        }
        toolhead->manualMove(toOptionalVec(movePos),
                             moveSpeed > 0. ? moveSpeed : homingSpeed);
        toolhead->flushStepGeneration();
    }
    // Inactivate all carriages in order to restore scaling coefficients
    // (if a move was requested) and correctly compute kinematics limits
    for (auto* dc : dcs)
        dc->inactivate(movePos);
    // Restore toolhead position in case some axes have no primary
    // carriages
    for (int axis : axes_)
        movePos[axis] = savedState.toolheadPosition[axis];
    toolhead->setPosition(movePos);
    std::vector<DualCarriagesRail*> savedPrimaryDcs;
    for (const auto& [name, dc] : dcRails_) {
        (void)name;
        if (savedState.carriageModes.at(dc->getName()) == kDcPrimary)
            savedPrimaryDcs.push_back(dc);
    }
    // First activate all primary carriages
    for (auto* dc : savedPrimaryDcs)
        activateDcMode(dc, kDcPrimary);
    // Then set the modes the remaining carriages
    for (const auto& [name, dc] : dcRails_) {
        (void)name;
        if (std::find(savedPrimaryDcs.begin(), savedPrimaryDcs.end(),
                      dc) == savedPrimaryDcs.end())
            activateDcMode(dc, savedState.carriageModes.at(dc->getName()));
    }
}

} // namespace tether::klipper::host
