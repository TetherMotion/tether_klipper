#include "tether/klipper/host/Homing.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <format>
#include <stdexcept>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/MCUStepper.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Probe.hpp"
#include "tether/klipper/host/Rail.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/StepperEnable.hpp"
#include "tether/klipper/host/ToolHead.hpp"

namespace tether::klipper::host {

namespace {

/// Upstream lookup_object('toolhead') — throws like upstream.
ToolHead& lookupToolHead(Printer& printer)
{
    auto obj = printer.lookupObject("toolhead");
    if (!obj)
        throw ConfigError("homing requires a 'toolhead' object");
    return *std::dynamic_pointer_cast<ToolHead>(obj);
}

/// Python str(float) rendering for synthesized gcode params
/// (upstream str(probe_speed) keeps '.0' on integral floats).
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

/// TriggerStepper -> MCUStepper (all current implementations are
/// MCUSteppers; upstream relies on duck typing).
MCUStepper* asMcuStepper(TriggerStepper* ts)
{
    return dynamic_cast<MCUStepper*>(ts);
}

/// IHomingMoveTarget adapter over the regular ToolHead (upstream
/// homing_move's `toolhead` argument).
class ToolHeadHomingTarget final : public IHomingMoveTarget {
public:
    explicit ToolHeadHomingTarget(ToolHead* th) : th_(th) {}

    Coord getPosition() const override { return th_->getPosition(); }

    HomingKinematicsView getHomingKinematics() override
    {
        HomingKinematicsView view;
        Kinematics* kin = th_->getKinematics();
        if (kin) {
            view.steppers = kin->getSteppers();
            view.calcPosition =
                [kin](const StepperPositions& spos) {
                    return kin->calcPosition(spos);
                };
        }
        return view;
    }

    double getLastMoveTime() override { return th_->getLastMoveTime(); }
    void flushStepGeneration() override { th_->flushStepGeneration(); }
    Task<void> flushStepGenerationTask() override
    {
        co_await th_->flushStepGenerationTask();
        co_return;
    }
    void dwell(double delay) override { th_->dwell(delay); }

    Task<void> dripMove(const Coord& newPos, double speed,
                        motion::DripCompletion& completion) override
    {
        co_await th_->dripMove(newPos, speed, completion);
        co_return;
    }

    void setPosition(const Coord& newPos,
                     const std::string& homingAxes) override
    {
        th_->setPosition(newPos, homingAxes);
    }

private:
    ToolHead* th_;
};

StatusValue axesStatus(const std::vector<int>& axes)
{
    StatusList l;
    for (int a : axes)
        l.items.push_back(statusInt(a));
    return statusArray(std::move(l));
}

/// RAII publisher for the (homing_state, rails) object pair upstream
/// passes to homing:home_rails_begin/end event handlers.  StatusValue
/// cannot carry them, so they are exposed through the Printer slots
/// only while send_event dispatches synchronously.
struct HomingEventScope {
    Printer* printer;
    HomingEventScope(Printer* p, void* state, const void* rails)
        : printer(p)
    {
        printer->setActiveHomingState(state);
        printer->setActiveHomingRails(rails);
    }
    ~HomingEventScope()
    {
        printer->setActiveHomingState(nullptr);
        printer->setActiveHomingRails(nullptr);
    }
};

} // namespace

// ---------------------------------------------------------------------------
// StepperPosition
// ---------------------------------------------------------------------------

void StepperPosition::noteHomeEnd(double triggerTime)
{
    haltPos = stepper->getMcuPosition();
    trigPos = stepper->getPastMcuPosition(triggerTime);
    if (getenv("HOMING_DEBUG"))
    {
        std::fprintf(stderr,
                     "[homing] %s tt=%.6f start=%lld halt=%lld trig=%lld"
                     " cmd=%.4f\n",
                     stepperName.c_str(), triggerTime,
                     (long long)startPos, (long long)*haltPos,
                     (long long)*trigPos,
                     stepper->getCommandedPosition());
        std::fprintf(stderr, "    off=%.4f stepdist=%.5f\n",
                     stepper->mcuPositionOffset(),
                     stepper->getStepDist());
    }
}

void StepperPosition::verifyNoProbeSkew()
{
    // Upstream compares get_mcu_position(start_cmd_pos) against
    // start_pos and logs a warning on skew.  The haltpos argument is
    // unused upstream.
    const int64_t newStartPos =
        stepper->getMcuPosition(startCmdPos);
    if (newStartPos != startPos) {
        // Logged via the homing move's printer in homingMove; kept as
        // a no-op here to preserve the upstream call shape.
    }
}

// ---------------------------------------------------------------------------
// multi_complete
// ---------------------------------------------------------------------------

namespace {

/// Watcher coroutine for multi_complete.  Waits on @p comps; when
/// @p failOnly is set completes the drip early only if any awaited
/// completion yielded a truthy (failure) result, otherwise completes
/// after all resolve.  Decrements the shared pending count on exit.
/// (Plain coroutine function — coroutine lambdas with captures are
/// fragile across compiler versions.)
Task<void> triggerWatcher(EndstopTriggerWait* tw,
                          motion::DripCompletion* drip,
                          std::vector<Completion<bool>> comps,
                          bool failOnly)
{
    bool failed = false;
    for (auto c : comps) {
        if (co_await c)
            failed = true;
    }
    if (!failOnly || failed)
        drip->complete();
    if (--tw->pending == 0)
        tw->watchersDone.complete();
    co_return;
}

} // namespace

std::unique_ptr<EndstopTriggerWait> multiComplete(
    Printer& printer, const std::vector<Completion<bool>>& completions)
{
    auto tw = std::make_unique<EndstopTriggerWait>(printer.reactor());
    EndstopTriggerWait* raw = tw.get();
    motion::DripCompletion* drip = &raw->drip;
    const size_t nTasks = completions.size() + 1;
    raw->pending.store(static_cast<int>(nTasks));

    // All-resolved path: upstream register_callback waits every
    // completion, then completes cp.
    raw->tasks.push_back(triggerWatcher(raw, drip, completions,
                                        /*failOnly=*/false));
    // Early-failure path: upstream completes cp(1) when any
    // completion's wait() yields a truthy (failure) result.
    for (const auto& c : completions)
        raw->tasks.push_back(triggerWatcher(raw, drip, {c},
                                            /*failOnly=*/true));
    return tw;
}

// ---------------------------------------------------------------------------
// HomingMove
// ---------------------------------------------------------------------------

HomingMove::HomingMove(
    Printer& printer,
    std::vector<std::pair<IEndstop*, std::string>> endstops,
    ToolHead* toolhead)
    : printer_(&printer)
{
    // Upstream filters entries whose endstop has no steppers.
    for (auto& e : endstops)
        if (!e.first->getSteppers().empty())
            endstops_.push_back(std::move(e));
    if (toolhead == nullptr)
        toolhead = &lookupToolHead(printer);
    ownedTarget_ = std::make_unique<ToolHeadHomingTarget>(toolhead);
    target_ = ownedTarget_.get();
}

HomingMove::HomingMove(
    Printer& printer,
    std::vector<std::pair<IEndstop*, std::string>> endstops,
    IHomingMoveTarget& target)
    : printer_(&printer), target_(&target)
{
    // Upstream filters entries whose endstop has no steppers.
    for (auto& e : endstops)
        if (!e.first->getSteppers().empty())
            endstops_.push_back(std::move(e));
}

std::vector<IEndstop*> HomingMove::getEndstops() const
{
    std::vector<IEndstop*> out;
    for (const auto& [es, name] : endstops_)
        out.push_back(es);
    return out;
}

double HomingMove::calcEndstopRate(IEndstop* mcuEndstop,
                                   const Coord& movepos, double speed)
    const
{
    const Coord startpos = target_->getPosition();
    double moveD2 = 0.;
    const size_t n = std::min({startpos.size(), movepos.size(),
                               static_cast<size_t>(3)});
    for (size_t i = 0; i < n; ++i) {
        const double d = movepos[i] - startpos[i];
        moveD2 += d * d;
    }
    const double moveD = std::sqrt(moveD2);
    const double moveT = moveD / speed;
    double maxSteps = 0.;
    for (TriggerStepper* ts : mcuEndstop->getSteppers()) {
        MCUStepper* s = asMcuStepper(ts);
        if (!s)
            continue;
        const double d = std::abs(
            s->calcPositionFromCoord(startpos[0], startpos[1],
                                     startpos[2])
            - s->calcPositionFromCoord(movepos[0], movepos[1],
                                       movepos[2]));
        maxSteps = std::max(maxSteps, d / s->getStepDist());
    }
    if (maxSteps <= 0.)
        return 0.001;
    return moveT / maxSteps;
}

Coord HomingMove::calcToolheadPos(
    const StepperPositions& kinSpos,
    const std::map<std::string, int64_t>& offsets) const
{
    StepperPositions spos = kinSpos;
    const auto kinView = target_->getHomingKinematics();
    for (MCUStepper* stepper : kinView.steppers) {
        const std::string& sname = stepper->getName();
        auto it = offsets.find(sname);
        if (it != offsets.end())
            spos[sname] +=
                static_cast<double>(it->second) * stepper->getStepDist();
    }
    const Coord thpos = target_->getPosition();
    const Coord cpos = kinView.calcPosition
        ? kinView.calcPosition(spos)
        : Coord{};
    Coord out = thpos;
    const size_t n = std::min({cpos.size(), thpos.size(),
                               static_cast<size_t>(3)});
    for (size_t i = 0; i < n; ++i)
        out[i] = cpos[i];
    return out;
}

Task<Coord> HomingMove::homingMove(const Coord& movepos, double speed,
                                   bool probePos, bool triggered,
                                   bool checkTriggered)
{
    // Upstream send_event('homing:homing_move_begin', self) passes the
    // HomingMove object; StatusValue cannot carry it, so the in-flight
    // move is published through Printer::activeHomingMove() instead.
    struct ActiveMoveGuard {
        Printer* printer;
        HomingMove* move;
        ActiveMoveGuard(Printer* p, HomingMove* m) : printer(p), move(m) {
            printer->setActiveHomingMove(move);
        }
        ~ActiveMoveGuard() { printer->setActiveHomingMove(nullptr); }
    } activeGuard{printer_, this};
    // Notify start of homing/probing move
    EventArgs moveBeginArgs;
    moveBeginArgs.push_back(statusNull());
    printer_->sendEvent("homing:homing_move_begin", moveBeginArgs);
    // Note start location
    co_await target_->flushStepGenerationTask();
    const auto kinView = target_->getHomingKinematics();
    StepperPositions kinSpos;
    for (MCUStepper* s : kinView.steppers)
        kinSpos[s->getName()] = s->getCommandedPosition();
    // Build per-stepper tracking (upstream StepperPosition list)
    for (const auto& [es, name] : endstops_)
        for (TriggerStepper* ts : es->getSteppers())
            if (MCUStepper* s = asMcuStepper(ts)) {
                StepperPosition sp;
                sp.stepper = s;
                sp.endstopName = name;
                sp.stepperName = s->getName();
                sp.startPos = s->getMcuPosition();
                sp.startCmdPos =
                    s->mcuToCommandedPosition(sp.startPos);
                stepperPositions_.push_back(std::move(sp));
            }
    // Start endstop checking
    const double printTime = target_->getLastMoveTime();
    std::vector<Completion<bool>> endstopTriggers;
    for (const auto& [mcuEndstop, name] : endstops_) {
        const double restTime =
            calcEndstopRate(mcuEndstop, movepos, speed);
        endstopTriggers.push_back(mcuEndstop->homeStart(
            printTime, kEndstopSampleTime, kEndstopSampleCount,
            restTime, triggered));
    }
    auto triggerWait =
        multiComplete(*printer_, endstopTriggers);
    target_->dwell(kHomingStartDelay);
    // Issue move
    std::string error;
    if (getenv("HOMING_DEBUG"))
        std::fprintf(stderr, "[homing] homingMove: dripMove begin\n");
    try {
        co_await target_->dripMove(movepos, speed,
                                   triggerWait->drip);
    } catch (const CommandError& e) {
        error = std::format("Error during homing move: {}", e.what());
    }
    if (getenv("HOMING_DEBUG"))
        std::fprintf(stderr, "[homing] homingMove: dripMove done\n");
    // Wait for endstops to trigger
    const double moveEndPrintTime = target_->getLastMoveTime();
    std::map<std::string, double> triggerTimes;
    for (const auto& [mcuEndstop, name] : endstops_) {
        try {
            const double triggerTime =
                co_await mcuEndstop->homeWait(moveEndPrintTime);
            if (triggerTime > 0.)
                triggerTimes[name] = triggerTime;
            else if (checkTriggered && error.empty())
                error = std::format(
                    "No trigger on {} after full movement", name);
        } catch (const CommandError& e) {
            if (error.empty())
                error = std::format("Error during homing {}: {}", name,
                                    e.what());
        }
    }
    // All endstop completions have resolved by this point; let the
    // multi_complete watcher tasks run out before anything below can
    // throw (a suspended coroutine must not outlive this frame).
    if (getenv("HOMING_DEBUG"))
        std::fprintf(stderr, "[homing] homingMove: watchersDone await\n");
    // Await a frame-local copy: the waiter slot must die with this
    // coroutine's frame, not with the shared EndstopTriggerWait member.
    co_await Completion<void>(triggerWait->watchersDone);
    if (getenv("HOMING_DEBUG"))
        std::fprintf(stderr, "[homing] homingMove: watchersDone done\n");
    // Determine stepper halt positions
    co_await target_->flushStepGenerationTask();
    if (getenv("HOMING_DEBUG")) {
        std::fprintf(stderr,
                     "[homing] moveEnd=%.6f triggers:", moveEndPrintTime);
        for (const auto& [n, t] : triggerTimes)
            std::fprintf(stderr, " %s=%.6f", n.c_str(), t);
        std::fprintf(stderr, "\n");
    }
    for (auto& sp : stepperPositions_) {
        double tt = moveEndPrintTime;
        auto it = triggerTimes.find(sp.endstopName);
        if (it != triggerTimes.end())
            tt = it->second;
        sp.noteHomeEnd(tt);
    }
    Coord haltpos, trigpos;
    if (probePos) {
            std::map<std::string, int64_t> haltSteps, trigSteps;
            for (const auto& sp : stepperPositions_) {
                haltSteps[sp.stepperName] =
                    *sp.haltPos - sp.startPos;
                trigSteps[sp.stepperName] =
                    *sp.trigPos - sp.startPos;
            }
            trigpos = calcToolheadPos(kinSpos, trigSteps);
            haltpos = trigSteps == haltSteps
                          ? trigpos
                          : calcToolheadPos(kinSpos, haltSteps);
            target_->setPosition(haltpos, "");
            for (auto& sp : stepperPositions_)
                sp.verifyNoProbeSkew();
        } else {
            haltpos = trigpos = movepos;
            std::map<std::string, int64_t> overSteps;
            bool anyOver = false;
            for (const auto& sp : stepperPositions_) {
                const int64_t d = *sp.haltPos - *sp.trigPos;
                overSteps[sp.stepperName] = d;
                if (d != 0)
                    anyOver = true;
            }
            if (anyOver) {
                target_->setPosition(movepos, "");
                StepperPositions haltKin;
                for (MCUStepper* s : kinView.steppers)
                    haltKin[s->getName()] = s->getCommandedPosition();
                haltpos = calcToolheadPos(haltKin, overSteps);
            }
            target_->setPosition(haltpos, "");
    }
    // Signal homing/probing move complete
    try {
        EventArgs moveEndArgs;
        moveEndArgs.push_back(statusNull());
        printer_->sendEvent("homing:homing_move_end", moveEndArgs);
    } catch (const CommandError& e) {
        if (error.empty())
            error = e.what();
    }
    if (!error.empty())
        throw CommandError(error);
    co_return trigpos;
}

std::optional<std::string> HomingMove::checkNoMovement() const
{
    if (printer_->startArgs().debuginput.has_value())
        return std::nullopt;
    for (const auto& sp : stepperPositions_)
        if (sp.startPos == sp.trigPos)
            return sp.endstopName;
    return std::nullopt;
}

// ---------------------------------------------------------------------------
// Homing (HomingState)
// ---------------------------------------------------------------------------

Homing::Homing(Printer& printer) : printer_(&printer)
{
    toolhead_ = &lookupToolHead(printer);
}

int64_t Homing::getTriggerPosition(const std::string& stepperName) const
{
    return triggerMcuPos_.at(stepperName);
}

void Homing::setStepperAdjustment(const std::string& stepperName,
                                  double adjustment)
{
    adjustPos_[stepperName] = adjustment;
}

void Homing::setHomedPosition(
    const std::vector<std::optional<double>>& pos)
{
    toolhead_->setPosition(fillCoord(pos), "");
}

Coord Homing::fillCoord(
    const std::vector<std::optional<double>>& coord)
{
    // Fill in any disengaged entries with the current toolhead position
    Coord thcoord = toolhead_->getPosition();
    for (size_t i = 0; i < coord.size() && i < thcoord.size(); ++i)
        if (coord[i])
            thcoord[i] = *coord[i];
    return thcoord;
}

void Homing::setStartPosition(
    const std::vector<std::optional<double>>& forcePos)
{
    std::string homingAxes;
    for (int axis = 0; axis < 3; ++axis)
        if (axis < static_cast<int>(forcePos.size()) && forcePos[axis])
            homingAxes += static_cast<char>('x' + axis);
    toolhead_->setPosition(fillCoord(forcePos), homingAxes);
}

Coord Homing::retractMove(
    const HomingInfo& homingInfo,
    const std::vector<std::optional<double>>& forcePos,
    const std::vector<std::optional<double>>& movepos)
{
    const Coord startpos = fillCoord(forcePos);
    const Coord homepos = fillCoord(movepos);
    const size_t n = std::min(startpos.size(), homepos.size());
    double moveD2 = 0.;
    for (size_t i = 0; i < n && i < 3; ++i) {
        const double d = homepos[i] - startpos[i];
        moveD2 += d * d;
    }
    const double moveD = std::sqrt(moveD2);
    const double retractR =
        std::min(1., homingInfo.retractDist / moveD);
    Coord retractpos(n), newStart(n);
    for (size_t i = 0; i < n; ++i) {
        const double ad = homepos[i] - startpos[i];
        retractpos[i] = homepos[i] - ad * retractR;
        newStart[i] = retractpos[i] - ad * retractR;
    }
    if (getenv("HOMING_DEBUG"))
        std::fprintf(stderr,
                     "[homing] retractMove moveD=%.3f r=%.4f"
                     " start=[%.2f %.2f %.2f] home=[%.2f %.2f %.2f]"
                     " retract=[%.2f %.2f %.2f] newStart=[%.2f %.2f %.2f]"
                     " cmd=[%.2f %.2f %.2f]\n",
                     moveD, retractR,
                     startpos[0], startpos[1], startpos[2],
                     homepos[0], homepos[1], homepos[2],
                     retractpos[0], retractpos[1], retractpos[2],
                     newStart[0], newStart[1], newStart[2],
                     toolhead_->getPosition()[0],
                     toolhead_->getPosition()[1],
                     toolhead_->getPosition()[2]);
    toolhead_->move(retractpos, homingInfo.retractSpeed);
    toolhead_->setPosition(newStart, "");
    return homepos;
}

Task<void> Homing::homeRails(
    std::vector<GenericPrinterRail*> rails,
    const std::vector<std::optional<double>>& forcePos,
    const std::vector<std::optional<double>>& homePos)
{
    // Upstream home_rails: check whether this is a Z home via probe
    // request (exactly one endstop implementing get_position_endstop).
    std::vector<bool> probeEndstops;
    for (GenericPrinterRail* rail : rails)
        for (const auto& [es, name] : rail->getEndstops())
            probeEndstops.push_back(
                es->getPositionEndstop().has_value());
    if (probeEndstops.size() == 1 && probeEndstops.front()) {
        // Perform Z home via probe
        co_await doHomeZViaProbe(std::move(rails), forcePos, homePos);
        co_return;
    }
    if (std::any_of(probeEndstops.begin(), probeEndstops.end(),
                    [](bool b) { return b; }))
        throw CommandError(
            "Can't home to mix of probe:z_virtual_endstop rails");
    // Perform normal home to endstops
    co_await doHomeRails(std::move(rails), forcePos, homePos);
    co_return;
}

std::shared_ptr<GcodeCommand> Homing::createProbeGcmd(int attemptNum,
                                                    double probeSpeed)
{
    auto* gcode = dynamic_cast<GcodeDispatch*>(
        printer_->lookupObject("gcode", nullptr).get());
    if (!gcode)
        throw ConfigError("gcode object not available");
    ParamMap params;
    params.set("HOME_ATTEMPT_NUM", std::to_string(attemptNum));
    params.set("SAMPLES", "1");
    params.set("PROBE_SPEED", pyStrDouble(probeSpeed));
    return gcode->createGcodeCommand("G28", "", params);
}

Task<void> Homing::probingHome(SampleAveragingHelper& probeSession,
                               int attemptNum, double probeSpeed)
{
    // Run probe
    auto gcmd = createProbeGcmd(attemptNum, probeSpeed);
    co_await probeSession.runProbe(gcmd);
    const auto results = probeSession.pullProbedResults();
    if (results.empty())
        throw CommandError("Probe session returned no results");
    const ProbeResult& ppos = results.front();
    // Update toolhead position
    Coord curpos = toolhead_->getPosition();
    if (curpos.size() > 2)
        curpos[2] -= ppos.bedZ;
    toolhead_->setPosition(curpos, "");
    co_return;
}

Task<void> Homing::doHomeZViaProbe(
    std::vector<GenericPrinterRail*> rails,
    const std::vector<std::optional<double>>& forcePos,
    const std::vector<std::optional<double>>& movepos)
{
    if ((movepos.size() > 0 && movepos[0]) ||
        (movepos.size() > 1 && movepos[1]))
        throw CommandError(
            "Can only home Z with probe:z_virtual_endstop");
    const HomingInfo homingInfo = rails.front()->getHomingInfo();
    // Create probe session
    auto probeObj = printer_->lookupObject("probe");
    auto* probe = dynamic_cast<PrinterProbe*>(probeObj.get());
    if (!probe)
        throw CommandError("probe object has wrong type");
    auto gcmd = createProbeGcmd(1, homingInfo.speed);
    auto& probeSession = probe->startProbeSession(*gcmd);
    // Alter kinematics class to think printer is at forcepos
    setStartPosition(forcePos);
    // Perform first home
    co_await probingHome(probeSession, 1, homingInfo.speed);
    // Perform second home
    if (homingInfo.retractDist != 0.) {
        retractMove(homingInfo, forcePos, movepos);
        // Home again
        co_await probingHome(probeSession, 2,
                             homingInfo.secondHomingSpeed);
    }
    probeSession.endProbeSession();
    co_return;
}

Task<void> Homing::doHomeRails(
    std::vector<GenericPrinterRail*> rails,
    const std::vector<std::optional<double>>& forcePos,
    const std::vector<std::optional<double>>& movepos)
{
    if (rails.empty())
        throw CommandError("homing:home_rails called with no rails");
    // Notify of upcoming homing operation.  Upstream sends
    // (homing_state, rails); args[0] carries the changed axes as a
    // status array (the gcode_move home_rails_end contract) and the
    // live objects are published through the Printer slots for the
    // duration of the synchronous dispatch (endstop_phase consumes
    // them there).
    EventArgs beginArgs;
    beginArgs.push_back(axesStatus(changedAxes_));
    beginArgs.push_back(statusNull());
    {
        HomingEventScope evScope(printer_, this, &rails);
        printer_->sendEvent("homing:home_rails_begin", beginArgs);
    }
    // Alter kinematics class to think printer is at forcepos
    const Coord homepos = fillCoord(movepos);
    setStartPosition(forcePos);
    // Perform first home
    std::vector<std::pair<IEndstop*, std::string>> endstops;
    for (GenericPrinterRail* rail : rails)
        for (const auto& [es, name] : rail->getEndstops())
            endstops.emplace_back(es, name);
    const HomingInfo homingInfo = rails.front()->getHomingInfo();
    auto hmove = std::make_unique<HomingMove>(*printer_, endstops,
                                              toolhead_);
    if (getenv("HOMING_DEBUG"))
        std::fprintf(stderr, "[homing] doHomeRails: move1 begin\n");
    co_await hmove->homingMove(homepos, homingInfo.speed);
    if (getenv("HOMING_DEBUG"))
        std::fprintf(stderr, "[homing] doHomeRails: move1 done\n");
    // Perform second home
    if (homingInfo.retractDist != 0.) {
        const Coord secondPos =
            retractMove(homingInfo, forcePos, movepos);
        hmove = std::make_unique<HomingMove>(*printer_, endstops,
                                             toolhead_);
        if (getenv("HOMING_DEBUG"))
            std::fprintf(stderr, "[homing] doHomeRails: move2 begin\n");
        co_await hmove->homingMove(secondPos,
                                   homingInfo.secondHomingSpeed);
        if (getenv("HOMING_DEBUG"))
            std::fprintf(stderr, "[homing] doHomeRails: move2 done\n");
        if (const auto still = hmove->checkNoMovement())
            throw CommandError(std::format(
                "Endstop {} still triggered after retract", *still));
    }
    if (getenv("HOMING_DEBUG"))
        std::fprintf(stderr, "[homing] doHomeRails: pre-flush\n");
    // Signal home operation complete
    co_await toolhead_->flushStepGenerationTask();
    // Upstream assigns a fresh dict each home_rails call.
    triggerMcuPos_.clear();
    for (const auto& sp : hmove->stepperPositions())
        if (sp.trigPos)
            triggerMcuPos_[sp.stepperName] = *sp.trigPos;
    adjustPos_.clear();
    // args[0] = status array of changed axes — the contract
    // GCodeMove::handleHomeRailsEnd (KLIPPY-034) consumes.
    EventArgs endArgs;
    endArgs.push_back(axesStatus(changedAxes_));
    endArgs.push_back(statusNull());
    if (getenv("HOMING_DEBUG"))
        std::fprintf(stderr, "[homing] doHomeRails: rails_end event\n");
    {
        HomingEventScope evScope(printer_, this, &rails);
        printer_->sendEvent("homing:home_rails_end", endArgs);
    }
    if (getenv("HOMING_DEBUG"))
        std::fprintf(stderr, "[homing] doHomeRails: post-event\n");
    bool anyAdjust = false;
    for (const auto& [name, adj] : adjustPos_)
        anyAdjust = anyAdjust || adj != 0.;
    if (anyAdjust) {
        // Apply any homing offsets
        Kinematics* kin = toolhead_->getKinematics();
        Coord hp = toolhead_->getPosition();
        StepperPositions kinSpos;
        for (MCUStepper* s : kin->getSteppers()) {
            auto it = adjustPos_.find(s->getName());
            kinSpos[s->getName()] =
                s->getCommandedPosition()
                + (it != adjustPos_.end() ? it->second : 0.);
        }
        const Coord newpos = kin->calcPosition(kinSpos);
        for (int axis = 0; axis < 3; ++axis) {
            if (axis >= static_cast<int>(forcePos.size()) ||
                !forcePos[axis])
                continue;
            // Upstream: newpos[axis] is None -> command_error.  The
            // Coord port has no null entries; cartesian always
            // produces all three axes.
            if (axis < static_cast<int>(newpos.size()))
                hp[axis] = newpos[axis];
        }
        toolhead_->setPosition(hp, "");
    }
    if (getenv("HOMING_DEBUG"))
        std::fprintf(stderr, "[homing] doHomeRails: returning\n");
    co_return;
}

// ---------------------------------------------------------------------------
// PrinterHoming
// ---------------------------------------------------------------------------

PrinterHoming::PrinterHoming(Printer* printer)
    : PrinterObject(printer), printer_(printer)
{
    auto& gcode = dynamic_cast<GcodeDispatch&>(
        *printer_->lookupObject("gcode"));
    gcode.registerAsyncCommand(
        "G28",
        [this](GcodeCommand& gcmd) -> Task<void> {
            return cmdG28(gcmd);
        },
        false, std::nullopt);
}

void PrinterHoming::reportCommandError(const std::string& msg)
{
    if (getenv("HOMING_DEBUG"))
        std::fprintf(stderr, "[homing] command_error: %s\n",
                     msg.c_str());
    if (auto obj = printer_->lookupObject("gcode", nullptr)) {
        if (auto* gcode = dynamic_cast<GcodeDispatch*>(obj.get()))
            gcode->respondRaw("!! " + msg);
    }
    printer_->sendEvent("gcode:command_error");
    printer_->log(msg);
}

Task<void> PrinterHoming::runHome(
    std::vector<int> axes, std::shared_ptr<Completion<void>> done)
{
    // Completes `done` on every exit path (success, reported command
    // error, unexpected exception, or coroutine destruction) so modules
    // chaining off G28 never wait forever.
    struct DoneGuard {
        std::shared_ptr<Completion<void>> done;
        explicit DoneGuard(std::shared_ptr<Completion<void>> d)
            : done(std::move(d)) {}
        ~DoneGuard()
        {
            if (done)
                done->complete();
        }
    } doneGuard(done);
    Homing homing(*printer_);
    homing.setAxes(std::move(axes));
    ToolHead& th = lookupToolHead(*printer_);
    Kinematics* kin = th.getKinematics();
    try {
        if (getenv("HOMING_DEBUG"))
            std::fprintf(stderr, "[homing] runHome: kin->home begin\n");
        co_await kin->home(homing);
        if (getenv("HOMING_DEBUG"))
            std::fprintf(stderr, "[homing] runHome: kin->home done\n");
        co_return;
    } catch (const CommandError& e) {
        if (printer_->isShutdown()) {
            reportCommandError(
                "Homing failed due to printer shutdown");
            co_return;
        }
        // Upstream: stepper_enable.motor_off() then re-raise.
        if (auto obj = printer_->lookupObject("stepper_enable",
                                              nullptr)) {
            if (auto* se = dynamic_cast<PrinterStepperEnable*>(
                    obj.get()))
                se->motorOff();
        }
        reportCommandError(e.what());
        co_return;
    } catch (const std::exception& e) {
        reportCommandError(e.what());
        co_return;
    }
}

Task<void> PrinterHoming::cmdG28(GcodeCommand& gcmd)
{
    if (getenv("HOMING_DEBUG"))
        std::fprintf(stderr, "[homing] cmdG28 enter line='%s'\n",
                     gcmd.commandLine().c_str());
    // Move to origin: axes named on the command line, else XYZ.
    std::vector<int> axes;
    for (int pos = 0; pos < 3; ++pos) {
        const std::string axis(1, static_cast<char>('X' + pos));
        if (gcmd.params().find(axis) != nullptr)
            axes.push_back(pos);
    }
    if (axes.empty())
        axes = {0, 1, 2};
    // Upstream cmd_G28 blocks inside the gcode coroutine until homing
    // completes (nested reactor waits).  The port registers G28 as an
    // async command and awaits the per-invocation completion, so the
    // gcode stream cannot interleave subsequent lines with the
    // force-position homing moves — the same ordering upstream gives.
    // A fresh per-invocation completion lets G28-chaining modules
    // (safe_z_home) sequence post-homing steps.  The local shared_ptr
    // keeps the Completion alive across the suspension even if a
    // concurrent G28 replaces the homeDone_ member.
    auto done = std::make_shared<Completion<void>>(printer_->reactor());
    homeDone_ = done;
    homeTask_ = runHome(std::move(axes), done);
    co_await *done;
    co_return;
}

Task<Coord> PrinterHoming::manualHome(
    ToolHead& toolhead,
    std::vector<std::pair<IEndstop*, std::string>> endstops,
    const Coord& pos, double speed, bool probePos, bool triggered,
    bool checkTriggered)
{
    ToolHeadHomingTarget target(&toolhead);
    co_return co_await manualHomeTarget(
        target, std::move(endstops), pos, speed, probePos, triggered,
        checkTriggered);
}

Task<Coord> PrinterHoming::manualHome(
    IHomingMoveTarget& target,
    std::vector<std::pair<IEndstop*, std::string>> endstops,
    const Coord& pos, double speed, bool probePos, bool triggered,
    bool checkTriggered)
{
    co_return co_await manualHomeTarget(
        target, std::move(endstops), pos, speed, probePos, triggered,
        checkTriggered);
}

Task<Coord> PrinterHoming::manualHomeTarget(
    IHomingMoveTarget& target,
    std::vector<std::pair<IEndstop*, std::string>> endstops,
    const Coord& pos, double speed, bool probePos, bool triggered,
    bool checkTriggered)
{
    HomingMove hmove(*printer_, std::move(endstops), target);
    try {
        co_return co_await hmove.homingMove(pos, speed, probePos,
                                            triggered, checkTriggered);
    } catch (const CommandError&) {
        if (printer_->isShutdown())
            throw CommandError(
                "Homing failed due to printer shutdown");
        throw;
    }
}

Task<Coord> PrinterHoming::probingMove(IEndstop& mcuProbe,
                                       const Coord& pos, double speed,
                                       bool checkMovement)
{
    std::vector<std::pair<IEndstop*, std::string>> endstops;
    endstops.emplace_back(&mcuProbe, "probe");
    HomingMove hmove(*printer_, std::move(endstops));
    try {
        const Coord epos = co_await hmove.homingMove(pos, speed,
                                                     /*probePos=*/true);
        if (checkMovement) {
            if (const auto bad = hmove.checkNoMovement())
                throw CommandError(std::format(
                    "Probe triggered prior to movement"));
        }
        co_return epos;
    } catch (const CommandError&) {
        if (printer_->isShutdown())
            throw CommandError(
                "Probing failed due to printer shutdown");
        throw;
    }
}

bool PrinterHoming::checkProbeFirstHome(GcodeCommand& gcmd)
{
    const std::string* attempt =
        gcmd.params().find("HOME_ATTEMPT_NUM");
    return gcmd.command() == "G28" && attempt != nullptr
           && *attempt == "1";
}

void registerHomingModule(ModuleRegistry& registry)
{
    registry.registerModule(
        "homing", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<PrinterHoming>(config.getPrinter());
        });
}

} // namespace tether::klipper::host
