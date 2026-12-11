/**
 * @file MotionReport.cpp
 * @brief KLIPPY-031 — klippy/extras/motion_report.py port.
 */

#include "tether/klipper/host/MotionReport.hpp"

#include <algorithm>
#include <map>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/PythonLiteral.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/motion/MotionQueuing.hpp"

namespace tether::klipper::host {

namespace {

std::string asString(const StatusValue& v)
{
    if (const auto* s = std::get_if<std::string>(&v.data))
        return *s;
    return {};
}

double asDouble(const StatusValue& v)
{
    if (const auto* d = std::get_if<double>(&v.data))
        return *d;
    if (const auto* i = std::get_if<int64_t>(&v.data))
        return static_cast<double>(*i);
    return 0.;
}

StatusList makeTuple3(int64_t a, int64_t b, int64_t c)
{
    StatusList l;
    l.items.push_back(statusInt(a));
    l.items.push_back(statusInt(b));
    l.items.push_back(statusInt(c));
    return l;
}

} // namespace

// ---------------------------------------------------------------------------
// DumpStepper
// ---------------------------------------------------------------------------

DumpStepper::DumpStepper(Printer* printer, MCUStepper* mcuStepper)
    : printer_(printer), mcuStepper_(mcuStepper)
{
    // Upstream: BatchBulkHelper + mux endpoint
    // motion_report/dump_stepper (key "name" = stepper name).
    batchBulk_ = std::make_unique<BatchBulkHelper>(
        *printer,
        [this](double eventtime) { return batchTask(eventtime); });
    StatusList header;
    header.items.push_back(statusString("interval"));
    header.items.push_back(statusString("count"));
    header.items.push_back(statusString("add"));
    StatusMap apiResp;
    apiResp.items["header"] = statusArray(std::move(header));
    batchBulk_->addMuxEndpoint("motion_report/dump_stepper", "name",
                               mcuStepper->getName(), std::move(apiResp));
}

Task<StatusMap> DumpStepper::batchTask(double eventtime)
{
    StatusValue v = processBatch(eventtime);
    StatusMap out;
    if (const auto* m =
            std::get_if<std::unique_ptr<StatusMap>>(&v.data))
        out = cloneStatusMap(**m);
    co_return out;
}

std::pair<std::vector<motion::PullHistorySteps>,
          std::vector<std::vector<motion::PullHistorySteps>>>
DumpStepper::getStepQueue(uint64_t startClock, uint64_t endClock)
{
    constexpr int kBatch = 128;
    std::vector<std::vector<motion::PullHistorySteps>> batches;
    while (true) {
        auto data = mcuStepper_->dumpSteps(kBatch, startClock, endClock);
        if (data.empty())
            break;
        const size_t count = data.size();
        batches.push_back(std::move(data));
        if (count < static_cast<size_t>(kBatch))
            break;
        endClock = batches.back()[count - 1].firstClock;
    }
    std::reverse(batches.begin(), batches.end());
    std::vector<motion::PullHistorySteps> flat;
    for (auto& b : batches)
        for (auto it = b.rbegin(); it != b.rend(); ++it)
            flat.push_back(*it);
    return {std::move(flat), std::move(batches)};
}

void DumpStepper::logSteps(
    const std::vector<motion::PullHistorySteps>& data)
{
    if (data.empty())
        return;
    std::string out = "Dumping stepper '" + mcuStepper_->getName() + "' (" +
                      mcuStepper_->getMcu()->name() + ") " +
                      std::to_string(data.size()) + " queue_step:";
    for (size_t i = 0; i < data.size(); ++i) {
        const auto& s = data[i];
        out += "\nqueue_step " + std::to_string(i) + ": t=" +
               std::to_string(s.firstClock) +
               " p=" + std::to_string(s.startPosition) +
               " i=" + std::to_string(s.interval) +
               " c=" + std::to_string(s.stepCount) +
               " a=" + std::to_string(s.add);
    }
    printer_->log(out + "\n");
}

StatusValue DumpStepper::processBatch(double /*eventtime*/)
{
    auto [data, cdata] = getStepQueue(lastBatchClock_, 1ull << 63);
    if (data.empty())
        return StatusValue{};
    for (size_t i = 0; i < data.size(); ++i) {
        if (data[i].stepCount == 0) {
            // End block on a set_position marker to simplify timing
            data.resize(i + 1);
            break;
        }
    }
    Mcu* mcu = mcuStepper_->getMcu();
    const auto& first = data.front();
    const uint64_t firstClock = first.firstClock;
    const double firstTime = mcu->clockToPrintTime(firstClock);
    const auto& last = data.back();
    const uint64_t lastClock = last.lastClock;
    const double lastTime = mcu->clockToPrintTime(lastClock);
    lastBatchClock_ = lastClock;
    const int64_t mcuPos = first.startPosition;
    const double startPosition =
        mcuStepper_->mcuToCommandedPosition(mcuPos);
    const double stepDist = mcuStepper_->getStepDist();

    StatusList tdata;
    tdata.items.reserve(data.size());
    for (const auto& s : data)
        tdata.items.push_back(statusArray(makeTuple3(
            s.interval, s.stepCount, s.add)));

    StatusMap res;
    res.items["data"] = statusArray(std::move(tdata));
    res.items["start_position"] = statusDouble(startPosition);
    res.items["start_mcu_position"] = statusInt(mcuPos);
    res.items["step_distance"] = statusDouble(stepDist);
    res.items["first_clock"] = statusInt(static_cast<int64_t>(firstClock));
    res.items["first_step_time"] = statusDouble(firstTime);
    res.items["last_clock"] = statusInt(static_cast<int64_t>(lastClock));
    res.items["last_step_time"] = statusDouble(lastTime);
    return statusObject(std::move(res));
}

// ---------------------------------------------------------------------------
// DumpTrapQ
// ---------------------------------------------------------------------------

DumpTrapQ::DumpTrapQ(Printer* printer, const std::string& name, motion::TrapQ* trapq)
    : printer_(printer)
    , name_(name)
    , trapq_(trapq)
    , motionQueuing_(nullptr)
{
    auto mq = printer->lookupObject("motion_queuing", nullptr);
    motionQueuing_ = mq ? dynamic_cast<motion::MotionQueuing*>(mq.get())
                        : nullptr;
    // Upstream: BatchBulkHelper + mux endpoint
    // motion_report/dump_trapq (key "name" = trapq name).
    batchBulk_ = std::make_unique<BatchBulkHelper>(
        *printer,
        [this](double eventtime) { return batchTask(eventtime); });
    StatusList header;
    for (const char* h : {"time", "duration", "start_velocity",
                          "acceleration", "start_position", "direction"})
        header.items.push_back(statusString(h));
    StatusMap apiResp;
    apiResp.items["header"] = statusArray(std::move(header));
    batchBulk_->addMuxEndpoint("motion_report/dump_trapq", "name", name,
                               std::move(apiResp));
}

Task<StatusMap> DumpTrapQ::batchTask(double eventtime)
{
    StatusValue v = processBatch(eventtime);
    StatusMap out;
    if (const auto* m =
            std::get_if<std::unique_ptr<StatusMap>>(&v.data))
        out = cloneStatusMap(**m);
    co_return out;
}

std::pair<std::vector<motion::PullMove>,
          std::vector<std::vector<motion::PullMove>>>
DumpTrapQ::extractTrapq(double startTime, double endTime)
{
    constexpr int kBatch = 128;
    std::vector<std::vector<motion::PullMove>> batches;
    while (true) {
        std::vector<motion::PullMove> data(kBatch);
        int count = trapq_->extractOld(data.data(), kBatch, startTime,
                                       endTime);
        data.resize(count);
        if (count == 0)
            break;
        batches.push_back(std::move(data));
        if (count < kBatch)
            break;
        endTime = batches.back()[count - 1].printTime;
    }
    std::reverse(batches.begin(), batches.end());
    std::vector<motion::PullMove> flat;
    for (auto& b : batches)
        for (auto it = b.rbegin(); it != b.rend(); ++it)
            flat.push_back(*it);
    return {std::move(flat), std::move(batches)};
}

void DumpTrapQ::logTrapq(const std::vector<motion::PullMove>& data)
{
    if (data.empty())
        return;
    std::string out = "Dumping trapq '" + name_ + "' " +
                      std::to_string(data.size()) + " moves:";
    for (size_t i = 0; i < data.size(); ++i) {
        const auto& m = data[i];
        out += "\nmove " + std::to_string(i) + ": pt=" +
               std::to_string(m.printTime) + " mt=" +
               std::to_string(m.moveT) + " sv=" +
               std::to_string(m.startV) + " a=" +
               std::to_string(m.accel) +
               " sp=(" + std::to_string(m.startX) + "," +
               std::to_string(m.startY) + "," + std::to_string(m.startZ) +
               ") ar=(" + std::to_string(m.xR) + "," +
               std::to_string(m.yR) + "," + std::to_string(m.zR) + ")";
    }
    printer_->log(out + "\n");
}

std::pair<std::optional<Coord>, std::optional<double>>
DumpTrapQ::getTrapqPosition(double printTime)
{
    motion::PullMove data[1];
    int count = trapq_->extractOld(data, 1, 0., printTime);
    if (!count)
        return {std::nullopt, std::nullopt};
    const motion::PullMove& m = data[0];
    const double relTime = printTime - m.printTime;
    const double moveTime = std::max(0., std::min(m.moveT, relTime));
    const double dist =
        (m.startV + .5 * m.accel * moveTime) * moveTime;
    Coord pos{m.startX + m.xR * dist, m.startY + m.yR * dist,
              m.startZ + m.zR * dist};
    double velocity = 0.;
    std::optional<double> vel;
    if (relTime >= 0. && relTime <= m.moveT) {
        velocity = m.startV + m.accel * moveTime;
        vel = velocity;
    }
    return {pos, vel};
}

StatusValue DumpTrapQ::processBatch(double /*eventtime*/)
{
    const double qtime = lastBatchMsg_[0] +
                         std::min(lastBatchMsg_[1], 0.100);
    auto [data, cdata] = extractTrapq(qtime, kMotionReportNeverTime);
    // Upstream builds d as tuples of (time, duration, start_velocity,
    // accel, start_position, direction).
    std::vector<std::vector<double>> d;
    d.reserve(data.size());
    for (const auto& m : data) {
        d.push_back({m.printTime, m.moveT, m.startV, m.accel,
                     m.startX, m.startY, m.startZ, m.xR, m.yR, m.zR});
    }
    if (!d.empty() && motionQueuing_) {
        const auto startDripTime = motionQueuing_->checkDripTiming();
        if (startDripTime.has_value()) {
            // If homing, delay sending trapq entries that may change
            while (!d.empty() &&
                   d.back()[0] + d.back()[1] >= *startDripTime)
                d.pop_back();
        }
    }
    if (!d.empty() &&
        d.front() == lastBatchMsg_)
        d.erase(d.begin());
    if (d.empty())
        return StatusValue{};
    lastBatchMsg_ = d.back();

    StatusList items;
    items.items.reserve(d.size());
    for (auto& row : d) {
        // Upstream tuple: (time, duration, start_velocity, acceleration,
        //                  start_position, direction)
        StatusList r;
        r.items.push_back(statusDouble(row[0]));
        r.items.push_back(statusDouble(row[1]));
        r.items.push_back(statusDouble(row[2]));
        r.items.push_back(statusDouble(row[3]));
        StatusList sp, dr;
        sp.items.push_back(statusDouble(row[4]));
        sp.items.push_back(statusDouble(row[5]));
        sp.items.push_back(statusDouble(row[6]));
        dr.items.push_back(statusDouble(row[7]));
        dr.items.push_back(statusDouble(row[8]));
        dr.items.push_back(statusDouble(row[9]));
        r.items.push_back(statusArray(std::move(sp)));
        r.items.push_back(statusArray(std::move(dr)));
        items.items.push_back(statusArray(std::move(r)));
    }
    StatusMap res;
    res.items["data"] = statusArray(std::move(items));
    return statusObject(std::move(res));
}

// ---------------------------------------------------------------------------
// PrinterMotionReport
// ---------------------------------------------------------------------------

PrinterMotionReport::PrinterMotionReport(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , printer_(config.getPrinter())
{
    // Populate 'trapq' and 'steppers' in get_status result
    StatusList steppers, trapq;
    for (const auto& [name, ds] : steppers_)
        steppers.items.push_back(statusString(name));
    for (const auto& [name, dt] : dtrapqs_)
        trapq.items.push_back(statusString(name));
    std::sort(steppers.items.begin(), steppers.items.end(),
              [](const StatusValue& a, const StatusValue& b) {
                  return asString(a) < asString(b);
              });
    std::sort(trapq.items.begin(), trapq.items.end(),
              [](const StatusValue& a, const StatusValue& b) {
                  return asString(a) < asString(b);
              });
    // Upstream initializes live_position to gcode.Coord((0., 0., 0.)).
    {
        StatusList zeros;
        zeros.items.push_back(statusDouble(0.));
        zeros.items.push_back(statusDouble(0.));
        zeros.items.push_back(statusDouble(0.));
        lastStatus_.items["live_position"] = statusArray(std::move(zeros));
    }
    lastStatus_.items["live_velocity"] = statusDouble(0.);
    lastStatus_.items["live_extruder_velocity"] = statusDouble(0.);
    lastStatus_.items["steppers"] = statusArray(std::move(steppers));
    lastStatus_.items["trapq"] = statusArray(std::move(trapq));

    printer_->registerEventHandler("klippy:connect",
                                   [this](const EventArgs&) {
                                       onConnect();
                                       return StatusValue{};
                                   });
    printer_->registerEventHandler(
        "klippy:analyze_shutdown",
        [this](const EventArgs& args) {
            handleAnalyzeShutdown(args);
            return StatusValue{};
        });
}

void PrinterMotionReport::registerStepper(ConfigWrapper& /*config*/,
                                          MCUStepper* stepper)
{
    steppers_[stepper->getName()] =
        std::make_unique<DumpStepper>(printer_, stepper);
}

void PrinterMotionReport::onConnect()
{
    // Lookup toolhead trapq
    auto thObj = printer_->lookupObject("toolhead", nullptr);
    auto* th = thObj ? dynamic_cast<ToolHead*>(thObj.get()) : nullptr;
    if (th) {
        if (motion::TrapQ* tq = th->getTrapq())
            dtrapqs_["toolhead"] =
                std::make_unique<DumpTrapQ>(printer_, "toolhead", tq);
    }
    // Lookup extruder trapqs
    for (int i = 0; i < 99; ++i) {
        std::string ename = i == 0 ? "extruder" : "extruder" + std::to_string(i);
        auto eo = printer_->lookupObject(ename, nullptr);
        if (!eo)
            break;
        // Extruder trapq accessor is provided by the extruder kinematics
        // (KLIPPY-033); objects without one are skipped.
        auto* asTrapper = dynamic_cast<TrapqProvider*>(eo.get());
        if (!asTrapper || !asTrapper->getTrapq())
            break;
        dtrapqs_[ename] = std::make_unique<DumpTrapQ>(
            printer_, ename, asTrapper->getTrapq());
    }
    // Lookup manual_stepper trapqs (upstream lookup_objects loop)
    for (auto& [msname, ms] : printer_->lookupObjects("manual_stepper")) {
        auto* asTrapper = dynamic_cast<TrapqProvider*>(ms.get());
        if (asTrapper && asTrapper->getTrapq())
            dtrapqs_[msname] = std::make_unique<DumpTrapQ>(
                printer_, msname, asTrapper->getTrapq());
    }
    // Populate 'trapq' and 'steppers' in get_status result
    StatusList steppers, trapq;
    for (const auto& [name, ds] : steppers_)
        steppers.items.push_back(statusString(name));
    for (const auto& [name, dt] : dtrapqs_)
        trapq.items.push_back(statusString(name));
    std::sort(steppers.items.begin(), steppers.items.end(),
              [](const StatusValue& a, const StatusValue& b) {
                  return asString(a) < asString(b);
              });
    std::sort(trapq.items.begin(), trapq.items.end(),
              [](const StatusValue& a, const StatusValue& b) {
                  return asString(a) < asString(b);
              });
    lastStatus_.items["steppers"] = statusArray(std::move(steppers));
    lastStatus_.items["trapq"] = statusArray(std::move(trapq));
}

void PrinterMotionReport::dumpShutdown(
    const std::vector<DumpStepper*>& dsteppers, double shutdownTime,
    double duration)
{
    const double startTime = shutdownTime - duration;
    const double endTime = shutdownTime + duration;
    // Log stepper queue_steps on mcu that started shutdown (if any)
    for (DumpStepper* dstepper : dsteppers) {
        Mcu* mcu = dstepper->mcuStepper()->getMcu();
        const int64_t sc = mcu->printTimeToClock(startTime);
        const int64_t ec = mcu->printTimeToClock(endTime);
        uint64_t startClock = sc > 0 ? static_cast<uint64_t>(sc) : 0;
        uint64_t endClock = ec > 0 ? static_cast<uint64_t>(ec) : 0;
        auto [data, cdata] =
            dstepper->getStepQueue(startClock, endClock);
        dstepper->logSteps(data);
    }
    // Log trapqs around time of shutdown
    for (const auto& [name, dtrapq] : dtrapqs_) {
        auto [data, cdata] = dtrapq->extractTrapq(startTime, endTime);
        dtrapq->logTrapq(data);
    }
    // Log estimated toolhead position at time of shutdown
    auto it = dtrapqs_.find("toolhead");
    if (it == dtrapqs_.end())
        return;
    auto [pos, velocity] = it->second->getTrapqPosition(shutdownTime);
    if (pos && pos->size() >= 3) {
        printer_->log("Requested toolhead position at shutdown time " +
                      std::to_string(shutdownTime) + ": (" +
                      std::to_string((*pos)[0]) + "," +
                      std::to_string((*pos)[1]) + "," +
                      std::to_string((*pos)[2]) + ")\n");
    }
}

void PrinterMotionReport::handleAnalyzeShutdown(const EventArgs& args)
{
    if (args.empty())
        return;
    const std::string msg = asString(args[0]);
    StatusMap details;
    if (args.size() > 1) {
        if (const auto* m = std::get_if<std::unique_ptr<StatusMap>>(
                &args[1].data))
            details = cloneStatusMap(**m);
    }
    auto getStr = [&](const char* k) -> std::string {
        auto it = details.items.find(k);
        return it == details.items.end() ? std::string{}
                                         : asString(it->second);
    };
    auto getNum = [&](const char* k) -> double {
        auto it = details.items.find(k);
        return it == details.items.end() ? 0. : asDouble(it->second);
    };
    if (msg == "MCU shutdown") {
        auto mcuObj = printer_->lookupObject(getStr("mcu"), nullptr);
        auto* mcu = mcuObj ? dynamic_cast<Mcu*>(mcuObj.get()) : nullptr;
        if (!mcu || !details.items.count("shutdown_clock"))
            return;
        const uint64_t shutdownClock = static_cast<uint64_t>(
            asDouble(details.items["shutdown_clock"]));
        const double shutdownTime = mcu->clockToPrintTime(shutdownClock);
        std::vector<DumpStepper*> dsteppers;
        for (const auto& [name, ds] : steppers_)
            if (ds->mcuStepper()->getMcu() == mcu)
                dsteppers.push_back(ds.get());
        dumpShutdown(dsteppers, shutdownTime);
        return;
    }
    if (msg == "Internal error in stepcompress") {
        printer_->log("stepcompress error info: " +
                      (args.size() > 1 ? statusValueToJson(args[1])
                                       : std::string{}) +
                      "\n");
        if (!details.items.count("step_gen_time"))
            return;
        std::vector<DumpStepper*> dsteppers;
        auto it = steppers_.find(getStr("queue_name"));
        if (it != steppers_.end())
            dsteppers.push_back(it->second.get());
        dumpShutdown(dsteppers, getNum("step_gen_time"), 1.0);
    }
}

StatusMap PrinterMotionReport::getStatus(double eventtime)
{
    if (eventtime < nextStatusTime_ || dtrapqs_.empty())
        return cloneStatusMap(lastStatus_);
    nextStatusTime_ = eventtime + kMotionReportStatusRefreshTime;
    double xyzVelocity = 0., eVelocity = 0.;
    // Calculate current requested toolhead position
    StatusList livePos;
    livePos.items.push_back(statusDouble(0.));
    livePos.items.push_back(statusDouble(0.));
    livePos.items.push_back(statusDouble(0.));
    auto mcuObj = printer_->lookupObject("mcu", nullptr);
    auto* mcu = mcuObj ? dynamic_cast<Mcu*>(mcuObj.get()) : nullptr;
    double printTime = 0.;
    if (mcu)
        printTime = mcu->estimatedPrintTime(eventtime);
    auto thIt = dtrapqs_.find("toolhead");
    if (thIt != dtrapqs_.end() && mcu) {
        auto [pos, velocity] =
            thIt->second->getTrapqPosition(printTime);
        if (pos && pos->size() >= 3) {
            livePos.items[0] = statusDouble((*pos)[0]);
            livePos.items[1] = statusDouble((*pos)[1]);
            livePos.items[2] = statusDouble((*pos)[2]);
            xyzVelocity = velocity.value_or(0.);
        }
    }
    // Calculate requested position of extra axes
    auto thObj = printer_->lookupObject("toolhead", nullptr);
    auto* th = thObj ? dynamic_cast<ToolHead*>(thObj.get()) : nullptr;
    if (th) {
        const auto& extraAxes = th->extraAxes();
        while (livePos.items.size() < 3 + extraAxes.size())
            livePos.items.push_back(statusDouble(0.));
        for (size_t eaIndex = 0; eaIndex < extraAxes.size(); ++eaIndex) {
            auto* ea = extraAxes[eaIndex];
            if (!ea)
                continue;
            const std::string eaname = ea->getName();
            auto eIt = dtrapqs_.find(eaname);
            if (eIt == dtrapqs_.end() || !mcu)
                continue;
            auto [pos, velocity] =
                eIt->second->getTrapqPosition(printTime);
            if (pos && !pos->empty()) {
                const size_t idx = 3 + eaIndex;
                if (idx < livePos.items.size())
                    livePos.items[idx] = statusDouble((*pos)[0]);
                if (eaIndex == 0)
                    eVelocity = velocity.value_or(0.);
            }
        }
    }
    // Report status
    lastStatus_.items["live_position"] = statusArray(std::move(livePos));
    lastStatus_.items["live_velocity"] = statusDouble(xyzVelocity);
    lastStatus_.items["live_extruder_velocity"] = statusDouble(eVelocity);
    return cloneStatusMap(lastStatus_);
}

} // namespace tether::klipper::host
