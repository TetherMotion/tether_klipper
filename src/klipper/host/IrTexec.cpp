/**
 * @file IrTexec.cpp
 * @brief [ir_texec] module — TEXEC block scheduling for TMIR documents.
 */

#include "tether/klipper/host/IrTexec.hpp"

#include <fstream>
#include <iterator>

#include "tether/export/MotionIRCodec.hpp"
#include "tether/export/MotionIRCompiler.hpp"  // irEvaluatePosition
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/Extruder.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Kinematics.hpp"
#include "tether/klipper/host/MCUStepper.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/ToolHead.hpp"

namespace tether::klipper::host {

IrTexec::IrTexec(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , printer_(config.getPrinter())
{
    const auto file = config.getOr("file", std::nullopt);
    if (file && !file->empty()) {
        std::ifstream in(*file, std::ios::binary);
        if (!in) {
            docError_ = "cannot open IR file: " + *file;
        } else {
            const std::string bytes((std::istreambuf_iterator<char>(in)),
                                    std::istreambuf_iterator<char>());
            auto dec = GCodeExport::irDecodeBinary(
                std::span<const std::uint8_t>(
                    reinterpret_cast<const std::uint8_t*>(bytes.data()),
                    bytes.size()));
            if (!dec.ok) {
                docError_ = "IR decode failed: " + dec.error;
            } else {
                router_.setDocument(std::move(dec.document));
                docLoaded_ = true;
            }
        }
    }

    auto gcode = std::dynamic_pointer_cast<GcodeDispatch>(
        printer_->lookupObject("gcode"));
    if (gcode)
        gcode->registerCommand(
            "TEXEC",
            [this](GcodeCommand& g) { cmdTexec(g); },
            false, "Execute a TMIR motion IR block");
}

IrTexec::~IrTexec()
{
    router_.detachAll();
}

void IrTexec::ensureAttached()
{
    if (attached_)
        return;
    if (!docLoaded_)
        throw CommandError(docError_.empty()
                               ? "TEXEC: no IR document loaded ([ir_texec] file=)"
                               : "TEXEC: " + docError_);

    auto thObj = printer_->lookupObject("toolhead");
    toolhead_ = dynamic_cast<ToolHead*>(thObj.get());
    if (!toolhead_)
        throw CommandError("TEXEC: toolhead object not available");

    // Attach every kinematics stepper. All-or-nothing: a stepper that
    // cannot take the dispatch callback would evaluate IR carriers
    // through its trapezoid kinematics and generate garbage steps.
    Kinematics* kin = toolhead_->getKinematics();
    if (!kin)
        throw CommandError("TEXEC: toolhead has no kinematics");
    std::size_t attached = 0;
    for (MCUStepper* s : kin->getSteppers()) {
        if (!s || !s->getStepperKinematics())
            continue;
        if (!router_.attachStepper(*s->getStepperKinematics(), false))
            throw CommandError("TEXEC: unsupported kinematics on stepper '" +
                               s->getName() + "' (non-cartesian projection)");
        ++attached;
    }
    if (attached == 0)
        throw CommandError("TEXEC: no toolhead steppers found");

    // Active extruder stepper (E channel, relative mode).
    if (auto* ea = toolhead_->getExtruder()) {
        if (auto* ext = dynamic_cast<PrinterExtruder*>(ea)) {
            if (auto* es = ext->extruderStepper()) {
                if (auto* sk = es->stepper()
                        ? es->stepper()->getStepperKinematics()
                        : nullptr) {
                    if (!router_.attachStepper(*sk, true))
                        throw CommandError(
                            "TEXEC: cannot attach extruder stepper '" +
                            es->stepper()->getName() + "'");
                }
            }
        }
    }
    attached_ = true;
}

void IrTexec::plannedToolheadPos(double& x, double& y, double& z)
{
    motion::TrapQ* tq = toolhead_->getTrapq();
    if (tq) {
        tq->checkSentinels();
        const auto& moves = tq->moves();
        // Tail sentinel startPos = cartesian end of the last queued move.
        if (moves.size() > 2) {
            const auto& tail = moves.back();
            if (tail.printTime == motion::kNeverTime
                || tail.printTime > 0.) {
                x = tail.startPos.x;
                y = tail.startPos.y;
                z = tail.startPos.z;
                return;
            }
        }
    }
    const auto p = toolhead_->getPosition();
    if (p.size() >= 3) {
        x = p[0];
        y = p[1];
        z = p[2];
    }
}

void IrTexec::cmdTexec(GcodeCommand& g)
{
    ensureAttached();
    // Extended params (getExtendedParams ran in the registerCommand
    // wrapper): TEXEC ID=<blockId>.
    const std::int64_t id64 = g.getInt("ID");
    if (id64 < 0 || id64 > 0xFFFFFFFFll)
        throw CommandError("TEXEC: block id out of range");
    const std::uint32_t id = static_cast<std::uint32_t>(id64);
    const GCodeExport::IrBlock* block = router_.findBlock(id);
    if (!block)
        throw CommandError("TEXEC: unknown IR block id " +
                           std::to_string(id));

    // Flush pending lookahead moves into the trapqs so the carrier is
    // appended strictly after all previously queued motion.
    toolhead_->flushStepGeneration();

    // Cartesian frame offset: align the IR document's coordinate frame
    // with the toolhead's planned position at this block's start.
    // Refreshed per block so native XYZ moves between blocks are
    // absorbed; constant within a block.
    double px, py, pz;
    plannedToolheadPos(px, py, pz);
    auto streamAt = [&](const char* name) -> double {
        for (const auto& s : block->streams) {
            if (s.channelIndex >= router_.document()->channels.size())
                continue;
            if (router_.document()->channels[s.channelIndex].name == name)
                return GCodeExport::irEvaluatePosition(s.knots, 0.0);
        }
        return 0.;
    };
    router_.setCartesianOffset(px - streamAt("X"),
                               py - streamAt("Y"),
                               pz - streamAt("Z"));

    // Schedule time = end of the last queued move (the trapq tail),
    // which is exactly where the lookahead left off.
    motion::TrapQ* tq = toolhead_->getTrapq();
    tq->checkSentinels();
    double scheduleTime = toolhead_->printTime();
    {
        const auto& moves = tq->moves();
        if (moves.size() > 2) {
            const double tailT = moves.back().printTime;
            if (tailT == motion::kNeverTime)
                scheduleTime = -1.;  // empty queue marker — fall back
            else if (tailT > 0.)
                scheduleTime = tailT;
        }
    }
    if (!(scheduleTime >= 0.))
        scheduleTime = toolhead_->printTime();

    // Active extruder's trapq (nullptr when no extruder).
    motion::TrapQ* etq = nullptr;
    if (auto* ea = toolhead_->getExtruder()) {
        if (auto* ext = dynamic_cast<PrinterExtruder*>(ea))
            etq = ext->getTrapq();
    }

    if (!router_.scheduleBlock(id, scheduleTime, *tq, etq))
        throw CommandError("TEXEC: failed to schedule IR block " +
                           std::to_string(id));

    if (g.responder())
        g.responder()->respondInfo("// TEXEC " + std::to_string(id)
                                   + " scheduled");
}

void registerIrTexecModule(ModuleRegistry& registry)
{
    registry.registerModule(
        kIrTexecModuleName, ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<IrTexec>(config);
        });
}

} // namespace tether::klipper::host
