/**
 * @file KlipperDevice.cpp
 * @brief KlipperDevice implementation.
 */

#include "tether/klipper/device/KlipperDevice.hpp"
#include "tether/klipper/protocol/MessageBlock.hpp"
#include "tether/klipper/protocol/Crc16.hpp"
#include "tether/klipper/reliability/SequenceCounter.hpp"
#include "tether/klipper/KlipperLog.hpp"

#include <cstring>

namespace tether::klipper::device {

KlipperDevice::KlipperDevice(std::shared_ptr<transport::IByteStreamTransport> transport,
                               protocol::DataDictionary dict,
                               KlipperDeviceConfig config)
    : transport_(std::move(transport))
    , dict_(std::move(dict))
    , config_(std::move(config))
    , mcuClock_(config_.clockFreqHz)
    , blockReader_(*transport_) {
    commandTable_ = std::make_unique<protocol::CommandTable>(dict_);
    // Build the identify server from the dictionary's wire blob.
#ifdef TETHER_ENABLE_KLIPPER_JSON
    identifyServer_ = std::make_unique<protocol::IdentifyServer>(dict_.toWire());
#else
    identifyServer_ = nullptr;
#endif
    // Create the real-time step scheduler if enabled.
    if (config_.useStepScheduler) {
        stepScheduler_ = std::make_unique<motion::StepScheduler>(config_.clockFreqHz);
    }
    // Compute config CRC from the dictionary wire bytes.
#ifdef TETHER_ENABLE_KLIPPER_JSON
    auto wire = dict_.toWire();
    configCrc_ = protocol::crc16Ccitt(wire);
#else
    configCrc_ = 0;
#endif
    // Register default handlers for core commands.
    enableDefaultCommands();
}

KlipperDevice::~KlipperDevice() = default;

bool KlipperDevice::start() {
    if (!transport_->open()) return false;
    started_ = true;
    return true;
}

void KlipperDevice::pump() {
    if (!started_) return;
    // Use the streaming BlockReader: it reads from the transport and parses
    // complete blocks, handling partial data and (in recovery mode) corrupt
    // blocks transparently. This replaces the manual readAll()+parseBlock()
    // loop and surfaces parse statistics via blockParseStats().
    protocol::MessageBlock block;
    while (blockReader_.readNext(block)) {
        processBlock(block);
    }
}

void KlipperDevice::reset() {
    lastRecvSeq_ = 0;
    shutdown_ = false;
    configFinalized_ = false;
    oidAllocator_.reset();
    steppers_.clear();
    peripherals_.clear();
    stepperBaseClocks_.clear();
    posdrives_.clear();
    blockReader_.reset();
    // Re-register default command handlers (clears any application-registered
    // handlers that may have referenced now-stale state).
    enableDefaultCommands();
}

void KlipperDevice::processBlock(const protocol::MessageBlock& block) {
    // Update last received in-order sequence.
    // Simple in-order check: accept if seq == lastRecvSeq_ + 1 (mod 16) or
    // if this is the first block.
    uint8_t expected = (lastRecvSeq_ + 1) & 0x0F;
    if (block.sequence == expected || (lastRecvSeq_ == 0 && block.sequence == 0 && !receivedFirstBlock_)) {
        lastRecvSeq_ = block.sequence;
        receivedFirstBlock_ = true;
    }
    // Send ack for the received block.
    sendAck(lastRecvSeq_);

    if (block.content.empty()) return;

    // Check for identify command (msgid 1) before dictionary-based decoding,
    // since the identify handshake happens before the dictionary is available
    // on the host side and the identify msgids are hardcoded.
    const uint8_t* p = block.content.data();
    const uint8_t* end = p + block.content.size();
    auto firstMsgid = protocol::decodeMsgId(p, end);
    if (firstMsgid && *firstMsgid == protocol::kMsgIdIdentify) {
        // Parse identify params: offset=%u count=%c
        auto offsetOpt = protocol::decodeParam(p, end);
        auto countOpt = protocol::decodeParam(p, end);
        if (offsetOpt && countOpt) {
            uint32_t offset = static_cast<uint32_t>(*offsetOpt);
            uint8_t count = protocol::clampCast<uint8_t>(*countOpt);
            auto respContent = identifyServer_->buildResponseContent(offset, count);
            auto blockBytes = protocol::buildBlockVec((block.sequence + 1) & 0x0F, respContent);
            size_t written = transport_->write(blockBytes);
            if (written != blockBytes.size()) {
                KLIPPER_LOG_ERROR("KlipperDevice: partial write");
            }
        }
        return;
    }

    // Decode and dispatch commands.
    auto msgs = protocol::decodeMessages(
        dict_, block.content, {protocol::MessageDirection::Command});
    for (const auto& msg : msgs) {
        // Check for get_clock command.
        auto getClockOpt = dict_.lookupCommand("get_clock");
        if (getClockOpt && msg.msgid == *getClockOpt) {
            // Respond with current clock.
            if (getenv("HOMING_DEBUG"))
                std::fprintf(stderr, "[dev] get_clock -> %u\n",
                             mcuClock_.ticks32());
            sendResponse("clock clock=%u", {protocol::ParamValue{static_cast<int32_t>(mcuClock_.ticks32())}});
            continue;
        }
        // Dispatch to registered handlers.
        if (commandTable_) commandTable_->dispatchCommand(msg);
    }
}

void KlipperDevice::sendAck(uint8_t seq) {
    // Klipper ack semantics: outgoing blocks carry the NEXT host sequence
    // the device expects (last received + 1), not the just-received one -
    // the host's serialqueue only completes notifications when the sequence
    // advances past what it sent.
    auto ack = protocol::buildAckBlock((seq + 1) & 0x0F);
    size_t written = transport_->write(ack);
    if (written != ack.size()) {
        KLIPPER_LOG_ERROR("KlipperDevice: partial write");
    }
}

void KlipperDevice::advanceClock(uint32_t deltaTicks) {
    mcuClock_.advanceTo(mcuClock_.ticks32() + deltaTicks);
}

void KlipperDevice::registerPeripheral(uint8_t oid, std::shared_ptr<void> peripheral) {
    peripherals_[oid] = std::move(peripheral);
}

uint8_t KlipperDevice::registerStepper(std::shared_ptr<objects::Stepper> stepper) {
    uint8_t oid = stepper->oid();
    peripherals_[oid] = stepper;
    steppers_[oid] = std::move(stepper);
    return oid;
}

void KlipperDevice::enableDefaultCommands() {
    // allocate_oids count=%c — allocate a block of OIDs.
    onCommand("allocate_oids count=%c",
        [this](const std::vector<protocol::ParamValue>& params) {
            if (params.size() < 1) return;
            uint8_t count = protocol::clampCast<uint8_t>(params[0].integer);
            oidAllocator_.allocateBlock(count);
        });

    // get_config — real klipper protocol: report configuration state,
    // stored crc, shutdown state and move queue depth.  klippy uses this
    // both before sending the config (is_config=0 -> full config follows)
    // and after finalize_config (is_config must become 1).
    onCommand("get_config",
        [this](const std::vector<protocol::ParamValue>&) {
            sendResponse("config is_config=%c crc=%u is_shutdown=%c move_count=%hu",
                {protocol::ParamValue{static_cast<int32_t>(configFinalized_ ? 1 : 0)},
                 protocol::ParamValue{static_cast<int32_t>(configCrc_)},
                 protocol::ParamValue{static_cast<int32_t>(shutdown_ ? 1 : 0)},
                 protocol::ParamValue{static_cast<int32_t>(moveCount_)}});
        });

    // get_uptime — clocksync probes this constantly.
    onCommand("get_uptime",
        [this](const std::vector<protocol::ParamValue>&) {
            uint64_t t = mcuClock_.ticks64();
            sendResponse("uptime high=%u clock=%u",
                {protocol::ParamValue{static_cast<int32_t>(t >> 32)},
                 protocol::ParamValue{static_cast<int32_t>(t)}});
        });

    // get_status — respond with current clock and status byte.
    onCommand("get_status",
        [this](const std::vector<protocol::ParamValue>&) {
            uint8_t status = shutdown_ ? 1 : 0;
            sendResponse("status clock=%u status=%c",
                {protocol::ParamValue{static_cast<int32_t>(mcuClock_.ticks32())},
                 protocol::ParamValue{static_cast<int32_t>(status)}});
        });

    // stepper_get_position oid=%c — upstream firmware always answers
    // this query (klippy:connect asks every stepper for its position).
    // Report the tracked Stepper position; oids without a registered
    // Stepper report 0 rather than leaving the host's query hanging.
    onCommand("stepper_get_position oid=%c",
        [this](const std::vector<protocol::ParamValue>& params) {
            if (params.empty()) return;
            uint8_t oid = protocol::clampCast<uint8_t>(params[0].integer);
            int64_t pos = 0;
            auto it = steppers_.find(oid);
            if (it != steppers_.end())
                pos = it->second->position();
            sendResponse("stepper_position oid=%c pos=%i",
                {params[0],
                 protocol::ParamValue{static_cast<int32_t>(pos)}});
        });

    // shutdown — enter shutdown state.
    onCommand("shutdown",
        [this](const std::vector<protocol::ParamValue>&) {
            shutdown_ = true;
        });

    // emergency_stop — same effect as shutdown for the emulation.
    onCommand("emergency_stop",
        [this](const std::vector<protocol::ParamValue>&) {
            shutdown_ = true;
        });

    // reset / config_reset — klippy issues these for firmware restarts:
    // return to the unconfigured state (a real MCU reboots).
    onCommand("reset",
        [this](const std::vector<protocol::ParamValue>&) {
            reset();
        });
    onCommand("config_reset",
        [this](const std::vector<protocol::ParamValue>&) {
            reset();
        });

    // finalize_config crc=%u — lock config and store the CRC.  A
    // subsequent get_config must report is_config=1 with this crc.
    onCommand("finalize_config crc=%u",
        [this](const std::vector<protocol::ParamValue>& params) {
            if (params.size() < 1) return;
            uint32_t crc = static_cast<uint32_t>(params[0].integer);
            configFinalized_ = true;
            configCrc_ = crc;
        });
}

void KlipperDevice::enableStepperMotion() {
    // If the StepScheduler is enabled, wire its step callback to update
    // the Stepper's position counter (simulating real hardware step pulses).
    if (stepScheduler_) {
        stepScheduler_->setStepCallback([this](uint8_t oid, int8_t dir) {
            auto it = steppers_.find(oid);
            if (it == steppers_.end()) return;
            it->second->step(dir);
        });
        stepScheduler_->start();
    }

    // queue_step oid=%c interval=%u count=%hu add=%hi
    onCommand("queue_step oid=%c interval=%u count=%hu add=%hi",
        [this](const std::vector<protocol::ParamValue>& params) {
            if (params.size() < 4) return;
            uint8_t oid = protocol::clampCast<uint8_t>(params[0].integer);
            auto it = steppers_.find(oid);
            if (it == steppers_.end()) return;
            objects::StepCommand cmd;
            cmd.interval = static_cast<uint32_t>(params[1].integer);
            cmd.count    = protocol::clampCast<uint16_t>(params[2].integer);
            cmd.add      = protocol::clampCast<int16_t>(params[3].integer);
            cmd.dir      = it->second->direction();
            uint32_t start = stepperBaseClocks_.count(oid) ? stepperBaseClocks_[oid] : 0;
            // In passthrough mode without a StepScheduler the Stepper queue
            // is used; otherwise the real-time scheduler owns execution.
            if (!stepScheduler_) {
                it->second->enqueueStep(cmd, start);
            } else {
                stepScheduler_->schedule(oid, cmd, start);
            }
            // Advance the base clock by the total duration of this command so
            // the next queue_step continues seamlessly. With `add`, the
            // interval changes each step: duration = count*interval +
            // add*(count-1)*count/2.
            uint64_t intervalCount = static_cast<uint64_t>(cmd.interval) * static_cast<uint64_t>(cmd.count);
            if (cmd.count > 1) {
                uint64_t addPart = static_cast<uint64_t>(static_cast<int64_t>(cmd.add)) *
                                   static_cast<uint64_t>(cmd.count - 1) * static_cast<uint64_t>(cmd.count) / 2;
                if (addPart > UINT64_MAX - intervalCount) {
                    // Overflow — clamp
                    intervalCount = UINT64_MAX;
                } else {
                    intervalCount += addPart;
                }
            }
            uint64_t dur = intervalCount;
            stepperBaseClocks_[oid] = static_cast<uint32_t>(
                static_cast<uint64_t>(start) + dur);
        });

    // set_next_step_dir oid=%c dir=%c
    onCommand("set_next_step_dir oid=%c dir=%c",
        [this](const std::vector<protocol::ParamValue>& params) {
            if (params.size() < 2) return;
            uint8_t oid = protocol::clampCast<uint8_t>(params[0].integer);
            auto it = steppers_.find(oid);
            if (it == steppers_.end()) return;
            int8_t dir = (params[1].integer == 0) ? -1 : 1;
            it->second->setDirection(dir);
        });

    // reset_step_clock oid=%c clock=%u
    onCommand("reset_step_clock oid=%c clock=%u",
        [this](const std::vector<protocol::ParamValue>& params) {
            if (params.size() < 2) return;
            uint8_t oid = protocol::clampCast<uint8_t>(params[0].integer);
            stepperBaseClocks_[oid] = static_cast<uint32_t>(params[1].integer);
        });
}

uint8_t KlipperDevice::registerPosdrive(std::shared_ptr<objects::Posdrive> posdrive) {
    uint8_t oid = posdrive->oid();
    peripherals_[oid] = posdrive;
    posdrives_[oid] = std::move(posdrive);
    return oid;
}

void KlipperDevice::enablePosdriveMotion() {
    // config_posdrive oid=%c underrun_ticks=%u
    onCommand("config_posdrive oid=%c underrun_ticks=%u",
        [this](const std::vector<protocol::ParamValue>& params) {
            if (params.size() < 2) return;
            uint8_t oid = protocol::clampCast<uint8_t>(params[0].integer);
            uint32_t underrunTicks = static_cast<uint32_t>(params[1].integer);
            auto it = posdrives_.find(oid);
            if (it == posdrives_.end()) {
                // Auto-create the object when the application did not
                // pre-register one with wired output callbacks.
                registerPosdrive(std::make_shared<objects::Posdrive>(oid));
                it = posdrives_.find(oid);
            }
            it->second->setUnderrunTicks(underrunTicks);
        });

    // queue_posdrive oid=%c clock=%u count=%c data=%*s
    onCommand("queue_posdrive oid=%c clock=%u count=%c data=%*s",
        [this](const std::vector<protocol::ParamValue>& params) {
            if (params.size() < 4) return;
            uint8_t oid = protocol::clampCast<uint8_t>(params[0].integer);
            auto it = posdrives_.find(oid);
            if (it == posdrives_.end()) return;
            objects::PosdriveBatch batch;
            batch.firstClock = static_cast<uint32_t>(params[1].integer);
            batch.count = protocol::clampCast<uint8_t>(params[2].integer);
            batch.data = params[3].bytes;
            it->second->enqueueBatch(batch);
        });

    // reset_posdrive_clock oid=%c clock=%u pos=%i
    onCommand("reset_posdrive_clock oid=%c clock=%u pos=%i",
        [this](const std::vector<protocol::ParamValue>& params) {
            if (params.size() < 3) return;
            uint8_t oid = protocol::clampCast<uint8_t>(params[0].integer);
            auto it = posdrives_.find(oid);
            if (it == posdrives_.end()) return;
            uint32_t clock = static_cast<uint32_t>(params[1].integer);
            if (!clock) {
                // clock=0 means "now plus a small setup delay" (mirrors the
                // klipper firmware reset_step_clock/reset_posdrive_clock).
                clock = mcuClock_.ticks32() + mcuClock_.frequency() / 1000;
            }
            it->second->resetAnchor(clock, static_cast<int32_t>(params[2].integer));
        });

    // posdrive_get_position oid=%c -> posdrive_position oid=%c pos=%i
    onCommand("posdrive_get_position oid=%c",
        [this](const std::vector<protocol::ParamValue>& params) {
            if (params.size() < 1) return;
            uint8_t oid = protocol::clampCast<uint8_t>(params[0].integer);
            auto it = posdrives_.find(oid);
            if (it == posdrives_.end()) return;
            int64_t pos = it->second->interpolatedPosition(mcuClock_.ticks32());
            // Report the low 32 bits - the host extends them to its tracked
            // 64 bit position (same scheme as clock32->clock64 conversion).
            sendResponse("posdrive_position oid=%c pos=%i",
                {protocol::ParamValue{static_cast<int32_t>(oid)},
                 protocol::ParamValue{static_cast<int32_t>(pos)}});
        });

    // posdrive_get_queue oid=%c
    //   -> posdrive_queue oid=%c last_clock=%u pos=%i count=%c
    onCommand("posdrive_get_queue oid=%c",
        [this](const std::vector<protocol::ParamValue>& params) {
            if (params.size() < 1) return;
            uint8_t oid = protocol::clampCast<uint8_t>(params[0].integer);
            auto it = posdrives_.find(oid);
            if (it == posdrives_.end()) return;
            const auto& pd = it->second;
            sendResponse("posdrive_queue oid=%c last_clock=%u pos=%i count=%c",
                {protocol::ParamValue{static_cast<int32_t>(oid)},
                 protocol::ParamValue{static_cast<int32_t>(pd->lastEndClock())},
                 protocol::ParamValue{static_cast<int32_t>(pd->lastEndPos())},
                 protocol::ParamValue{static_cast<int32_t>(pd->pendingBatches())}});
        });
}

void KlipperDevice::tickPosdrives() {
    uint32_t now = mcuClock_.ticks32();
    for (auto& [oid, pd] : posdrives_) {
        pd->tick(now);
        if (pd->underrunError() && !shutdown_) {
            shutdown_ = true;
            KLIPPER_LOG_ERROR("KlipperDevice: posdrive queue underrun");
        }
    }
}

size_t KlipperDevice::tickStepScheduler() {
    if (!stepScheduler_) return 0;
    return stepScheduler_->tick();
}

void KlipperDevice::onCommand(const std::string& formatStr, protocol::CommandHandler handler) {
    auto msgidOpt = dict_.lookupCommand(formatStr);
    if (!msgidOpt || !commandTable_) return;
    commandTable_->registerCommand(*msgidOpt, std::move(handler));
}

bool KlipperDevice::sendResponse(const std::string& formatStr,
                                   const std::vector<protocol::ParamValue>& params) {
    auto msgidOpt = dict_.lookupResponse(formatStr);
    if (!msgidOpt) return false;
    std::vector<uint8_t> content;
    if (!protocol::encodeMessage(dict_, *msgidOpt, params, content,
                                 protocol::MessageDirection::Response))
        return false;
    auto blockBytes = protocol::buildBlockVec((lastRecvSeq_ + 1) & 0x0F, content);
    size_t written = transport_->write(blockBytes);
    if (written != blockBytes.size()) {
        KLIPPER_LOG_ERROR("KlipperDevice: partial write");
    }
    return true;
}

} // namespace tether::klipper::device
