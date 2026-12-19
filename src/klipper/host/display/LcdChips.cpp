// LcdChips.cpp — master port of the LCD chip drivers in
// klippy/extras/display/ (pinned Klipper commit ce7002b):
//   hd44780.py, hd44780_spi.py, aip31068_spi.py, st7920.py
//   (ST7920 + EmulatedST7920), uc1701.py (UC1701 + SSD1306 + SH1106).
//
// All chips implement the LcdChip interface from DisplayModules.hpp.
// Framebuffer diff batching, init sequences, and MCU command formats
// follow upstream verbatim.

#include "DisplayInternal.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "Font8x14.hpp"

#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/McuCommands.hpp"
#include "tether/klipper/host/McuI2c.hpp"
#include "tether/klipper/host/McuSpi.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/protocol/CommandTable.hpp"

namespace tether::klipper::host::display {
namespace {

/// Upstream BACKGROUND_PRIORITY_CLOCK = 0x7fffffff00000000.
constexpr int64_t kBackgroundPriorityClock =
    static_cast<int64_t>(0x7fffffff00000000ULL);

/// Integer ParamValue for wire commands.
protocol::ParamValue pi(int64_t v)
{
    protocol::ParamValue pv;
    pv.integer = static_cast<int32_t>(v);
    pv.isInteger = true;
    return pv;
}

/// Byte-buffer ParamValue for wire commands.
protocol::ParamValue pb(const std::vector<uint8_t>& bytes)
{
    protocol::ParamValue pv;
    pv.bytes = bytes;
    pv.isInteger = false;
    return pv;
}

PrinterPins* printerPins(Printer* printer)
{
    auto obj = printer->lookupObject("pins", nullptr);
    auto* ppins = dynamic_cast<PrinterPins*>(obj.get());
    if (ppins == nullptr)
        throw PinError("pins object not available");
    return ppins;
}

// ---------------------------------------------------------------------------
// Bus helpers (upstream klippy/extras/bus.py)
// ---------------------------------------------------------------------------

/**
 * @brief Upstream bus.MCU_bus_digital_out — a raw config_digital_out +
 * update_digital_out pin helper (NOT a full pin object).
 */
class BusDigitalOut {
public:
    BusDigitalOut(Mcu& mcu, const std::string& pinDesc,
                  std::optional<uint32_t> cmdQueue = std::nullopt,
                  int value = 0)
        : mcu_(mcu)
    {
        PrinterPins* ppins = printerPins(mcu_.printer());
        PinParams pinParams = ppins->lookupPin(pinDesc);
        if (pinParams.chip != &mcu_)
            throw PinError("Pin " + pinDesc + " must be on mcu " +
                           mcu_.name());
        pin_ = pinParams.pin;
        oid_ = mcu_.createOid();
        char buf[256];
        std::snprintf(buf, sizeof(buf),
                      "config_digital_out oid=%d pin=%s value=%d"
                      " default_value=%d max_duration=%d",
                      oid_, pin_.c_str(), value, value, 0);
        mcu_.addConfigCmd(buf);
        mcu_.registerConfigCallback([this] { buildConfig(); });
        cmdQueue_ = cmdQueue.value_or(mcu_.allocCommandQueue());
    }

    Mcu& mcu() const { return mcu_; }
    uint32_t commandQueue() const { return cmdQueue_; }

    /// Upstream update_digital_out(value, minclock=0, reqclock=0).
    void updateDigitalOut(bool value, int64_t minClock = 0,
                          int64_t reqClock = 0)
    {
        if (!updatePinCmd_.has_value()) {
            // Pre-config: send setup message via mcu initialization.
            char buf[128];
            std::snprintf(buf, sizeof(buf),
                          "update_digital_out oid=%d value=%d",
                          oid_, value ? 1 : 0);
            mcu_.addConfigCmd(buf);
            return;
        }
        updatePinCmd_->send({pi(oid_), pi(value ? 1 : 0)}, minClock,
                            reqClock);
    }

private:
    void buildConfig()
    {
        updatePinCmd_ = mcu_.lookupCommand(
            "update_digital_out oid=%c value=%c", cmdQueue_);
    }

    Mcu& mcu_;
    int oid_ = 0;
    std::string pin_;
    uint32_t cmdQueue_ = 0;
    std::optional<McuCommand> updatePinCmd_;
};

/// Upstream st7920.EnableHelper — toggle en pin at init.
class EnableHelper {
public:
    EnableHelper(Mcu& mcu, const std::string& pinDesc,
                 uint32_t cmdQueue)
        : mcu_(mcu)
        , pin_(std::make_unique<BusDigitalOut>(mcu, pinDesc, cmdQueue))
    {
    }

    void init()
    {
        double curtime = mcu_.printer()->reactor().monotonic();
        double printTime = mcu_.estimatedPrintTime(curtime);
        int64_t minclock = mcu_.printTimeToClock(printTime + .100);
        pin_->updateDigitalOut(false, minclock);
        minclock = mcu_.printTimeToClock(printTime + .200);
        pin_->updateDigitalOut(true, minclock);
        // Force a delay to any subsequent commands on the command queue.
        minclock = mcu_.printTimeToClock(printTime + .300);
        pin_->updateDigitalOut(true, minclock);
    }

private:
    Mcu& mcu_;
    std::unique_ptr<BusDigitalOut> pin_;
};

/// Upstream uc1701.ResetHelper.
class ResetHelper {
public:
    ResetHelper(Mcu& mcu, std::optional<std::string> pinDesc,
                uint32_t cmdQueue)
        : mcu_(mcu)
    {
        if (pinDesc.has_value())
            pin_ = std::make_unique<BusDigitalOut>(mcu, *pinDesc, cmdQueue);
    }

    void init()
    {
        if (!pin_)
            return;
        double curtime = mcu_.printer()->reactor().monotonic();
        double printTime = mcu_.estimatedPrintTime(curtime);
        int64_t minclock = mcu_.printTimeToClock(printTime + .100);
        pin_->updateDigitalOut(false, minclock);
        minclock = mcu_.printTimeToClock(printTime + .200);
        pin_->updateDigitalOut(true, minclock);
        minclock = mcu_.printTimeToClock(printTime + .300);
        pin_->updateDigitalOut(true, minclock);
    }

private:
    Mcu& mcu_;
    std::unique_ptr<BusDigitalOut> pin_;
};

// ---------------------------------------------------------------------------
// Glyph extraction helpers (display_glyph icon5x8 / icon16x16 StatusMaps)
// ---------------------------------------------------------------------------

/// icon5x8 -> (slot, idata[8])
struct Glyph5x8 {
    int slot = 0;
    std::vector<uint8_t> bits;
};

std::optional<Glyph5x8> glyph5x8(const StatusMap& glyphData)
{
    auto it = glyphData.items.find("icon5x8");
    if (it == glyphData.items.end())
        return std::nullopt;
    const auto* list =
        std::get_if<std::unique_ptr<StatusList>>(&it->second.data);
    if (!list || (*list)->items.size() != 2)
        return std::nullopt;
    const auto* slot =
        std::get_if<int64_t>(&(*list)->items[0].data);
    if (!slot)
        return std::nullopt;
    const auto* bits = std::get_if<std::unique_ptr<StatusList>>(
        &(*list)->items[1].data);
    if (!bits)
        return std::nullopt;
    Glyph5x8 out;
    out.slot = static_cast<int>(*slot);
    for (const auto& v : (*bits)->items) {
        if (const auto* i = std::get_if<int64_t>(&v.data))
            out.bits.push_back(static_cast<uint8_t>(*i));
        else if (const auto* d = std::get_if<double>(&v.data))
            out.bits.push_back(static_cast<uint8_t>(*d));
    }
    if (out.bits.size() != 8)
        return std::nullopt;
    return out;
}

/// icon16x16 -> (icon1[16], icon2[16])
struct Glyph16x16 {
    std::vector<uint8_t> icon1;
    std::vector<uint8_t> icon2;
};

std::optional<Glyph16x16> glyph16x16(const StatusMap& glyphData)
{
    auto it = glyphData.items.find("icon16x16");
    if (it == glyphData.items.end())
        return std::nullopt;
    const auto* pair =
        std::get_if<std::unique_ptr<StatusList>>(&it->second.data);
    if (!pair || (*pair)->items.size() != 2)
        return std::nullopt;
    Glyph16x16 out;
    for (int half = 0; half < 2; ++half) {
        const auto* rows = std::get_if<std::unique_ptr<StatusList>>(
            &(*pair)->items[half].data);
        if (!rows || (*rows)->items.size() != 16)
            return std::nullopt;
        std::vector<uint8_t>& dst = half == 0 ? out.icon1 : out.icon2;
        for (const auto& v : (*rows)->items) {
            if (const auto* i = std::get_if<int64_t>(&v.data))
                dst.push_back(static_cast<uint8_t>(*i));
            else if (const auto* d = std::get_if<double>(&v.data))
                dst.push_back(static_cast<uint8_t>(*d));
        }
    }
    return out;
}

/// Diff positions between two equal-length buffers (upstream diffs list).
/// mergeDistance is 4 for the HD44780/AiP family, 5 for ST7920/UC1701.
std::vector<std::pair<int, int>> fbDiffs(const std::vector<uint8_t>& next,
                                         const std::vector<uint8_t>& old,
                                         int mergeDistance)
{
    std::vector<std::pair<int, int>> diffs;
    for (size_t i = 0; i < next.size(); ++i) {
        if (next[i] != old[i])
            diffs.push_back({static_cast<int>(i), 1});
    }
    // Batch together changes that are close to each other.
    for (int i = static_cast<int>(diffs.size()) - 2; i >= 0; --i) {
        int pos = diffs[i].first, count = diffs[i].second;
        int nextpos = diffs[i + 1].first, nextcount = diffs[i + 1].second;
        if (pos + mergeDistance >= nextpos && nextcount < 16) {
            diffs[i].second = nextcount + (nextpos - pos);
            diffs.erase(diffs.begin() + i + 1);
        }
    }
    return diffs;
}

/// Upstream TextGlyphs tables (per chip family).
const std::map<std::string, std::string> kTextGlyphsHd = {
    {"right_arrow", std::string(1, '\x7e')},
};
const std::map<std::string, std::string> kTextGlyphsSt = {
    {"right_arrow", std::string(1, '\x1a')},
};
const std::map<std::string, std::string> kTextGlyphsUc = {
    {"right_arrow", std::string(1, '\x1a')},
    {"degrees", std::string(1, '\xf8')},
};

// ---------------------------------------------------------------------------
// HD44780 family (hd44780.py + hd44780_spi.py + aip31068_spi.py share
// framebuffer logic; differences are in the send path and flush format)
// ---------------------------------------------------------------------------

/// Shared framebuffer state for the HD44780-compatible text displays.
class Hd44780Base : public LcdChip {
public:
    explicit Hd44780Base(int lineLength) : lineLength_(lineLength)
    {
        setupBuffers();
    }

    void flush() override
    {
        for (auto& fb : allFbs_) {
            auto* next = fb.next;
            auto* old = fb.old;
            if (*next == *old)
                continue;
            auto diffs = fbDiffs(*next, *old, mergeDistance_);
            for (auto& [pos, count] : diffs) {
                transmitPosition(fb.fbId + pos, *next, pos, count);
            }
            *old = *next;
        }
    }

    void init() override { initImpl(); }

    void writeText(int x, int y, const std::string& data) override
    {
        writeTextBytes(x, y,
                       std::vector<uint8_t>(data.begin(), data.end()));
    }

    int writeGlyph(int x, int y,
                   const std::string& glyphName) override
    {
        auto it = icons_.find(glyphName);
        if (it != icons_.end()) {
            const Glyph5x8& g = it->second;
            writeTextBytes(x, y, {static_cast<uint8_t>(g.slot)});
            std::copy(g.bits.begin(), g.bits.end(),
                      glyphFb_.begin() + g.slot * 8);
            return 1;
        }
        auto tit = kTextGlyphsHd.find(glyphName);
        if (tit != kTextGlyphsHd.end()) {
            writeTextBytes(x, y,
                           std::vector<uint8_t>(tit->second.begin(),
                                                tit->second.end()));
            return 1;
        }
        return 0;
    }

    void writeGraphics(int, int,
                       const std::vector<uint8_t>&) override
    {
        // this display supports only hardcoded or 8 user defined glyphs
    }

    void clear() override
    {
        std::string spaces(2 * lineLength_, ' ');
        std::copy(spaces.begin(), spaces.end(), textFb_[0].begin());
        std::copy(spaces.begin(), spaces.end(), textFb_[1].begin());
    }

    std::pair<int, int> getDimensions() const override
    {
        return {lineLength_, 4};
    }

    void setGlyphs(
        const std::map<std::string, StatusMap>& glyphs) override
    {
        for (const auto& [glyphName, glyphData] : glyphs) {
            auto icon = glyph5x8(glyphData);
            if (icon)
                icons_[glyphName] = std::move(*icon);
        }
    }

protected:
    /// hd44780/hd44780_spi/aip31068 init sequence (same for all three).
    void initImpl()
    {
        double curtime = mcu_->printer()->reactor().monotonic();
        double printTime = mcu_->estimatedPrintTime(curtime);
        std::vector<std::vector<uint8_t>> init;
        if (hd44780ProtocolInit_) {
            init = {{0x33}, {0x33}, {0x32}, {0x28, 0x28, 0x02}};
        } else {
            init = {{0x02}};
        }
        // Reset (set positive direction ; enable display and hide cursor)
        init.push_back({0x06, 0x0c});
        for (size_t i = 0; i < init.size(); ++i) {
            int64_t minclock =
                mcu_->printTimeToClock(printTime + i * .100);
            sendInitCommands(init[i], minclock);
        }
        flush();
    }

    void setupBuffers()
    {
        textFb_[0].assign(2 * lineLength_, ' ');
        textFb_[1].assign(2 * lineLength_, ' ');
        textOld_[0].assign(2 * lineLength_, '~');
        textOld_[1].assign(2 * lineLength_, '~');
        glyphFb_.assign(64, 0);
        glyphOld_.assign(64, '~');
        allFbs_ = {
            {&textFb_[0], &textOld_[0], 0x80},
            {&textFb_[1], &textOld_[1], 0xc0},
            {&glyphFb_, &glyphOld_, 0x40},
        };
    }

    void writeTextBytes(int x, int y, const std::vector<uint8_t>& data)
    {
        std::vector<uint8_t> d = data;
        if (x + static_cast<int>(d.size()) > lineLength_) {
            int keep = lineLength_ - std::min(x, lineLength_);
            if (keep < 0)
                keep = 0;
            d.resize(static_cast<size_t>(keep));
        }
        if (d.empty())
            return;
        int pos = x + ((y & 0x02) >> 1) * lineLength_;
        auto& fb = textFb_[y & 1];
        std::copy(d.begin(), d.end(), fb.begin() + pos);
    }

    // -- chip-specific transmit hooks --------------------------------------
    /// Upstream init-time command send (minclock scheduling).
    virtual void sendInitCommands(const std::vector<uint8_t>& cmds,
                                  int64_t minClock) = 0;
    /// Upstream flush-time "set position" + data send for one diff run.
    virtual void transmitPosition(int posByte, const std::vector<uint8_t>& fb,
                                  int pos, int count) = 0;

    Mcu* mcu_ = nullptr;
    bool hd44780ProtocolInit_ = true;
    int lineLength_ = 20;
    int mergeDistance_ = 4;
    std::vector<uint8_t> textFb_[2];
    std::vector<uint8_t> textOld_[2];
    std::vector<uint8_t> glyphFb_;
    std::vector<uint8_t> glyphOld_;
    struct FbEntry {
        std::vector<uint8_t>* next;
        std::vector<uint8_t>* old;
        int fbId;
    };
    std::vector<FbEntry> allFbs_;
    std::map<std::string, Glyph5x8> icons_;
};

// -- hd44780.py: parallel-port HD44780 ---------------------------------------

class Hd44780 final : public Hd44780Base {
public:
    Hd44780(ConfigWrapper& config)
        : Hd44780Base(readLineLength(config))
    {
        Printer* printer = config.getPrinter();
        PrinterPins* ppins = printerPins(printer);
        static const char* pinNames[] = {"rs", "e", "d4", "d5", "d6", "d7"};
        std::vector<PinParams> pins;
        for (const char* name : pinNames)
            pins.push_back(ppins->lookupPin(
                config.get(std::string(name) + "_pin")));
        hd44780ProtocolInit_ = config.getBoolOr(
            "hd44780_protocol_init", true).value_or(true);
        IPinChip* chip = nullptr;
        for (const auto& pp : pins) {
            if (chip != nullptr && pp.chip != chip)
                throw PinError("hd44780 all pins must be on same mcu");
            chip = pp.chip;
        }
        mcu_ = dynamic_cast<Mcu*>(chip);
        if (mcu_ == nullptr)
            throw PinError("hd44780 pins must be on an mcu");
        for (const auto& pp : pins)
            pinNames_.push_back(pp.pin);
        oid_ = mcu_->createOid();
        mcu_->registerConfigCallback([this] { buildConfig(); });
    }

private:
    static int readLineLength(ConfigWrapper& config)
    {
        static const std::vector<std::pair<int, int>> choices = {
            {16, 16}, {20, 20}};
        return config.getChoiceOr<int, int>("line_length", choices, 20)
            .value_or(20);
    }

    void buildConfig()
    {
        char buf[512];
        std::snprintf(buf, sizeof(buf),
                      "config_hd44780 oid=%d rs_pin=%s e_pin=%s"
                      " d4_pin=%s d5_pin=%s d6_pin=%s d7_pin=%s"
                      " delay_ticks=%lld",
                      oid_, pinNames_[0].c_str(), pinNames_[1].c_str(),
                      pinNames_[2].c_str(), pinNames_[3].c_str(),
                      pinNames_[4].c_str(), pinNames_[5].c_str(),
                      static_cast<long long>(
                          mcu_->secondsToClock(0.000040)));
        mcu_->addConfigCmd(buf);
        uint32_t cmdQueue = mcu_->allocCommandQueue();
        sendCmdsCmd_ = mcu_->lookupCommand(
            "hd44780_send_cmds oid=%c cmds=%*s", cmdQueue);
        sendDataCmd_ = mcu_->lookupCommand(
            "hd44780_send_data oid=%c data=%*s", cmdQueue);
    }

    void sendInitCommands(const std::vector<uint8_t>& cmds,
                          int64_t minClock) override
    {
        sendCmdsCmd_->send({pi(oid_), pb(cmds)}, minClock, 0);
    }

    void transmitPosition(int posByte, const std::vector<uint8_t>& fb,
                          int pos, int count) override
    {
        sendCmdsCmd_->send({pi(oid_), pb({static_cast<uint8_t>(posByte)})},
                           0, kBackgroundPriorityClock);
        sendDataCmd_->send(
            {pi(oid_),
             pb(std::vector<uint8_t>(fb.begin() + pos,
                                     fb.begin() + pos + count))},
            0, kBackgroundPriorityClock);
    }

    int oid_ = 0;
    std::vector<std::string> pinNames_;
    std::optional<McuCommand> sendCmdsCmd_;
    std::optional<McuCommand> sendDataCmd_;
};

// -- hd44780_spi.py ------------------------------------------------------------

class Hd44780Spi final : public Hd44780Base {
public:
    Hd44780Spi(ConfigWrapper& config)
        : Hd44780Base(readLineLength(config))
        , spi_(mcuSpiFromConfig(config, 0, "latch_pin", 100000))
    {
        mcu_ = &spi_->getMcu();
        hd44780ProtocolInit_ = config.getBoolOr(
            "hd44780_protocol_init", true).value_or(true);
    }

private:
    static int readLineLength(ConfigWrapper& config)
    {
        static const std::vector<std::pair<int, int>> choices = {
            {16, 16}, {20, 20}};
        return config.getChoiceOr<int, int>("line_length", choices, 20)
            .value_or(20);
    }

    void send4Bits(uint8_t cmd, bool isData, int64_t minClock)
    {
        uint8_t mask = isData ? dataMask_ : commandMask_;
        spi_->spiSend({static_cast<uint8_t>((cmd & 0xF0) | mask)},
                      minClock, 0);
        spi_->spiSend(
            {static_cast<uint8_t>((cmd & 0xF0) | mask | enableMask_)},
            minClock, 0);
        spi_->spiSend({static_cast<uint8_t>((cmd & 0xF0) | mask)},
                      minClock, 0);
    }

    /// Upstream send(cmds, is_data=False, minclock=0).
    void send(const std::vector<uint8_t>& cmds, bool isData,
              int64_t minClock)
    {
        for (uint8_t data : cmds) {
            send4Bits(data, isData, minClock);
            send4Bits(static_cast<uint8_t>(data << 4), isData, minClock);
        }
    }

    void sendInitCommands(const std::vector<uint8_t>& cmds,
                          int64_t minClock) override
    {
        send(cmds, false, minClock);
    }

    void transmitPosition(int posByte, const std::vector<uint8_t>& fb,
                          int pos, int count) override
    {
        send({static_cast<uint8_t>(posByte)}, false, 0);
        send(std::vector<uint8_t>(fb.begin() + pos,
                                  fb.begin() + pos + count),
             true, 0);
    }

    std::shared_ptr<McuSpi> spi_;
    uint8_t dataMask_ = 1 << 1;
    uint8_t commandMask_ = 0;
    uint8_t enableMask_ = 1 << 3;
};

// -- aip31068_spi.py -----------------------------------------------------------

/// Upstream aip31068_spi CMND constants (9-bit command encoding).
namespace aip {
constexpr int kClr = 1;
constexpr int kHome = 2;
constexpr int kEntryMode = 1 << 2;
constexpr int kDisplay = 1 << 3;
constexpr int kShift = 1 << 4;
constexpr int kFunction = 1 << 5;
constexpr int kCgram = 1 << 6;
constexpr int kDdram = 1 << 7;
constexpr int kWriteRam = 1 << 8;
constexpr int kEntryInc = 1 << 1;
constexpr int kDisplayOn = 1 << 2;
constexpr int kShiftRight = 1 << 2;
constexpr int kFuncTwoLines = 1 << 3;
} // namespace aip

class Aip31068Spi final : public Hd44780Base {
public:
    Aip31068Spi(ConfigWrapper& config)
        : Hd44780Base(readLineLength(config))
        , spi_(mcuSpiFromConfig(config, 0, "latch_pin", 100000))
    {
        mcu_ = &spi_->getMcu();
        hd44780ProtocolInit_ = false; // AiP has its own init sequence
    }

private:
    static int readLineLength(ConfigWrapper& config)
    {
        static const std::vector<std::pair<int, int>> choices = {
            {16, 16}, {20, 20}};
        return config.getChoiceOr<int, int>("line_length", choices, 20)
            .value_or(20);
    }

    /// Upstream encode(data, width=9): pack 9-bit command words into
    /// bytes, MSB-first.
    static std::vector<uint8_t> encode(const std::vector<int>& data,
                                       int width = 9)
    {
        std::vector<uint8_t> encoded;
        uint64_t accumulator = 0;
        int accBits = 0;
        for (int num : data) {
            if (num >= (1 << width))
                throw ConfigError("aip31068 command does not fit in " +
                                  std::to_string(width) + " bits");
            accumulator = (accumulator << width) | num;
            accBits += width;
            while (accBits >= 8) {
                accBits -= 8;
                uint8_t byte =
                    static_cast<uint8_t>((accumulator >> accBits) & 0xFF);
                accumulator &= (uint64_t{1} << accBits) - 1;
                encoded.push_back(byte);
            }
        }
        if (accBits > 0) {
            uint8_t lastByte =
                static_cast<uint8_t>(accumulator << (8 - accBits));
            encoded.push_back(lastByte);
        }
        return encoded;
    }

    /// Upstream send(data, minclock=0): groups of 8 padded with
    /// ENTRY_MODE|INC.
    void send(const std::vector<int>& data, int64_t minClock = 0)
    {
        const int pad = aip::kEntryMode | aip::kEntryInc;
        for (size_t i = 0; i < data.size(); i += 8) {
            std::vector<int> group(data.begin() + i,
                                   data.begin() + std::min(i + 8,
                                                           data.size()));
            while (group.size() < 8)
                group.push_back(pad);
            spi_->spiSend(encode(group), minClock, 0);
        }
    }

    void sendInitCommands(const std::vector<uint8_t>& cmds,
                          int64_t minClock) override
    {
        (void)cmds;
        (void)minClock;
    }

    void init() override
    {
        double curtime = mcu_->printer()->reactor().monotonic();
        double printTime = mcu_->estimatedPrintTime(curtime);
        // Upstream DISPLAY_INIT_CMNDS.
        const std::vector<int> initCmds = {
            aip::kHome,
            aip::kEntryMode | aip::kEntryInc,
            aip::kDisplay | aip::kDisplayOn,
            aip::kShift | aip::kShiftRight,
            aip::kFunction | aip::kFuncTwoLines,
        };
        for (size_t i = 0; i < initCmds.size(); ++i) {
            int64_t minclock =
                mcu_->printTimeToClock(printTime + i * .100);
            send({initCmds[i]}, minclock);
        }
        flush();
    }

    /// Upstream flush: send([fb_cmnd + chip_pos]) then
    /// send([WRITE_RAM | byte ...]).  posByte already equals
    /// fb_cmnd + pos because the AiP fb_cmnd values coincide with the
    //  HD44780 fb_id values used in setupBuffers().
    void transmitPosition(int posByte, const std::vector<uint8_t>& fb,
                          int pos, int count) override
    {
        send({posByte});
        std::vector<int> data;
        data.reserve(count);
        for (int i = 0; i < count; ++i)
            data.push_back(aip::kWriteRam | fb[pos + i]);
        send(data);
    }

    std::shared_ptr<McuSpi> spi_;
};

// ---------------------------------------------------------------------------
// ST7920 family (st7920.py)
// ---------------------------------------------------------------------------

/// Upstream st7920.DisplayBase.
class St7920Base : public LcdChip {
public:
    St7920Base()
    {
        textFb_.assign(64, ' ');
        glyphFb_.assign(128, 0);
        graphicsFb_.resize(32);
        graphicsOld_.resize(32);
        for (int i = 0; i < 32; ++i) {
            graphicsFb_[i].assign(32, 0);
            graphicsOld_[i].assign(32, '~');
        }
        textOld_.assign(64, '~');
        glyphOld_.assign(128, '~');
        allFbs_.push_back({&textFb_, &textOld_, 0x80});
        allFbs_.push_back({&glyphFb_, &glyphOld_, 0x40});
        for (int i = 0; i < 32; ++i)
            allFbs_.push_back({&graphicsFb_[i], &graphicsOld_[i], i});
    }

    void flush() override
    {
        for (auto& fb : allFbs_) {
            auto* next = fb.next;
            auto* old = fb.old;
            if (*next == *old)
                continue;
            auto diffs = fbDiffs(*next, *old, 5);
            for (auto& [pos, count] : diffs) {
                int alignedCount = count + (pos & 0x01);
                alignedCount += alignedCount & 0x01;
                int alignedPos = pos & ~0x01;
                int chipPos = alignedPos >> 1;
                if (fb.fbId < 0x40) {
                    // Graphics framebuffer update
                    send({static_cast<uint8_t>(0x80 + fb.fbId),
                          static_cast<uint8_t>(0x80 + chipPos)},
                         false, true);
                } else {
                    send({static_cast<uint8_t>(fb.fbId + chipPos)}, false,
                         false);
                }
                send(std::vector<uint8_t>(next->begin() + alignedPos,
                                          next->begin() + alignedPos +
                                              alignedCount),
                     true, false);
            }
            *old = *next;
        }
    }

    void init() override
    {
        send({0x24, // Enter extended mode
              0x40, // Clear vertical scroll address
              0x02, // Enable CGRAM access
              0x26, // Enable graphics
              0x22, // Leave extended mode
              0x02, // Home the display
              0x06, // Set positive update direction
              0x0c}, // Enable display and hide cursor
             false, false);
        flush();
    }

    void cacheGlyph(const std::string& glyphName,
                    const std::string& baseGlyphName, int glyphId)
    {
        auto iconIt = icons_.find(glyphName);
        auto baseIt = icons_.find(baseGlyphName);
        if (iconIt == icons_.end() || baseIt == icons_.end())
            return;
        const Glyph16x16& icon = iconIt->second;
        const Glyph16x16& base = baseIt->second;
        // all_bits = zip(icon[0], icon[1], base_icon[0], base_icon[1])
        for (size_t i = 0; i < 16; ++i) {
            uint8_t x1 = icon.icon1[i] ^ base.icon1[i];
            uint8_t x2 = icon.icon2[i] ^ base.icon2[i];
            int pos = glyphId * 32 + static_cast<int>(i) * 2;
            glyphFb_[pos] = x1;
            glyphFb_[pos + 1] = x2;
            glyphOld_[pos] = static_cast<uint8_t>(x1 ^ 1);
            glyphOld_[pos + 1] = static_cast<uint8_t>(x2 ^ 1);
        }
        cachedGlyphs_[glyphName] = {baseGlyphName,
                                    {0, glyphId * 2}};
    }

    void setGlyphs(
        const std::map<std::string, StatusMap>& glyphs) override
    {
        for (const auto& [glyphName, glyphData] : glyphs) {
            auto icon = glyph16x16(glyphData);
            if (icon)
                icons_[glyphName] = std::move(*icon);
        }
        // Setup animated glyphs
        cacheGlyph("fan2", "fan1", 0);
        cacheGlyph("bed_heat2", "bed_heat1", 1);
    }

    void writeText(int x, int y, const std::string& data) override
    {
        writeTextBytes(x, y,
                       std::vector<uint8_t>(data.begin(), data.end()));
    }

    void writeGraphics(int x, int y,
                       const std::vector<uint8_t>& data) override
    {
        if (x >= 16 || y >= 4 || data.size() != 16)
            return;
        int gfxFb = y * 16;
        int col = x;
        if (gfxFb >= 32) {
            gfxFb -= 32;
            col += 16;
        }
        for (int i = 0; i < 16; ++i)
            graphicsFb_[gfxFb + i][col] = data[i];
    }

    int writeGlyph(int x, int y,
                   const std::string& glyphName) override
    {
        std::string name = glyphName;
        auto cit = cachedGlyphs_.find(glyphName);
        if (cit != cachedGlyphs_.end() && (x & 1) == 0) {
            // Render cached icon using character generator
            name = cit->second.first;
            writeTextBytes(x, y,
                           {0, static_cast<uint8_t>(cit->second.second[1])});
        }
        auto iconIt = icons_.find(name);
        if (iconIt != icons_.end()) {
            // Draw icon in graphics mode
            writeGraphics(x, y, iconIt->second.icon1);
            writeGraphics(x + 1, y, iconIt->second.icon2);
            return 2;
        }
        auto tit = kTextGlyphsSt.find(name);
        if (tit != kTextGlyphsSt.end()) {
            // Draw character
            writeTextBytes(x, y,
                           std::vector<uint8_t>(tit->second.begin(),
                                                tit->second.end()));
            return 1;
        }
        auto fit = charGlyphs_.find(name);
        if (fit != charGlyphs_.end()) {
            // Draw single width character
            writeGraphics(x, y, fit->second);
            return 1;
        }
        return 0;
    }

    void clear() override
    {
        std::fill(textFb_.begin(), textFb_.end(), ' ');
        for (auto& g : graphicsFb_)
            std::fill(g.begin(), g.end(), 0);
    }

    std::pair<int, int> getDimensions() const override { return {16, 4}; }

protected:
    /// Upstream send(cmds, is_data, is_extended).
    virtual void send(const std::vector<uint8_t>& cmds, bool isData,
                      bool isExtended) = 0;

    void writeTextBytes(int x, int y, const std::vector<uint8_t>& data)
    {
        std::vector<uint8_t> d = data;
        if (x + static_cast<int>(d.size()) > 16) {
            int keep = 16 - std::min(x, 16);
            if (keep < 0)
                keep = 0;
            d.resize(static_cast<size_t>(keep));
        }
        if (d.empty())
            return;
        static const int kRowBase[4] = {0, 32, 16, 48};
        int pos = kRowBase[y] + x;
        std::copy(d.begin(), d.end(), textFb_.begin() + pos);
    }

    bool isExtended_ = false;
    std::vector<uint8_t> textFb_;
    std::vector<uint8_t> glyphFb_;
    std::vector<std::vector<uint8_t>> graphicsFb_;
    std::vector<uint8_t> textOld_;
    std::vector<uint8_t> glyphOld_;
    std::vector<std::vector<uint8_t>> graphicsOld_;
    struct FbEntry {
        std::vector<uint8_t>* next;
        std::vector<uint8_t>* old;
        int fbId;
    };
    std::vector<FbEntry> allFbs_;
    std::map<std::string, Glyph16x16> icons_;
    /// Upstream cached_glyphs: name -> (base_name, (0, glyph_id*2)).
    std::map<std::string, std::pair<std::string, std::array<int, 2>>>
        cachedGlyphs_;
    /// Upstream CharGlyphs 'degrees' = font8x14.VGA_FONT[0xf8] (16B).
    std::map<std::string, std::vector<uint8_t>> charGlyphs_ = {
        {"degrees",
         std::vector<uint8_t>(kVgaFont8x14[0xf8].begin(),
                              kVgaFont8x14[0xf8].begin() + 16)},
    };
};

// -- st7920.py ST7920 (hardware MCU command interface) -------------------------

class St7920 final : public St7920Base {
public:
    St7920(ConfigWrapper& config)
    {
        Printer* printer = config.getPrinter();
        PrinterPins* ppins = printerPins(printer);
        static const char* pinNames[] = {"cs", "sclk", "sid"};
        std::vector<PinParams> pins;
        for (const char* name : pinNames)
            pins.push_back(ppins->lookupPin(
                config.get(std::string(name) + "_pin")));
        IPinChip* chip = nullptr;
        for (const auto& pp : pins) {
            if (chip != nullptr && pp.chip != chip)
                throw PinError("st7920 all pins must be on same mcu");
            chip = pp.chip;
        }
        mcu_ = dynamic_cast<Mcu*>(chip);
        if (mcu_ == nullptr)
            throw PinError("st7920 pins must be on an mcu");
        for (const auto& pp : pins)
            pinNames_.push_back(pp.pin);
        oid_ = mcu_->createOid();
        mcu_->registerConfigCallback([this] { buildConfig(); });
    }

private:
    void buildConfig()
    {
        char buf[512];
        std::snprintf(buf, sizeof(buf),
                      "config_st7920 oid=%d cs_pin=%s sclk_pin=%s"
                      " sid_pin=%s sync_delay_ticks=%lld"
                      " cmd_delay_ticks=%lld",
                      oid_, pinNames_[0].c_str(), pinNames_[1].c_str(),
                      pinNames_[2].c_str(),
                      static_cast<long long>(
                          mcu_->secondsToClock(0.000045)),
                      static_cast<long long>(
                          mcu_->secondsToClock(0.000020)));
        mcu_->addConfigCmd(buf);
        uint32_t cmdQueue = mcu_->allocCommandQueue();
        sendCmdsCmd_ = mcu_->lookupCommand(
            "st7920_send_cmds oid=%c cmds=%*s", cmdQueue);
        sendDataCmd_ = mcu_->lookupCommand(
            "st7920_send_data oid=%c data=%*s", cmdQueue);
    }

    void send(const std::vector<uint8_t>& cmds, bool isData,
              bool isExtended) override
    {
        std::vector<uint8_t> out = cmds;
        const McuCommand* cmdType = nullptr;
        if (isData) {
            cmdType = &*sendDataCmd_;
        } else {
            cmdType = &*sendCmdsCmd_;
            if (isExtended_ != isExtended) {
                uint8_t addCmd = isExtended ? 0x26 : 0x22;
                out.insert(out.begin(), addCmd);
                isExtended_ = isExtended;
            }
        }
        cmdType->send({pi(oid_), pb(out)}, 0, kBackgroundPriorityClock);
    }

    Mcu* mcu_ = nullptr;
    int oid_ = 0;
    std::vector<std::string> pinNames_;
    std::optional<McuCommand> sendCmdsCmd_;
    std::optional<McuCommand> sendDataCmd_;
};

// -- st7920.py EmulatedST7920 -----------------------------------------------

class EmulatedSt7920 final : public St7920Base {
public:
    EmulatedSt7920(ConfigWrapper& config)
    {
        Printer* printer = config.getPrinter();
        PrinterPins* ppins = printerPins(printer);
        static const char* swNames[] = {"spi_software_miso_pin",
                                        "spi_software_mosi_pin",
                                        "spi_software_sclk_pin"};
        std::vector<PinParams> swPinParams;
        for (const char* name : swNames)
            swPinParams.push_back(ppins->lookupPin(
                config.get(name), false, false,
                std::optional<std::string>(name)));
        IPinChip* chip = nullptr;
        for (const auto& pp : swPinParams) {
            if (chip != nullptr && pp.chip != chip)
                throw PinError(config.getName() +
                               ": spi pins must be on same mcu");
            chip = pp.chip;
        }
        mcu_ = dynamic_cast<Mcu*>(chip);
        if (mcu_ == nullptr)
            throw PinError(config.getName() +
                           ": spi pins must be on an mcu");
        std::array<std::string, 3> swPins;
        for (size_t i = 0; i < 3; ++i)
            swPins[i] = swPinParams[i].pin;
        int64_t speed = config.getIntOr("spi_speed", 1000000, 100000,
                                        std::nullopt)
                            .value_or(1000000);
        spi_ = std::make_shared<McuSpi>(*mcu_, std::nullopt, std::nullopt,
                                        0, static_cast<int>(speed), swPins);
        enHelper_ = std::make_unique<EnableHelper>(
            *mcu_, config.get("en_pin"), spi_->getCommandQueue());
    }

private:
    void send(const std::vector<uint8_t>& cmds, bool isData,
              bool isExtended) override
    {
        // setup sync byte and check for exten mode switch
        uint8_t syncByte = isData ? 0xfa : 0xf8;
        std::vector<uint8_t> out = cmds;
        if (!isData && isExtended_ != isExtended) {
            uint8_t addCmd = isExtended ? 0x26 : 0x22;
            out.insert(out.begin(), addCmd);
            isExtended_ = isExtended;
        }
        // copy data to ST7920 data format
        std::vector<uint8_t> spiData(2 * out.size() + 1);
        spiData[0] = syncByte;
        size_t i = 1;
        for (uint8_t b : out) {
            spiData[i] = b & 0xF0;
            spiData[i + 1] = static_cast<uint8_t>((b & 0x0F) << 4);
            i += 2;
        }
        // check if enable pin has been set
        if (!enSet_) {
            enHelper_->init();
            enSet_ = true;
        }
        spi_->spiSend(spiData, 0, kBackgroundPriorityClock);
    }

    Mcu* mcu_ = nullptr;
    std::shared_ptr<McuSpi> spi_;
    std::unique_ptr<EnableHelper> enHelper_;
    bool enSet_ = false;
};

// ---------------------------------------------------------------------------
// UC1701 family (uc1701.py): UC1701, SSD1306, SH1106
// ---------------------------------------------------------------------------

/// Upstream uc1701 SPI4wire/I2C "io" abstraction.
class Uc1701Io {
public:
    virtual ~Uc1701Io() = default;
    /// Upstream io.send(cmds, is_data).
    virtual void send(const std::vector<uint8_t>& cmds, bool isData) = 0;
    virtual Mcu& mcu() = 0;
    virtual uint32_t commandQueue() const = 0;
};

/// Upstream uc1701.DisplayBase.
class Uc1701Base : public LcdChip {
public:
    Uc1701Base(std::unique_ptr<Uc1701Io> io, int columns, int xOffset)
        : io_(std::move(io)), columns_(columns), xOffset_(xOffset)
    {
        for (int p = 0; p < 8; ++p) {
            vram_[p].assign(columns_, 0);
            vramOld_[p].assign(columns_, '~');
        }
        allFbs_.reserve(8);
        for (int p = 0; p < 8; ++p)
            allFbs_.push_back({&vram_[p], &vramOld_[p], p});
        // Cache fonts and icons in display byte order
        for (int c = 0; c < 256; ++c) {
            auto sw = swizzleBits(kVgaFont8x14[c].data());
            std::copy(sw.first.begin(), sw.first.end(),
                      font_[c].begin());
            std::copy(sw.second.begin(), sw.second.end(),
                      font_[c].begin() + 8);
        }
    }

    void flush() override
    {
        for (auto& fb : allFbs_) {
            auto* next = fb.next;
            auto* old = fb.old;
            if (*next == *old)
                continue;
            auto diffs = fbDiffs(*next, *old, 5);
            for (auto& [colPos, count] : diffs) {
                // Set Position registers
                uint8_t ra = static_cast<uint8_t>(0xb0 | (fb.fbId & 0x0F));
                uint8_t caMsb = static_cast<uint8_t>(
                    0x10 | ((colPos >> 4) & 0x0F));
                uint8_t caLsb = static_cast<uint8_t>(colPos & 0x0F);
                io_->send({ra, caMsb, caLsb}, false);
                // Send Data
                io_->send(std::vector<uint8_t>(
                              next->begin() + colPos,
                              next->begin() + colPos + count),
                          true);
            }
            *old = *next;
        }
    }

    /// Upstream _swizzle_bits: "rows of pixels" -> "columns of pixels".
    static std::pair<std::array<uint8_t, 8>, std::array<uint8_t, 8>>
    swizzleBits(const uint8_t* data)
    {
        uint64_t top = 0, bot = 0;
        for (int row = 0; row < 8; ++row) {
            top |= swizzleRow(data[row]) >> (7 - row);
            bot |= swizzleRow(data[row + 8]) >> (7 - row);
        }
        std::array<uint8_t, 8> bitsTop, bitsBot;
        for (int s = 0; s < 64; s += 8) {
            bitsTop[s / 8] = static_cast<uint8_t>((top >> s) & 0xff);
            bitsBot[s / 8] = static_cast<uint8_t>((bot >> s) & 0xff);
        }
        return {bitsTop, bitsBot};
    }

    void setGlyphs(
        const std::map<std::string, StatusMap>& glyphs) override
    {
        for (const auto& [glyphName, glyphData] : glyphs) {
            auto icon = glyph16x16(glyphData);
            if (!icon)
                continue;
            auto sw1 = swizzleBits(icon->icon1.data());
            auto sw2 = swizzleBits(icon->icon2.data());
            std::vector<uint8_t> top(sw1.first.begin(), sw1.first.end());
            top.insert(top.end(), sw2.first.begin(), sw2.first.end());
            std::vector<uint8_t> bot(sw1.second.begin(), sw1.second.end());
            bot.insert(bot.end(), sw2.second.begin(), sw2.second.end());
            icons_[glyphName] = {std::move(top), std::move(bot)};
        }
    }

    void writeText(int x, int y, const std::string& data) override
    {
        writeTextBytes(x, y,
                       std::vector<uint8_t>(data.begin(), data.end()));
    }

    void writeGraphics(int x, int y,
                       const std::vector<uint8_t>& data) override
    {
        if (x >= 16 || y >= 4 || data.size() != 16)
            return;
        auto sw = swizzleBits(data.data());
        int pixX = x * 8 + xOffset_;
        int pageIdx = y * 2;
        for (int i = 0; i < 8; ++i) {
            vram_[pageIdx][pixX + i] ^= sw.first[i];
            vram_[pageIdx + 1][pixX + i] ^= sw.second[i];
        }
    }

    int writeGlyph(int x, int y,
                   const std::string& glyphName) override
    {
        auto iconIt = icons_.find(glyphName);
        if (iconIt != icons_.end() && x < 15) {
            // Draw icon in graphics mode
            int pixX = x * 8 + xOffset_;
            int pageIdx = y * 2;
            std::copy(iconIt->second.first.begin(),
                      iconIt->second.first.end(),
                      vram_[pageIdx].begin() + pixX);
            std::copy(iconIt->second.second.begin(),
                      iconIt->second.second.end(),
                      vram_[pageIdx + 1].begin() + pixX);
            return 2;
        }
        auto tit = kTextGlyphsUc.find(glyphName);
        if (tit != kTextGlyphsUc.end()) {
            // Draw character
            writeTextBytes(x, y,
                           std::vector<uint8_t>(tit->second.begin(),
                                                tit->second.end()));
            return 1;
        }
        return 0;
    }

    void clear() override
    {
        for (auto& page : vram_)
            std::fill(page.begin(), page.end(), 0);
    }

    std::pair<int, int> getDimensions() const override { return {16, 4}; }

protected:
    void writeTextBytes(int x, int y, const std::vector<uint8_t>& data)
    {
        std::vector<uint8_t> d = data;
        if (x + static_cast<int>(d.size()) > 16) {
            int keep = 16 - std::min(x, 16);
            if (keep < 0)
                keep = 0;
            d.resize(static_cast<size_t>(keep));
        }
        if (d.empty())
            return;
        int pixX = x * 8 + xOffset_;
        int pageTop = y * 2;
        int pageBot = y * 2 + 1;
        for (uint8_t c : d) {
            const auto& bits = font_[c];
            std::copy(bits.begin(), bits.begin() + 8,
                      vram_[pageTop].begin() + pixX);
            std::copy(bits.begin() + 8, bits.begin() + 16,
                      vram_[pageBot].begin() + pixX);
            pixX += 8;
        }
    }

    /// (data[row] * 0x8040201008040201) & 0x8080808080808080 — needs
    /// a >64-bit intermediate, hence unsigned __int128.
    static uint64_t swizzleRow(uint8_t rowByte)
    {
        unsigned __int128 prod =
            static_cast<unsigned __int128>(rowByte) *
            static_cast<unsigned __int128>(0x8040201008040201ULL);
        return static_cast<uint64_t>(
            prod & static_cast<unsigned __int128>(0x8080808080808080ULL));
    }

    std::unique_ptr<Uc1701Io> io_;
    int columns_;
    int xOffset_;
    std::vector<uint8_t> vram_[8];
    std::vector<uint8_t> vramOld_[8];
    struct FbEntry {
        std::vector<uint8_t>* next;
        std::vector<uint8_t>* old;
        int fbId;
    };
    std::vector<FbEntry> allFbs_;
    std::array<std::array<uint8_t, 16>, 256> font_{};
    std::map<std::string, std::pair<std::vector<uint8_t>,
                                    std::vector<uint8_t>>>
        icons_;
};

// -- uc1701.py IO wrappers ---------------------------------------------------

/// Upstream SPI4wire: MCU_SPI + dc pin on the SPI command queue.
class Spi4wireIo final : public Uc1701Io {
public:
    Spi4wireIo(ConfigWrapper& config, const std::string& dataPinName)
        : spi_(mcuSpiFromConfig(config, 0, "cs_pin", 10000000))
        , dc_(spi_->getMcu(), config.get(dataPinName),
              spi_->getCommandQueue())
    {
    }

    void send(const std::vector<uint8_t>& cmds, bool isData) override
    {
        dc_.updateDigitalOut(isData, 0, kBackgroundPriorityClock);
        spi_->spiSend(cmds, 0, kBackgroundPriorityClock);
    }

    Mcu& mcu() override { return spi_->getMcu(); }
    uint32_t commandQueue() const override
    {
        return spi_->getCommandQueue();
    }

private:
    std::shared_ptr<McuSpi> spi_;
    BusDigitalOut dc_;
};

/// Upstream I2C: MCU_I2C async_write_only with 0x40/0x00 header byte.
class I2cIo final : public Uc1701Io {
public:
    I2cIo(ConfigWrapper& config, int defaultAddr)
        : i2c_(mcuI2cFromConfig(config, defaultAddr, 400000,
                                /*asyncWriteOnly=*/true))
    {
    }

    void send(const std::vector<uint8_t>& cmds, bool isData) override
    {
        std::vector<uint8_t> out;
        out.reserve(cmds.size() + 1);
        out.push_back(isData ? 0x40 : 0x00);
        out.insert(out.end(), cmds.begin(), cmds.end());
        i2c_->i2cWriteNoack(out, 0, kBackgroundPriorityClock);
    }

    Mcu& mcu() override { return i2c_->getMcu(); }
    uint32_t commandQueue() const override
    {
        return i2c_->getCommandQueue();
    }

private:
    std::shared_ptr<McuI2c> i2c_;
};

// -- uc1701.py UC1701 --------------------------------------------------------

class Uc1701 final : public Uc1701Base {
public:
    Uc1701(ConfigWrapper& config)
        : Uc1701Base(std::make_unique<Spi4wireIo>(config, "a0_pin"), 128, 0)
        , reset_(io_->mcu(), config.getOr("rst_pin", std::nullopt),
                 io_->commandQueue())
    {
        contrast_ = static_cast<int>(config.getIntOr(
            "contrast", 40, 0, 63).value_or(40));
    }

    void init() override
    {
        reset_.init();
        std::vector<uint8_t> initCmds = {
            0xE2, // System reset
            0x40, // Set display to start at line 0
            0xA0, // Set SEG direction
            0xC8, // Set COM Direction
            0xA2, // Set Bias = 1/9
            0x2C, // Boost ON
            0x2E, // Voltage regulator on
            0x2F, // Voltage follower on
            0xF8, // Set booster ratio
            0x00, // Booster ratio value (4x)
            0x23, // Set resistor ratio (3)
            0x81, // Set Electronic Volume
            static_cast<uint8_t>(contrast_),
            0xAC, // Set static indicator off
            0x00, // NOP
            0xA6, // Disable Inverse
            0xAF, // Set display enable
        };
        io_->send(initCmds, false);
        io_->send({0xA5}, false); // display all
        io_->send({0xA4}, false); // normal display
        flush();
    }

private:
    ResetHelper reset_;
    int contrast_ = 40;
};

// -- uc1701.py SSD1306 --------------------------------------------------------

class Ssd1306 : public Uc1701Base {
public:
    Ssd1306(ConfigWrapper& config, int columns, int xOffset)
        : Uc1701Base(makeIo(config), columns, xOffset)
        , reset_(io_->mcu(),
                 config.getOr("reset_pin", std::nullopt),
                 io_->commandQueue())
    {
        contrast_ = static_cast<int>(config.getIntOr(
            "contrast", 239, 0, 255).value_or(239));
        vcomh_ = static_cast<int>(config.getIntOr(
            "vcomh", 0, 0, 63).value_or(0));
        invert_ = config.getBoolOr("invert", false).value_or(false);
    }

    void init() override
    {
        reset_.init();
        std::vector<uint8_t> initCmds = {
            0xAE,       // Display off
            0xD5, 0x80, // Set oscillator frequency
            0xA8, 0x3f, // Set multiplex ratio
            0xD3, 0x00, // Set display offset
            0x40,       // Set display start line
            0x8D, 0x14, // Charge pump setting
            0x20, 0x02, // Set Memory addressing mode
            0xA1,       // Set Segment re-map
            0xC8,       // Set COM output scan direction
            0xDA, 0x12, // Set COM pins hardware configuration
            0x81, static_cast<uint8_t>(contrast_), // contrast control
            0xD9, 0xA1, // Set pre-charge period
            0xDB, static_cast<uint8_t>(vcomh_),   // VCOMH deselect level
            0x2E,       // Deactivate scroll
            0xA4,       // Output ram to display
            static_cast<uint8_t>(invert_ ? 0xA7 : 0xA6), // normal/invert
            0xAF,       // Display on
        };
        io_->send(initCmds, false);
        flush();
    }

protected:
    static std::unique_ptr<Uc1701Io> makeIo(ConfigWrapper& config)
    {
        auto csPin = config.getOr("cs_pin", std::nullopt);
        if (!csPin.has_value())
            return std::make_unique<I2cIo>(config, 60);
        return std::make_unique<Spi4wireIo>(config, "dc_pin");
    }

    ResetHelper reset_;
    int contrast_ = 239;
    int vcomh_ = 0;
    bool invert_ = false;
};

// -- uc1701.py SH1106 ----------------------------------------------------------

class Sh1106 final : public Ssd1306 {
public:
    Sh1106(ConfigWrapper& config)
        : Ssd1306(config, 132,
                  static_cast<int>(config.getIntOr(
                      "x_offset", 0, 0, 3).value_or(0)))
    {
    }
};

} // namespace

// ---------------------------------------------------------------------------
// Factory (upstream LCD_chips map)
// ---------------------------------------------------------------------------

std::unique_ptr<LcdChip> createLcdChip(ConfigWrapper& config)
{
    const std::string type = config.get("lcd_type");
    if (type == "st7920")
        return std::make_unique<St7920>(config);
    if (type == "emulated_st7920")
        return std::make_unique<EmulatedSt7920>(config);
    if (type == "hd44780")
        return std::make_unique<Hd44780>(config);
    if (type == "uc1701")
        return std::make_unique<Uc1701>(config);
    if (type == "ssd1306")
        return std::make_unique<Ssd1306>(config, 128, 0);
    if (type == "sh1106")
        return std::make_unique<Sh1106>(config);
    if (type == "hd44780_spi")
        return std::make_unique<Hd44780Spi>(config);
    if (type == "aip31068_spi")
        return std::make_unique<Aip31068Spi>(config);
    throw ConfigError("lcd_type '" + type + "' is not a valid choice");
}

} // namespace tether::klipper::host::display
