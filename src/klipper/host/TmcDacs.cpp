// TmcDacs.cpp — ports of the current-control DAC/digipot modules used
// by TMC drivers: upstream klippy/extras/{ad5206,dac084S085,mcp4018,
// mcp4451,mcp4728}.py (pinned Klipper commit ce7002b).

#include "tether/klipper/host/TmcDriver.hpp"

#include <cstdint>
#include <format>
#include <memory>
#include <string>
#include <vector>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/McuI2c.hpp"
#include "tether/klipper/host/McuSpi.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {
namespace {

template <typename T>
T* lookupObj(Printer& printer, const std::string& name)
{
    auto obj = printer.lookupObject(name, nullptr);
    return dynamic_cast<T*>(obj.get());
}

/// Second word of the config section name (upstream
/// config.get_name().split()[1]).
std::string secondNameWord(const ConfigWrapper& config)
{
    const std::string& full = config.getName();
    const auto sp1 = full.find(' ');
    if (sp1 == std::string::npos)
        return "";
    const auto sp2 = full.find(' ', sp1 + 1);
    return full.substr(sp1 + 1,
                       sp2 == std::string::npos
                           ? std::string::npos
                           : sp2 - sp1 - 1);
}

// ---------------------------------------------------------------------------
// ad5206 (upstream ad5206.py)
// ---------------------------------------------------------------------------

class Ad5206Dac : public PrinterObject {
public:
    explicit Ad5206Dac(ConfigWrapper& config)
        : PrinterObject(config.getPrinter())
    {
        spi_ = mcuSpiFromConfig(config, 0, "enable_pin", 25000000);
        const double scale =
            config.getFloatOr("scale", 1., std::nullopt, std::nullopt,
                              0.)
                .value_or(1.);
        for (int i = 0; i < 6; ++i) {
            const auto val = config.getFloatOr(
                "channel_" + std::to_string(i + 1), std::nullopt, 0.,
                scale);
            if (val.has_value())
                setRegister(i, static_cast<int>(*val * 256. / scale + .5));
        }
    }

    void setRegister(int reg, int value)
    {
        spi_->spiSend({static_cast<uint8_t>(reg),
                       static_cast<uint8_t>(value)});
    }

private:
    std::shared_ptr<McuSpi> spi_;
};

// ---------------------------------------------------------------------------
// dac084S085 (upstream dac084S085.py)
// ---------------------------------------------------------------------------

class Dac084S085 : public PrinterObject {
public:
    explicit Dac084S085(ConfigWrapper& config)
        : PrinterObject(config.getPrinter())
    {
        spi_ = mcuSpiFromConfig(config, 1, "enable_pin", 10000000);
        const double scale =
            config.getFloatOr("scale", 1., std::nullopt, std::nullopt,
                              0.)
                .value_or(1.);
        static const char* kChannels[] = {"A", "B", "C", "D"};
        for (int chan = 0; chan < 4; ++chan) {
            const auto val = config.getFloatOr(
                std::string("channel_") + kChannels[chan],
                std::nullopt, 0., scale);
            if (val.has_value())
                setRegister(chan,
                            static_cast<int>(*val * 255. / scale));
        }
    }

    void setRegister(int chan, int value)
    {
        const uint8_t b1 = static_cast<uint8_t>(
            (chan << 6) | (1 << 4) | ((value >> 4) & 0x0f));
        const uint8_t b2 = static_cast<uint8_t>((value << 4) & 0xf0);
        spi_->spiSend({b1, b2});
    }

private:
    std::shared_ptr<McuSpi> spi_;
};

// ---------------------------------------------------------------------------
// mcp4018 (upstream mcp4018.py)
// ---------------------------------------------------------------------------

class Mcp4018 : public PrinterObject {
public:
    explicit Mcp4018(ConfigWrapper& config)
        : PrinterObject(config.getPrinter())
    {
        printer_ = config.getPrinter();
        i2c_ = mcuI2cFromConfig(config, 0x2f);
        scale_ = config.getFloatOr("scale", 1., std::nullopt,
                                   std::nullopt, 0.)
                     .value_or(1.);
        startValue_ = config.getFloat("wiper", 0., scale_);
        printer_->registerEventHandler(
            "klippy:connect",
            [this](const EventArgs&) -> StatusValue {
                setDac(startValue_);
                return statusNull();
            });
        // Register commands
        name_ = secondNameWord(config);
        GcodeDispatch* gcode = lookupObj<GcodeDispatch>(*printer_, "gcode");
        if (gcode) {
            gcode->registerMuxCommand(
                "SET_DIGIPOT", "DIGIPOT", name_,
                [this](GcodeCommand& gcmd) { cmdSetDigipot(gcmd); },
                "Set digipot value");
        }
    }

    void setDac(double value)
    {
        const int val = static_cast<int>(value * 127. / scale_ + .5);
        i2c_->i2cWrite({static_cast<uint8_t>(val)});
    }

private:
    void cmdSetDigipot(GcodeCommand& gcmd)
    {
        if (gcmd.params().find("WIPER") == nullptr)
            return;
        const double wiper =
            gcmd.getFloat("WIPER", 0., 0., scale_);
        setDac(wiper);
        gcmd.responder()->respondInfo(std::format(
            "New value for DIGIPOT = {}, wiper = {:.2f}", name_, wiper));
    }

    Printer* printer_ = nullptr;
    std::shared_ptr<McuI2c> i2c_;
    std::string name_;
    double scale_ = 1.;
    double startValue_ = 0.;
};

// ---------------------------------------------------------------------------
// mcp4451 (upstream mcp4451.py)
// ---------------------------------------------------------------------------

class Mcp4451 : public PrinterObject {
public:
    explicit Mcp4451(ConfigWrapper& config)
        : PrinterObject(config.getPrinter())
    {
        i2c_ = mcuI2cFromConfig(config);
        const int addr = i2c_->getI2cAddress();
        if (addr < 44 || addr > 47)
            throw ConfigError(
                config.getName() +
                ": mcp4451 address must be between 44 and 47");
        scale_ = config.getFloatOr("scale", 1., std::nullopt,
                                   std::nullopt, 0.)
                     .value_or(1.);
        // Configure registers
        setRegister(0x04, 0xff);
        setRegister(0x0a, 0xff);
        static const int kWiperRegs[] = {0x00, 0x01, 0x06, 0x07};
        for (int i = 0; i < 4; ++i) {
            const auto val = config.getFloatOr(
                "wiper_" + std::to_string(i), std::nullopt, 0., scale_);
            if (val.has_value()) {
                const int v = static_cast<int>(*val * 255. / scale_ + .5);
                setRegister(kWiperRegs[i], v);
            }
        }
    }

    void setRegister(int reg, int value)
    {
        i2c_->i2cWrite(
            {static_cast<uint8_t>((reg << 4) | ((value >> 8) & 0x03)),
             static_cast<uint8_t>(value)});
    }

private:
    std::shared_ptr<McuI2c> i2c_;
    double scale_ = 1.;
};

// ---------------------------------------------------------------------------
// mcp4728 (upstream mcp4728.py)
// ---------------------------------------------------------------------------

class Mcp4728 : public PrinterObject {
public:
    explicit Mcp4728(ConfigWrapper& config)
        : PrinterObject(config.getPrinter())
    {
        i2c_ = mcuI2cFromConfig(config, 0x60);
        scale_ = config.getFloatOr("scale", 1., std::nullopt,
                                   std::nullopt, 0.)
                     .value_or(1.);
        // Configure registers
        static const char* kChannels[] = {"a", "b", "c", "d"};
        for (int i = 0; i < 4; ++i) {
            const auto val = config.getFloatOr(
                std::string("channel_") + kChannels[i], std::nullopt,
                0., scale_);
            if (val.has_value())
                setDac(i, static_cast<int>(*val * 4095. / scale_ + .5));
        }
    }

    void setDac(int dac, int value)
    {
        i2c_->i2cWrite({static_cast<uint8_t>(0x40 | (dac << 1)),
                        static_cast<uint8_t>(((value >> 8) & 0x0f) |
                                             0x80),
                        static_cast<uint8_t>(value & 0xff)});
    }

private:
    std::shared_ptr<McuI2c> i2c_;
    double scale_ = 1.;
};

std::shared_ptr<PrinterObject> loadAd5206(ConfigWrapper& config)
{
    return std::make_shared<Ad5206Dac>(config);
}
std::shared_ptr<PrinterObject> loadDac084S085(ConfigWrapper& config)
{
    return std::make_shared<Dac084S085>(config);
}
std::shared_ptr<PrinterObject> loadMcp4018(ConfigWrapper& config)
{
    return std::make_shared<Mcp4018>(config);
}
std::shared_ptr<PrinterObject> loadMcp4451(ConfigWrapper& config)
{
    return std::make_shared<Mcp4451>(config);
}
std::shared_ptr<PrinterObject> loadMcp4728(ConfigWrapper& config)
{
    return std::make_shared<Mcp4728>(config);
}

} // namespace

void registerTmcCurrentDacModules(ModuleRegistry& registry)
{
    registry.registerModule(
        "ad5206", ModuleKind::PrefixRequired,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return loadAd5206(config);
        });
    registry.registerModule(
        "dac084S085", ModuleKind::PrefixRequired,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return loadDac084S085(config);
        });
    registry.registerModule(
        "mcp4018", ModuleKind::PrefixRequired,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return loadMcp4018(config);
        });
    registry.registerModule(
        "mcp4451", ModuleKind::PrefixRequired,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return loadMcp4451(config);
        });
    registry.registerModule(
        "mcp4728", ModuleKind::PrefixRequired,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return loadMcp4728(config);
        });
}

} // namespace tether::klipper::host
