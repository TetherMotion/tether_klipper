/**
 * @file Pins.cpp
 * @brief KLIPPY-020 implementation — pins.py / board_pins.py port.
 */

#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"

#include <cctype>
#include <regex>
#include <utility>

namespace tether::klipper::host {

namespace {

std::string trimCopy(const std::string& s) {
    size_t b = s.find_first_not_of(" \t\n\r\f\v");
    if (b == std::string::npos)
        return {};
    size_t e = s.find_last_not_of(" \t\n\r\f\v");
    return s.substr(b, e - b + 1);
}

bool hasWhitespace(const std::string& s) {
    for (char c : s)
        if (std::isspace(static_cast<unsigned char>(c)))
            return true;
    return false;
}

} // namespace

// ---------------------------------------------------------------------------
// PinResolver
// ---------------------------------------------------------------------------

void PinResolver::reservePin(const std::string& pin,
                             const std::string& reserveName) {
    auto it = reserved_.find(pin);
    if (it != reserved_.end() && it->second != reserveName) {
        throw PinError("Pin " + pin + " reserved for " + it->second +
                       " - can't reserve for " + reserveName);
    }
    reserved_[pin] = reserveName;
}

void PinResolver::aliasPin(const std::string& alias,
                           const std::string& pin) {
    auto it = aliases_.find(alias);
    if (it != aliases_.end() && it->second != pin) {
        throw PinError("Alias " + alias + " mapped to " + it->second +
                       " - can't alias to " + pin);
    }
    // Upstream: `if [c for c in '^~!:' if c in pin] or
    // ''.join(pin.split()) != pin`
    if (pin.find_first_of("^~!:") != std::string::npos ||
        hasWhitespace(pin)) {
        throw PinError("Invalid pin alias '" + pin + "'\n");
    }
    std::string resolved = pin;
    auto aliasIt = aliases_.find(resolved);
    if (aliasIt != aliases_.end())
        resolved = aliasIt->second;
    aliases_[alias] = resolved;
    // Re-point aliases whose target was the old alias name.
    for (auto& [existingAlias, existingPin] : aliases_) {
        if (existingPin == alias && existingAlias != alias)
            existingPin = resolved;
    }
}

std::string PinResolver::updateCommand(const std::string& cmd) const {
    // re_pin.sub: (?P<prefix>[ _]pin=)(?P<name>[^ ]*)
    static const std::regex rePin(R"(([ _])pin=([^ ]*))");
    std::string out;
    out.reserve(cmd.size());
    auto begin = std::sregex_iterator(cmd.begin(), cmd.end(), rePin);
    const auto endIt = std::sregex_iterator();
    size_t last = 0;
    for (auto it = begin; it != endIt; ++it) {
        const std::smatch& m = *it;
        const size_t pos = static_cast<size_t>(m.position(0));
        out.append(cmd, last, pos - last);
        const std::string name = m[2].str();
        std::string pinId = name;
        auto aliasIt = aliases_.find(name);
        if (aliasIt != aliases_.end())
            pinId = aliasIt->second;
        if (validateAliases_) {
            auto& active = activePins_[pinId];
            if (active.empty())
                active = name;
            else if (active != name) {
                throw PinError("pin " + name + " is an alias for " +
                               active);
            }
        } else {
            activePins_.emplace(pinId, name);
        }
        auto resIt = reserved_.find(pinId);
        if (resIt != reserved_.end()) {
            throw PinError("pin " + name + " is reserved for " +
                           resIt->second);
        }
        out += m[1].str();
        out += "pin=";
        out += pinId;
        last = pos + static_cast<size_t>(m.length(0));
    }
    out.append(cmd, last, std::string::npos);
    return out;
}

// ---------------------------------------------------------------------------
// PrinterPins
// ---------------------------------------------------------------------------

PinParams PrinterPins::parsePin(const std::string& pinDescIn, bool canInvert,
                                bool canPullup) const {
    std::string desc = trimCopy(pinDescIn);
    int pullup = 0;
    int invert = 0;
    if (canPullup && !desc.empty() &&
        (desc.front() == '^' || desc.front() == '~')) {
        pullup = (desc.front() == '~') ? -1 : 1;
        desc = trimCopy(desc.substr(1));
    }
    if (canInvert && !desc.empty() && desc.front() == '!') {
        invert = 1;
        desc = trimCopy(desc.substr(1));
    }

    std::string chipName;
    std::string pin;
    const size_t colon = desc.find(':');
    if (colon == std::string::npos) {
        chipName = "mcu";
        pin = desc;
    } else {
        chipName = trimCopy(desc.substr(0, colon));
        pin = trimCopy(desc.substr(colon + 1));
    }
    if (!chips_.count(chipName))
        throw PinError("Unknown pin chip name '" + chipName + "'");
    if (pin.find_first_of("^~!:") != std::string::npos ||
        hasWhitespace(pin)) {
        std::string format;
        if (canPullup)
            format += "[^~] ";
        if (canInvert)
            format += "[!] ";
        throw PinError("Invalid pin description '" + pinDescIn +
                       "'\nFormat is: " + format + "[chip_name:] pin_name");
    }
    PinParams params;
    params.chip = chips_.at(chipName);
    params.chipName = chipName;
    params.pin = pin;
    params.invert = invert;
    params.pullup = pullup;
    return params;
}

PinParams PrinterPins::lookupPin(const std::string& pinDesc, bool canInvert,
                                 bool canPullup,
                                 const std::optional<std::string>& shareType) {
    PinParams pinParams = parsePin(pinDesc, canInvert, canPullup);
    const std::string& pin = pinParams.pin;
    const std::string shareName = pinParams.chipName + ":" + pin;
    auto it = activePins_.find(shareName);
    if (it != activePins_.end()) {
        const PinParams& shareParams = it->second;
        if (allowMultiUse_.count(shareName)) {
            // exempt: fall through to return shared params
        } else if (!shareType.has_value() ||
                   *shareType != shareParams.shareType) {
            throw PinError("pin " + pin + " used multiple times in config");
        } else if (pinParams.invert != shareParams.invert ||
                   pinParams.pullup != shareParams.pullup) {
            throw PinError("Shared pin " + pin + " must have same polarity");
        }
        return shareParams;
    }
    pinParams.shareType = shareType.value_or("");
    activePins_[shareName] = pinParams;
    return pinParams;
}

std::shared_ptr<PrinterObject> PrinterPins::setupPin(
    const std::string& pinType, const std::string& pinDesc) {
    const bool canInvert =
        pinType == "endstop" || pinType == "digital_out" ||
        pinType == "pwm";
    const bool canPullup = pinType == "endstop";
    PinParams params = lookupPin(pinDesc, canInvert, canPullup);
    return params.chip->setupPin(pinType, params);
}

void PrinterPins::resetPinSharing(const PinParams& params) {
    activePins_.erase(params.chipName + ":" + params.pin);
}

std::shared_ptr<void> PrinterPins::getPinClass(const PinParams& params) const {
    const auto it =
        activePins_.find(params.chipName + ":" + params.pin);
    if (it == activePins_.end())
        return nullptr;
    return it->second.pinClass;
}

void PrinterPins::setPinClass(const PinParams& params,
                              std::shared_ptr<void> pinClass) {
    const std::string key = params.chipName + ":" + params.pin;
    const auto it = activePins_.find(key);
    if (it == activePins_.end())
        throw PinError("pin " + params.pin +
                       " has no active sharing entry");
    it->second.pinClass = std::move(pinClass);
}

PinResolver& PrinterPins::getPinResolver(const std::string& chipName) {
    auto it = resolvers_.find(chipName);
    if (it == resolvers_.end())
        throw PinError("Unknown chip name '" + chipName + "'");
    return it->second;
}

void PrinterPins::registerChip(const std::string& chipNameIn,
                               IPinChip* chip) {
    const std::string chipName = trimCopy(chipNameIn);
    if (chips_.count(chipName))
        throw PinError("Duplicate chip name '" + chipName + "'");
    chips_[chipName] = chip;
    resolvers_[chipName] = PinResolver{};
}

void PrinterPins::allowMultiUsePin(const std::string& pinDesc) {
    PinParams params = parsePin(pinDesc);
    allowMultiUse_[params.chipName + ":" + params.pin] = true;
}

// ---------------------------------------------------------------------------
// PrinterBoardAliases (extras/board_pins.py)
// ---------------------------------------------------------------------------

PrinterBoardAliases::PrinterBoardAliases(ConfigWrapper& config) {
    auto* printer = config.getPrinter();
    if (!printer)
        return;
    auto pinsObj = printer->lookupObject("pins", nullptr);
    auto* pins = dynamic_cast<PrinterPins*>(pinsObj.get());
    if (!pins)
        return;

    // Upstream: mcu_names = config.getlist('mcu', ('mcu',)) — the 'mcu'
    // option in this section, defaulting to ('mcu',).
    std::vector<std::string> mcuNames;
    if (config.fileconfig()->hasOption(config.getName(), "mcu")) {
        mcuNames = config.getList("mcu", ",");
    } else {
        mcuNames = {"mcu"};
    }
    std::vector<PinResolver*> resolvers;
    for (const auto& name : mcuNames)
        resolvers.push_back(&pins->getPinResolver(name));

    std::vector<std::string> options{"aliases"};
    for (const auto& opt : config.getPrefixOptions("aliases_"))
        options.push_back(opt);

    for (const auto& opt : options) {
        // getlists(opt, seps=('=',','), count=2) -> pairs.
        auto pairs = config.getLists(opt, {"=", ","}, 2);
        for (const auto& pair : pairs) {
            const std::string& name = pair.at(0);
            const std::string& value = pair.at(1);
            const bool reserved =
                value.size() >= 2 && value.front() == '<' &&
                value.back() == '>';
            for (auto* resolver : resolvers) {
                // Upstream passes `value` verbatim (brackets included) as
                // the reserve name.
                if (reserved)
                    resolver->reservePin(name, value);
                else
                    resolver->aliasPin(name, value);
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Module registration
// ---------------------------------------------------------------------------

void addPrinterObjectsPins(ConfigWrapper& config) {
    auto printer = config.getPrinter();
    if (printer)
        printer->addObject("pins", std::make_shared<PrinterPins>());
}

void registerBoardPinsModule(ModuleRegistry& registry) {
    auto factory = [](ConfigWrapper& config)
        -> std::shared_ptr<PrinterObject> {
        // Side-effect only; upstream object is not a printer object.
        (void)std::make_shared<PrinterBoardAliases>(config);
        return nullptr;
    };
    registry.registerModule("board_pins", ModuleKind::Singleton, factory,
                            factory);
}

} // namespace tether::klipper::host
