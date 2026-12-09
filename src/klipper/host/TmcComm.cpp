// TmcComm.cpp — port of upstream klippy/extras/tmc_uart.py plus the SPI
// transports of tmc2130.py (MCU_TMC_SPI_chain/MCU_TMC_SPI) and tmc2660.py
// (MCU_TMC2660_SPI).

#include "tether/klipper/host/TmcComm.hpp"

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/protocol/ParameterFormat.hpp"

#include <algorithm>
#include <cstring>

namespace tether::klipper::host {

namespace {

protocol::ParamValue pi(int64_t v)
{
    protocol::ParamValue pv;
    pv.integer = static_cast<int32_t>(v);
    pv.isInteger = true;
    return pv;
}

protocol::ParamValue pb(const std::vector<uint8_t>& bytes)
{
    protocol::ParamValue pv;
    pv.bytes = bytes;
    pv.isInteger = false;
    return pv;
}

protocol::ParamValue pb(const std::string& bytes)
{
    protocol::ParamValue pv;
    pv.bytes.assign(bytes.begin(), bytes.end());
    pv.isInteger = false;
    return pv;
}

std::string paramString(const StatusMap& p, const char* name)
{
    const auto it = p.items.find(name);
    if (it == p.items.end())
        return {};
    if (const auto* s = std::get_if<std::string>(&it->second.data))
        return *s;
    return {};
}

double paramDouble(const StatusMap& p, const char* name)
{
    const auto it = p.items.find(name);
    if (it == p.items.end())
        return 0.;
    if (const auto* d = std::get_if<double>(&it->second.data))
        return *d;
    if (const auto* i = std::get_if<int64_t>(&it->second.data))
        return static_cast<double>(*i);
    return 0.;
}

std::string lastNamePart(const std::string& sectionName)
{
    const auto pos = sectionName.find_last_of(' ');
    return pos == std::string::npos ? sectionName
                                    : sectionName.substr(pos + 1);
}

Mcu& mcuFromChip(IPinChip* chip, const char* what)
{
    auto* mcu = dynamic_cast<Mcu*>(chip);
    if (!mcu)
        throw PinError(std::string(what) + " pin is not on an mcu");
    return *mcu;
}

bool debugOutputEnabled(Printer* printer)
{
    return printer->startArgs().debugoutput.has_value();
}

} // namespace

// ---------------------------------------------------------------------------
// TmcDevice::getRegister default
// ---------------------------------------------------------------------------

Task<uint32_t> TmcDevice::getRegister(const std::string& regName)
{
    TmcRegRaw raw = co_await getRegisterRaw(regName);
    co_return raw.data.value_or(0);
}

// ---------------------------------------------------------------------------
// TmcAnalogMux (upstream MCU_analog_mux)
// ---------------------------------------------------------------------------

TmcAnalogMux::TmcAnalogMux(Mcu& mcu, uint32_t cmdQueue,
                           const std::vector<std::string>& selectPinsDesc)
    : mcu_(mcu), cmdQueue_(cmdQueue)
{
    Printer* printer = mcu_.printer();
    auto pinsObj = printer->lookupObject("pins", nullptr);
    auto* ppins = dynamic_cast<PrinterPins*>(pinsObj.get());
    if (!ppins)
        throw PinError("pins object not available");
    std::vector<PinParams> selectPinParams;
    for (const auto& spd : selectPinsDesc)
        selectPinParams.push_back(ppins->lookupPin(spd, true, false));
    for (const auto& pp : selectPinParams) {
        oids_.push_back(mcu_.createOid());
        pins_.push_back(pp.pin);
        pinValues_.push_back(-1);
    }
    for (size_t i = 0; i < oids_.size(); ++i) {
        mcu_.addConfigCmd(
            "config_digital_out oid=" + std::to_string(oids_[i]) +
            " pin=" + pins_[i] +
            " value=0 default_value=0 max_duration=0");
    }
    mcu_.registerConfigCallback([this] { buildConfig(); });
}

void TmcAnalogMux::buildConfig()
{
    updatePinCmd_ = mcu_.lookupCommand(
        "update_digital_out oid=%c value=%c", cmdQueue_);
}

std::vector<int> TmcAnalogMux::getInstanceId(
    const std::vector<std::string>& selectPinsDesc)
{
    Printer* printer = mcu_.printer();
    auto pinsObj = printer->lookupObject("pins", nullptr);
    auto* ppins = dynamic_cast<PrinterPins*>(pinsObj.get());
    if (!ppins)
        throw PinError("pins object not available");
    std::vector<PinParams> selectPinParams;
    for (const auto& spd : selectPinsDesc)
        selectPinParams.push_back(ppins->parsePin(spd, true, false));
    for (const auto& pp : selectPinParams) {
        if (pp.chip != &mcu_)
            throw ConfigError("TMC mux pins must be on the same mcu");
    }
    std::vector<std::string> pins;
    for (const auto& pp : selectPinParams)
        pins.push_back(pp.pin);
    if (pins != pins_)
        throw ConfigError(
            "All TMC mux instances must use identical pins");
    std::vector<int> instanceId;
    for (const auto& pp : selectPinParams)
        instanceId.push_back(pp.invert ? 0 : 1);
    return instanceId;
}

void TmcAnalogMux::activate(const std::vector<int>& instanceId)
{
    for (size_t i = 0; i < oids_.size(); ++i) {
        if (pinValues_[i] != instanceId[i] && updatePinCmd_) {
            updatePinCmd_->send({pi(oids_[i]), pi(instanceId[i])});
        }
    }
    pinValues_ = instanceId;
}

// ---------------------------------------------------------------------------
// PrinterTmcUartShared / lookup_tmc_uart_mutex
// ---------------------------------------------------------------------------

ReactorMutex lookupTmcUartMutex(Mcu& mcu)
{
    Printer* printer = mcu.printer();
    auto obj = printer->lookupObject("tmc_uart", nullptr);
    if (!obj) {
        auto shared = std::make_shared<PrinterTmcUartShared>(printer);
        printer->addObject("tmc_uart", shared);
        obj = shared;
    }
    auto* shared = dynamic_cast<PrinterTmcUartShared*>(obj.get());
    if (!shared)
        throw ConfigError("'tmc_uart' object has unexpected type");
    auto it = shared->mcuMutexes.find(&mcu);
    if (it == shared->mcuMutexes.end())
        it = shared->mcuMutexes.emplace(&mcu, printer->reactor().mutex())
                 .first;
    return it->second;
}

// ---------------------------------------------------------------------------
// TmcUartBitbang (upstream MCU_TMC_uart_bitbang)
// ---------------------------------------------------------------------------

TmcUartBitbang::TmcUartBitbang(
    const PinParams& rxParams, const PinParams& txParams,
    std::optional<std::vector<std::string>> selectPinsDesc)
    : mcu_(mcuFromChip(rxParams.chip, "TMC uart rx"))
    , mutex_(lookupTmcUartMutex(mcu_))
    , pullup_(rxParams.pullup)
    , rxPin_(rxParams.pin)
    , txPin_(txParams.pin)
    , oid_(mcu_.createOid())
    , cmdQueue_(mcu_.allocCommandQueue())
{
    if (selectPinsDesc.has_value())
        analogMux_ = std::make_unique<TmcAnalogMux>(mcu_, cmdQueue_,
                                                    *selectPinsDesc);
    mcu_.registerConfigCallback([this] { buildConfig(); });
}

void TmcUartBitbang::buildConfig()
{
    // Upstream TMC_BAUD_RATE / TMC_BAUD_RATE_AVR.
    int baud = 40000;
    std::string mcuType;
    const auto it = mcu_.serial().constants().find("MCU");
    if (it != mcu_.serial().constants().end()) {
        if (const auto* s = std::get_if<std::string>(&it->second))
            mcuType = *s;
        else if (const auto* i = std::get_if<int64_t>(&it->second))
            mcuType = std::to_string(*i);
    }
    if (mcuType.rfind("atmega", 0) == 0 ||
        mcuType.rfind("at90usb", 0) == 0)
        baud = 9000;
    const int64_t bitTicks = mcu_.secondsToClock(1. / baud);
    mcu_.addConfigCmd(
        "config_tmcuart oid=" + std::to_string(oid_) +
        " rx_pin=" + rxPin_ + " pull_up=" + std::to_string(pullup_) +
        " tx_pin=" + txPin_ + " bit_time=" + std::to_string(bitTicks));
    tmcuartSendCmd_ = mcu_.lookupQueryCommand(
        "tmcuart_send oid=%c write=%*s read=%c",
        "tmcuart_response oid=%c read=%*s",
        static_cast<uint8_t>(oid_), cmdQueue_, true);
}

std::optional<std::vector<int>> TmcUartBitbang::registerInstance(
    const PinParams& rxParams, const PinParams& txParams,
    const std::optional<std::vector<std::string>>& selectPinsDesc,
    int addr)
{
    if (rxParams.pin != rxPin_ || txParams.pin != txPin_ ||
        selectPinsDesc.has_value() != (analogMux_ != nullptr))
        throw ConfigError("Shared TMC uarts must use the same pins");
    std::optional<std::vector<int>> instanceId;
    if (analogMux_)
        instanceId = analogMux_->getInstanceId(*selectPinsDesc);
    const auto key = std::make_pair(instanceId, addr);
    if (instances_.count(key))
        throw ConfigError(
            "Shared TMC uarts need unique address or select_pins polarity");
    instances_.insert(key);
    return instanceId;
}

uint8_t TmcUartBitbang::calcCrc8(const std::vector<uint8_t>& data)
{
    // Upstream _calc_crc8: CRC8-ATM, LSB-first bit loop.
    uint8_t crc = 0;
    for (uint8_t b0 : data) {
        uint32_t b = b0;
        for (int i = 0; i < 8; ++i) {
            if ((crc >> 7) ^ (b & 0x01))
                crc = static_cast<uint8_t>((crc << 1) ^ 0x07);
            else
                crc = static_cast<uint8_t>(crc << 1);
            b >>= 1;
        }
    }
    return crc;
}

std::vector<uint8_t>
TmcUartBitbang::addSerialBits(const std::vector<uint64_t>& data)
{
    // Upstream _add_serial_bits: 10 bits per byte (start+8 data+stop),
    // packed LSB-first. `out` is a bigint upstream — __int128 covers
    // the maximum 8-byte message (80 bits).
    unsigned __int128 out = 0;
    int pos = 0;
    for (uint64_t d : data) {
        const unsigned __int128 b =
            (static_cast<unsigned __int128>(d) << 1) | 0x200;
        out |= b << pos;
        pos += 10;
    }
    std::vector<uint8_t> res;
    for (int i = 0; i < (pos + 7) / 8; ++i)
        res.push_back(static_cast<uint8_t>((out >> (i * 8)) & 0xff));
    return res;
}

std::vector<uint8_t> TmcUartBitbang::encodeRead(uint8_t sync, int addr,
                                                uint32_t reg)
{
    // Upstream _encode_read.
    std::vector<uint8_t> msg = {sync, static_cast<uint8_t>(addr),
                                static_cast<uint8_t>(reg)};
    msg.push_back(calcCrc8(msg));
    return addSerialBits({msg[0], msg[1], msg[2], msg[3]});
}

std::vector<uint8_t> TmcUartBitbang::encodeWrite(uint8_t sync, int addr,
                                                 uint32_t reg, uint32_t val)
{
    // Upstream _encode_write.
    std::vector<uint8_t> msg = {sync, static_cast<uint8_t>(addr),
                                static_cast<uint8_t>(reg),
                                static_cast<uint8_t>((val >> 24) & 0xff),
                                static_cast<uint8_t>((val >> 16) & 0xff),
                                static_cast<uint8_t>((val >> 8) & 0xff),
                                static_cast<uint8_t>(val & 0xff)};
    msg.push_back(calcCrc8(msg));
    return addSerialBits({msg[0], msg[1], msg[2], msg[3], msg[4], msg[5],
                          msg[6], msg[7]});
}

std::optional<uint32_t>
TmcUartBitbang::decodeRead(uint32_t reg, const std::string& data)
{
    // Upstream _decode_read.
    if (data.size() != 10)
        return std::nullopt;
    unsigned __int128 mval = 0;
    int pos = 0;
    for (unsigned char d : data) {
        mval |= static_cast<unsigned __int128>(d) << pos;
        pos += 8;
    }
    const uint32_t val =
        (static_cast<uint32_t>((mval >> 31) & 0xff) << 24) |
        (static_cast<uint32_t>((mval >> 41) & 0xff) << 16) |
        (static_cast<uint32_t>((mval >> 51) & 0xff) << 8) |
        static_cast<uint32_t>((mval >> 61) & 0xff);
    const auto encoded = encodeWrite(0x05, 0xff, reg, val);
    if (encoded.size() != data.size() ||
        !std::equal(encoded.begin(), encoded.end(), data.begin(),
                    [](uint8_t a, char b) {
                        return a == static_cast<uint8_t>(b);
                    }))
        return std::nullopt;
    return val;
}

Task<TmcRegRaw>
TmcUartBitbang::regRead(
    const std::optional<std::vector<int>>& instanceId, int addr,
    uint32_t reg)
{
    reapWrites();
    if (analogMux_ && instanceId.has_value())
        analogMux_->activate(*instanceId);
    const auto msg = encodeRead(0xf5, addr, reg);
    if (!tmcuartSendCmd_)
        throw McuCommandError("tmcuart_send command not built");
    // GCC 11 ICEs when an initializer_list of class-type elements is
    // materialized inside a co_await expression — hoist it out.
    const std::vector<protocol::ParamValue> args{
        pi(oid_), pb(msg), pi(10)};
    const auto params =
        co_await tmcuartSendCmd_->send(args);
    const std::string readBytes = paramString(params, "read");
    TmcRegRaw raw;
    raw.data = decodeRead(reg, readBytes);
    raw.receiveTime = paramDouble(params, "#receive_time");
    co_return raw;
}

void TmcUartBitbang::regWrite(
    const std::optional<std::vector<int>>& instanceId, int addr, uint32_t reg,
    uint32_t val, std::optional<double> printTime)
{
    reapWrites();
    int64_t minclock = 0;
    if (printTime.has_value())
        minclock = mcu_.printTimeToClock(*printTime);
    if (analogMux_ && instanceId.has_value())
        analogMux_->activate(*instanceId);
    const auto msg = encodeWrite(0xf5, addr, reg | 0x80, val);
    if (!tmcuartSendCmd_)
        throw McuCommandError("tmcuart_send command not built");
    auto task = tmcuartSendCmd_->send({pi(oid_), pb(msg), pi(0)}, minclock);
    pendingWrites_.push_back(std::move(task));
}

void TmcUartBitbang::reapWrites()
{
    pendingWrites_.erase(
        std::remove_if(pendingWrites_.begin(), pendingWrites_.end(),
                       [](const Task<ResponseParams>& t) {
                           return t.done();
                       }),
        pendingWrites_.end());
}

// ---------------------------------------------------------------------------
// lookup_tmc_uart_bitbang (upstream)
// ---------------------------------------------------------------------------

TmcUartLookup lookupTmcUartBitbang(ConfigWrapper& config, int maxAddr)
{
    Printer* printer = config.getPrinter();
    auto pinsObj = printer->lookupObject("pins", nullptr);
    auto* ppins = dynamic_cast<PrinterPins*>(pinsObj.get());
    if (!ppins)
        throw PinError("pins object not available");
    const PinParams rxParams = ppins->lookupPin(
        config.get("uart_pin"), false, true, "tmc_uart_rx");
    const auto txPinDesc = config.getOr("tx_pin", std::nullopt);
    const PinParams txParams =
        txPinDesc.has_value()
            ? ppins->lookupPin(*txPinDesc, false, false, "tmc_uart_tx")
            : rxParams;
    if (rxParams.chip != txParams.chip)
        throw PinError("TMC uart rx and tx pins must be on the same mcu");
    const auto selectPinsDesc = config.getListOr("select_pins", std::nullopt);
    const int addr = static_cast<int>(
        config.getIntOr("uart_address", int64_t{0}, int64_t{0},
                         int64_t{maxAddr})
            .value_or(0));
    std::shared_ptr<TmcUartBitbang> mcuUart;
    const auto cls = ppins->getPinClass(rxParams);
    if (cls)
        mcuUart = std::static_pointer_cast<TmcUartBitbang>(cls);
    else {
        mcuUart = std::make_shared<TmcUartBitbang>(
            rxParams, txParams, selectPinsDesc);
        ppins->setPinClass(rxParams, mcuUart);
    }
    const auto instanceId = mcuUart->registerInstance(
        rxParams, txParams, selectPinsDesc, addr);
    return {instanceId, addr, mcuUart};
}

// ---------------------------------------------------------------------------
// McuTmcUart (upstream MCU_TMC_uart)
// ---------------------------------------------------------------------------

McuTmcUart::McuTmcUart(ConfigWrapper& config,
                       std::map<std::string, uint32_t> nameToReg,
                       TmcFieldHelper& fields, int maxAddr,
                       double tmcFrequency)
    : printer_(config.getPrinter())
    , name_(lastNamePart(config.getName()))
    , nameToReg_(std::move(nameToReg))
    , fields_(fields)
    , tmcFrequency_(tmcFrequency)
    , debugOutput_(debugOutputEnabled(printer_))
{
    const auto lookup = lookupTmcUartBitbang(config, maxAddr);
    instanceId_ = lookup.instanceId;
    addr_ = lookup.addr;
    uart_ = lookup.uart;
    mutex_ = uart_->mutex();
}

Task<TmcRegRaw> McuTmcUart::doGetRegister(const std::string& regName)
{
    const auto it = nameToReg_.find(regName);
    if (it == nameToReg_.end())
        throw CommandError("Unknown TMC register '" + regName + "'");
    const uint32_t reg = it->second;
    if (debugOutput_) {
        TmcRegRaw raw;
        raw.data = 0;
        raw.receiveTime = 0.;
        co_return raw;
    }
    for (int retry = 0; retry < 5; ++retry) {
        TmcRegRaw raw =
            co_await uart_->regRead(instanceId_, addr_, reg);
        if (raw.data.has_value())
            co_return raw;
    }
    throw CommandError("Unable to read tmc uart '" + name_ +
                       "' register " + regName);
}

Task<TmcRegRaw> McuTmcUart::getRegisterRaw(const std::string& regName)
{
    auto guard = co_await mutex_.lock();
    TmcRegRaw raw = co_await doGetRegister(regName);
    co_return raw;
}

Task<void> McuTmcUart::setRegister(const std::string& regName,
                                   uint32_t value,
                                   std::optional<double> printTime)
{
    const auto it = nameToReg_.find(regName);
    if (it == nameToReg_.end())
        throw CommandError("Unknown TMC register '" + regName + "'");
    const uint32_t reg = it->second;
    if (debugOutput_)
        co_return;
    auto guard = co_await mutex_.lock();
    for (int retry = 0; retry < 5; ++retry) {
        int64_t ifcnt;
        if (ifcnt_.has_value()) {
            ifcnt = *ifcnt_;
        } else {
            TmcRegRaw raw = co_await doGetRegister("IFCNT");
            ifcnt = static_cast<int64_t>(raw.data.value_or(0));
            ifcnt_ = ifcnt;
        }
        uart_->regWrite(instanceId_, addr_, reg, value, printTime);
        TmcRegRaw raw = co_await doGetRegister("IFCNT");
        ifcnt_ = static_cast<int64_t>(raw.data.value_or(0));
        if (*ifcnt_ == (ifcnt + 1) & 0xff)
            co_return;
    }
    throw CommandError("Unable to write tmc uart '" + name_ +
                       "' register " + regName);
}

// ---------------------------------------------------------------------------
// McuTmcSpiChain (upstream MCU_TMC_SPI_chain)
// ---------------------------------------------------------------------------

McuTmcSpiChain::McuTmcSpiChain(ConfigWrapper& config, int chainLen)
    : printer_(config.getPrinter())
    , chainLen_(chainLen)
    , mutex_(printer_->reactor().mutex())
    , debugOutput_(debugOutputEnabled(printer_))
{
    std::optional<std::string> share;
    if (chainLen_ > 1)
        share = "tmc_spi_cs";
    spi_ = mcuSpiFromConfig(config, 3, "cs_pin", 4000000, share);
}

std::vector<uint8_t>
McuTmcSpiChain::buildCmd(const std::vector<uint8_t>& data,
                         int chainPos) const
{
    std::vector<uint8_t> cmd;
    cmd.insert(cmd.end(), (chainLen_ - chainPos) * 5, 0x00);
    cmd.insert(cmd.end(), data.begin(), data.end());
    cmd.insert(cmd.end(), (chainPos - 1) * 5, 0x00);
    return cmd;
}

Task<TmcRegRaw> McuTmcSpiChain::regRead(int reg, int chainPos)
{
    const auto cmd = buildCmd({static_cast<uint8_t>(reg), 0, 0, 0, 0},
                              chainPos);
    spi_->spiSend(cmd);
    if (debugOutput_) {
        TmcRegRaw raw;
        raw.data = 0;
        raw.spiStatus = 0;
        co_return raw;
    }
    const auto params = co_await spi_->spiTransfer(cmd);
    const std::string resp = paramString(params, "response");
    const size_t base =
        static_cast<size_t>(chainLen_ - chainPos) * 5;
    TmcRegRaw raw;
    if (resp.size() >= base + 5) {
        raw.spiStatus = static_cast<uint8_t>(resp[base]);
        raw.data = (static_cast<uint32_t>(static_cast<uint8_t>(resp[base + 1]))
                    << 24) |
                   (static_cast<uint32_t>(static_cast<uint8_t>(resp[base + 2]))
                    << 16) |
                   (static_cast<uint32_t>(static_cast<uint8_t>(resp[base + 3]))
                    << 8) |
                   static_cast<uint32_t>(static_cast<uint8_t>(resp[base + 4]));
    }
    raw.receiveTime = paramDouble(params, "#receive_time");
    co_return raw;
}

Task<uint32_t>
McuTmcSpiChain::regWrite(int reg, uint32_t val, int chainPos,
                         std::optional<double> printTime)
{
    int64_t minclock = 0;
    if (printTime.has_value())
        minclock = spi_->getMcu().printTimeToClock(*printTime);
    const auto writeCmd =
        buildCmd({static_cast<uint8_t>((reg | 0x80) & 0xff),
                  static_cast<uint8_t>((val >> 24) & 0xff),
                  static_cast<uint8_t>((val >> 16) & 0xff),
                  static_cast<uint8_t>((val >> 8) & 0xff),
                  static_cast<uint8_t>(val & 0xff)},
                 chainPos);
    if (debugOutput_) {
        spi_->spiSend(writeCmd, minclock);
        co_return val;
    }
    const auto dummyRead =
        buildCmd({0, 0, 0, 0, 0}, chainPos);
    const auto params = co_await spi_->spiTransferWithPreface(
        writeCmd, dummyRead, minclock);
    const std::string resp = paramString(params, "response");
    const size_t base =
        static_cast<size_t>(chainLen_ - chainPos) * 5;
    uint32_t result = val;
    if (resp.size() >= base + 5) {
        result =
            (static_cast<uint32_t>(static_cast<uint8_t>(resp[base + 1]))
             << 24) |
            (static_cast<uint32_t>(static_cast<uint8_t>(resp[base + 2]))
             << 16) |
            (static_cast<uint32_t>(static_cast<uint8_t>(resp[base + 3]))
             << 8) |
            static_cast<uint32_t>(static_cast<uint8_t>(resp[base + 4]));
    }
    co_return result;
}

// ---------------------------------------------------------------------------
// lookup_tmc_spi_chain (upstream)
// ---------------------------------------------------------------------------

TmcSpiChainLookup lookupTmcSpiChain(ConfigWrapper& config)
{
    Printer* printer = config.getPrinter();
    auto pinsObj = printer->lookupObject("pins", nullptr);
    auto* ppins = dynamic_cast<PrinterPins*>(pinsObj.get());
    if (!ppins)
        throw PinError("pins object not available");
    const auto chainLenOpt = config.getIntOr(
        "chain_length", std::nullopt, int64_t{2}, std::nullopt);
    if (!chainLenOpt.has_value()) {
        // Simple, non daisy chained SPI connection.
        return {std::make_shared<McuTmcSpiChain>(config, 1), 1};
    }
    const int chainLen = static_cast<int>(*chainLenOpt);
    // Shared SPI bus - lookup existing MCU_TMC_SPI_chain.
    const PinParams csPinParams = ppins->lookupPin(
        config.get("cs_pin"), false, false, "tmc_spi_cs");
    std::shared_ptr<McuTmcSpiChain> tmcSpi;
    const auto cls = ppins->getPinClass(csPinParams);
    if (cls)
        tmcSpi = std::static_pointer_cast<McuTmcSpiChain>(cls);
    else {
        tmcSpi = std::make_shared<McuTmcSpiChain>(config, chainLen);
        ppins->setPinClass(csPinParams, tmcSpi);
    }
    if (chainLen != tmcSpi->chainLen())
        throw ConfigError("TMC SPI chain must have same length");
    const int chainPos = static_cast<int>(config.getInt(
        "chain_position", int64_t{1}, int64_t{chainLen}));
    if (std::find(tmcSpi->takenChainPositions.begin(),
                  tmcSpi->takenChainPositions.end(),
                  chainPos) != tmcSpi->takenChainPositions.end())
        throw ConfigError("TMC SPI chain can not have duplicate position");
    tmcSpi->takenChainPositions.push_back(chainPos);
    return {tmcSpi, chainPos};
}

// ---------------------------------------------------------------------------
// McuTmcSpi (upstream MCU_TMC_SPI)
// ---------------------------------------------------------------------------

McuTmcSpi::McuTmcSpi(ConfigWrapper& config,
                     std::map<std::string, uint32_t> nameToReg,
                     TmcFieldHelper& fields, double tmcFrequency)
    : printer_(config.getPrinter())
    , name_(lastNamePart(config.getName()))
    , nameToReg_(std::move(nameToReg))
    , fields_(fields)
    , tmcSpi_(lookupTmcSpiChain(config))
    , tmcFrequency_(tmcFrequency)
{
}

Task<TmcRegRaw> McuTmcSpi::getRegisterRaw(const std::string& regName)
{
    const auto it = nameToReg_.find(regName);
    if (it == nameToReg_.end())
        throw CommandError("Unknown TMC register '" + regName + "'");
    auto guard = co_await tmcSpi_.chain->mutex().lock();
    TmcRegRaw raw = co_await tmcSpi_.chain->regRead(it->second,
                                                 tmcSpi_.chainPos);
    co_return raw;
}

Task<void> McuTmcSpi::setRegister(const std::string& regName,
                                  uint32_t value,
                                  std::optional<double> printTime)
{
    const auto it = nameToReg_.find(regName);
    if (it == nameToReg_.end())
        throw CommandError("Unknown TMC register '" + regName + "'");
    auto guard = co_await tmcSpi_.chain->mutex().lock();
    for (int retry = 0; retry < 5; ++retry) {
        const uint32_t v = co_await tmcSpi_.chain->regWrite(
            it->second, value, tmcSpi_.chainPos, printTime);
        if (v == value)
            co_return;
    }
    throw CommandError("Unable to write tmc spi '" + name_ +
                       "' register " + regName);
}

// ---------------------------------------------------------------------------
// McuTmc2660Spi (upstream MCU_TMC2660_SPI)
// ---------------------------------------------------------------------------

const std::vector<std::string>& McuTmc2660Spi::readRegisters()
{
    static const std::vector<std::string> regs = {
        "READRSP@RDSEL0", "READRSP@RDSEL1", "READRSP@RDSEL2"};
    return regs;
}

McuTmc2660Spi::McuTmc2660Spi(ConfigWrapper& config,
                             std::map<std::string, uint32_t> nameToReg,
                             TmcFieldHelper& fields)
    : printer_(config.getPrinter())
    , name_(lastNamePart(config.getName()))
    , mutex_(printer_->reactor().mutex())
    , spi_(mcuSpiFromConfig(config, 0, "cs_pin", 4000000))
    , nameToReg_(std::move(nameToReg))
    , fields_(fields)
    , debugOutput_(debugOutputEnabled(printer_))
{
}

Task<TmcRegRaw> McuTmc2660Spi::getRegisterRaw(const std::string& regName)
{
    const auto& regs = readRegisters();
    const auto rdselIt = std::find(regs.begin(), regs.end(), regName);
    if (rdselIt == regs.end())
        throw CommandError("Unknown TMC2660 read register '" + regName +
                           "'");
    const int newRdsel =
        static_cast<int>(rdselIt - regs.begin());
    const auto drvIt = nameToReg_.find("DRVCONF");
    if (drvIt == nameToReg_.end())
        throw CommandError("TMC2660 missing DRVCONF register");
    const uint32_t reg = drvIt->second;
    if (debugOutput_) {
        TmcRegRaw raw;
        raw.data = 0;
        co_return raw;
    }
    auto guard = co_await mutex_.lock();
    const int64_t oldRdsel = fields_.getField("rdsel");
    const uint32_t val =
        fields_.setField("rdsel", newRdsel);
    const std::vector<uint8_t> msg = {
        static_cast<uint8_t>(((val >> 16) | reg) & 0xff),
        static_cast<uint8_t>((val >> 8) & 0xff),
        static_cast<uint8_t>(val & 0xff)};
    if (newRdsel != oldRdsel) {
        // Must set RDSEL value first.
        spi_->spiSend(msg);
    }
    const auto params = co_await spi_->spiTransfer(msg);
    const std::string resp = paramString(params, "response");
    TmcRegRaw raw;
    if (resp.size() >= 3) {
        raw.data = (static_cast<uint32_t>(static_cast<uint8_t>(resp[0]))
                    << 16) |
                   (static_cast<uint32_t>(static_cast<uint8_t>(resp[1]))
                    << 8) |
                   static_cast<uint32_t>(static_cast<uint8_t>(resp[2]));
    }
    raw.receiveTime = paramDouble(params, "#receive_time");
    co_return raw;
}

Task<void> McuTmc2660Spi::setRegister(const std::string& regName,
                                      uint32_t value,
                                      std::optional<double> printTime)
{
    int64_t minclock = 0;
    if (printTime.has_value())
        minclock = spi_->getMcu().printTimeToClock(*printTime);
    const auto it = nameToReg_.find(regName);
    if (it == nameToReg_.end())
        throw CommandError("Unknown TMC register '" + regName + "'");
    const uint32_t reg = it->second;
    const std::vector<uint8_t> msg = {
        static_cast<uint8_t>(((value >> 16) | reg) & 0xff),
        static_cast<uint8_t>((value >> 8) & 0xff),
        static_cast<uint8_t>(value & 0xff)};
    auto guard = co_await mutex_.lock();
    spi_->spiSend(msg, minclock);
    co_return;
}

} // namespace tether::klipper::host
