// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_master_fileoutput.cpp
 * @brief Tests for klippy debugoutput/fileoutput mode (upstream
 *        MCUConnectHelper._attach_file + serialhdl.connect_file):
 *        per-MCU output/dictionary file selection, dictionary install
 *        without an identify handshake, fileoutput clocksync, and the
 *        dummy get_config responses upstream modules expect.
 */

#include <gtest/gtest.h>

#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/McuClockSync.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/protocol/DataDictionary.hpp"

#include <filesystem>
#include <fstream>
#include <map>
#include <string>
#include <unistd.h>

using namespace tether::klipper;
using namespace tether::klipper::host;

namespace {

class TempDir {
public:
    TempDir()
    {
        path_ = std::filesystem::temp_directory_path() /
                ("tk_fileoutput_" + std::to_string(::getpid()) + "_" +
                 std::to_string(counter_++));
        std::filesystem::create_directories(path_);
    }
    ~TempDir()
    {
        std::error_code ec;
        std::filesystem::remove_all(path_, ec);
    }
    std::string file(const char* name) const
    {
        return (path_ / name).string();
    }
    static int counter_;
    std::filesystem::path path_;
};
int TempDir::counter_ = 0;

/// Minimal dictionary covering the bare-[mcu] connect flow: emergency_stop
/// (required by onSerialConnected), allocate_oids/finalize_config (always
/// emitted by finalizeConfig), CLOCK_FREQ/STATS_SUMSQ_BASE constants.
std::string makeDictJson()
{
    protocol::DataDictionary dict;
    dict.setVersion("fileoutput-test");
    dict.addCommand("emergency_stop");
    dict.addCommand("allocate_oids count=%u");
    dict.addCommand("finalize_config crc=%u");
    dict.addResponse("shutdown static_string_id=%s clock=%u");
    dict.addResponse("is_shutdown static_string_id=%s clock=%u");
    dict.addResponse("starting");
    dict.addConstant("CLOCK_FREQ", 180000000);
    dict.addConstantString("STATS_SUMSQ_BASE", "1");
    return dict.toJson();
}

void writeFile(const std::string& path, const std::string& data)
{
    std::ofstream f(path, std::ios::binary | std::ios::trunc);
    f << data;
}

std::string readFile(const std::string& path)
{
    std::ifstream f(path, std::ios::binary);
    return std::string((std::istreambuf_iterator<char>(f)),
                       std::istreambuf_iterator<char>());
}

struct Fixture {
    /**
     * @param mcuSection Config text (may hold several [mcu ...] sections).
     * @param dictEntries Extra start_args dictionary entries
     *        (e.g. {"dictionary_aux", path}); "dictionary" defaults to the
     *        fixture's dict file unless overridden.
     * @param withDictionary Whether the default "dictionary" entry is set.
     */
    Fixture(const std::string& mcuSection =
                "[mcu]\nserial = /tmp/x\n",
            std::map<std::string, std::string> dictEntries = {},
            bool withDictionary = true)
    {
        writeFile(dictPath_, makeDictJson());
        args.debugoutput = outPath_;
        if (withDictionary)
            args.dictionary["dictionary"] = dictPath_;
        for (auto& [k, v] : dictEntries)
            args.dictionary[k] = v;
        printer = std::make_unique<Printer>(reactor, args);
        printer->addObject("pins", std::make_shared<PrinterPins>());
        fc_ = ConfigFileReader::buildFileconfig(mcuSection, "t.cfg");
        tracking_ = std::make_shared<ConfigAccessTracking>();
    }

    std::unique_ptr<ConfigWrapper> makeMcuConfig(const char* section)
    {
        return std::make_unique<ConfigWrapper>(printer.get(), &fc_,
                                               tracking_, section);
    }

    TempDir tmp_;
    Reactor reactor;
    StartArgs args;
    std::unique_ptr<Printer> printer;
    ConfigFile fc_;
    ConfigAccessTrackingPtr tracking_;
    std::string dictPath_{tmp_.file("dict.json")};
    std::string outPath_{tmp_.file("mcu_out.bin")};
};

} // namespace

TEST(Fileoutput, ConnectInstallsDictionaryWithoutHandshake)
{
    Fixture f;
    auto cfg = f.makeMcuConfig("mcu");
    auto sync = std::make_shared<McuClockSync>(f.reactor);
    auto mcu = std::make_shared<Mcu>(*cfg, sync); // no transport override

    ASSERT_NO_THROW(mcu->connectMcu());
    ASSERT_TRUE(mcu->serial().isConnected());
    EXPECT_TRUE(mcu->isFileoutput());

    // Dictionary came from the file — constants and commands resolve.
    EXPECT_DOUBLE_EQ(mcu->serial().getConstantFloat("CLOCK_FREQ"),
                     180000000.0);
    EXPECT_TRUE(mcu->serial().dict().lookupCommand("emergency_stop"));

    // Output file exists (created/truncated by FileTransport::open).
    EXPECT_TRUE(std::filesystem::exists(f.outPath_));
}

TEST(Fileoutput, ConfigFlowWritesCommandsAndBypassesGetConfig)
{
    Fixture f;
    auto cfg = f.makeMcuConfig("mcu");
    auto sync = std::make_shared<McuClockSync>(f.reactor);
    auto mcu = std::make_shared<Mcu>(*cfg, sync);
    mcu->connectMcu();
    ASSERT_TRUE(mcu->serial().isConnected());

    // klippy:connect runs the config state machine; get_config is answered
    // by the upstream fileoutput dummy ({is_config:0, move_count:500}).
    f.printer->sendEvent("klippy:connect");

    // finalizeConfig always emits allocate_oids + finalize_config — those
    // must land in the debugoutput file as wire blocks.
    const std::string out = readFile(f.outPath_);
    EXPECT_FALSE(out.empty()) << "debugoutput file has no command blocks";

    // isFileoutput clock-sync: no queries, print time pinned to 0.
    EXPECT_EQ(mcu->estimatedPrintTime(f.reactor.monotonic()), 0.0);
}

TEST(Fileoutput, AuxMcuConnectsWithSuffixedFiles)
{
    TempDir tmp;
    const std::string dictJson = makeDictJson();
    const std::string dictPath = tmp.file("dict.json");
    const std::string auxDictPath = tmp.file("dict_aux.json");
    writeFile(dictPath, dictJson);
    writeFile(auxDictPath, dictJson);
    const std::string outBase = tmp.file("mcu_debug.bin");

    Reactor reactor;
    StartArgs args;
    args.debugoutput = outBase;
    args.dictionary["dictionary"] = dictPath;
    args.dictionary["dictionary_aux"] = auxDictPath;
    Printer printer{reactor, args};
    printer.addObject("pins", std::make_shared<PrinterPins>());

    ConfigFile fc = ConfigFileReader::buildFileconfig(
        "[mcu]\nserial = /tmp/x\n[mcu aux]\nserial = /tmp/y\n", "t.cfg");
    auto tracking = std::make_shared<ConfigAccessTracking>();

    auto cfgAux = std::make_unique<ConfigWrapper>(&printer, &fc,
                                                  tracking, "mcu aux");
    auto syncAux = std::make_shared<McuClockSync>(reactor);
    auto mcuAux = std::make_shared<Mcu>(*cfgAux, syncAux);
    ASSERT_EQ(mcuAux->name(), "aux");
    ASSERT_NO_THROW(mcuAux->connectMcu());
    ASSERT_TRUE(mcuAux->serial().isConnected());

    // 'aux' writes to <debugoutput>-aux and reads dictionary_aux.
    EXPECT_TRUE(std::filesystem::exists(outBase + "-aux"));
    EXPECT_FALSE(std::filesystem::exists(outBase));
}

TEST(Fileoutput, MissingDictionaryKeyThrows)
{
    Fixture f("[mcu]\nserial = /tmp/x\n", {}, false);
    auto cfg = f.makeMcuConfig("mcu");
    auto sync = std::make_shared<McuClockSync>(f.reactor);
    auto mcu = std::make_shared<Mcu>(*cfg, sync);
    EXPECT_THROW(mcu->connectMcu(), McuError);
}

TEST(Fileoutput, MissingDictionaryFileThrows)
{
    TempDir tmp;
    Reactor reactor;
    StartArgs args;
    args.debugoutput = tmp.file("out.bin");
    args.dictionary["dictionary"] = tmp.file("nonexistent.json");
    Printer printer{reactor, args};
    printer.addObject("pins", std::make_shared<PrinterPins>());
    ConfigFile fc =
        ConfigFileReader::buildFileconfig("[mcu]\nserial = /tmp/x\n", "t");
    auto tracking = std::make_shared<ConfigAccessTracking>();
    ConfigWrapper cfg(&printer, &fc, tracking, "mcu");
    auto sync = std::make_shared<McuClockSync>(reactor);
    auto mcu = std::make_shared<Mcu>(cfg, sync);
    EXPECT_THROW(mcu->connectMcu(), McuError);
}
