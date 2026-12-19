// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_master_logger.cpp
 * @brief Tests for KlippyFileLogger — the C++ port of upstream
 *        queuelogger.py: verbatim line writes, midnight rotation with
 *        .1..N backups, and sorted rollover-info blocks on rotation.
 */

#include <gtest/gtest.h>

#include "tether/klipper/host/KlippyFileLogger.hpp"

#include <filesystem>
#include <fstream>
#include <string>
#include <unistd.h>

namespace tether::klipper::host {
namespace {

class TempDir {
public:
    TempDir()
    {
        path_ = std::filesystem::temp_directory_path() /
                ("tk_logger_" + std::to_string(::getpid()) + "_" +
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

std::string readAll(const std::string& path)
{
    std::ifstream f(path, std::ios::binary);
    return std::string((std::istreambuf_iterator<char>(f)),
                       std::istreambuf_iterator<char>());
}

} // namespace

TEST(KlippyFileLogger, WritesLinesAndRolloverInfoOnRotate) {
    TempDir dir;
    const std::string path = dir.file("klippy.log");
    {
        KlippyFileLogger log(path, 3);
        ASSERT_TRUE(log.isOpen());
        log("line one");
        log.setRolloverInfo("mcu", "MCU 'mcu' config: foo=1");
        log.setRolloverInfo("versions", "Git version: x");
        log.rotateForTest();
        log("line two");
    }
    const std::string content = readAll(path);
    EXPECT_NE(content.find("Git version: x"), std::string::npos);
    EXPECT_NE(content.find("MCU 'mcu' config: foo=1"), std::string::npos);
    EXPECT_NE(content.find("Log rollover at"), std::string::npos);
    EXPECT_NE(content.find("line two"), std::string::npos);
    // Old content rotated to .1.
    EXPECT_NE(readAll(path + ".1").find("line one"), std::string::npos);
}

TEST(KlippyFileLogger, EraseAndClearRolloverInfo) {
    TempDir dir;
    const std::string path = dir.file("klippy.log");
    KlippyFileLogger log(path, 2);
    log.setRolloverInfo("a", "info-a");
    log.setRolloverInfo("a", std::nullopt);
    log.setRolloverInfo("b", "info-b");
    log.clearRolloverInfo();
    log.rotateForTest();
    log("after");
    const std::string content = readAll(path);
    EXPECT_EQ(content.find("info-a"), std::string::npos);
    EXPECT_EQ(content.find("info-b"), std::string::npos);
    EXPECT_NE(content.find("Log rollover at"), std::string::npos);
}

TEST(KlippyFileLogger, BackupCountLimitsRotatedFiles) {
    TempDir dir;
    const std::string path = dir.file("klippy.log");
    {
        KlippyFileLogger log(path, 2);
        for (int i = 0; i < 5; ++i) {
            log("gen" + std::to_string(i));
            log.rotateForTest();
        }
    }
    // backupCount=2 -> .1 and .2 exist, .3 does not.
    EXPECT_TRUE(std::filesystem::exists(path + ".1"));
    EXPECT_TRUE(std::filesystem::exists(path + ".2"));
    EXPECT_FALSE(std::filesystem::exists(path + ".3"));
}

} // namespace tether::klipper::host
