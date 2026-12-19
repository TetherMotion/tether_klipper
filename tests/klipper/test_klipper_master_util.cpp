// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_master_util.cpp
 * @brief Tests for host util helpers ported from upstream klippy/util.py:
 * createPty (PTY pair + /tmp symlink, nonblocking master, echo off) and
 * the /proc info readers used for start_args metadata.
 */

#include <gtest/gtest.h>

#include "tether/klipper/host/Util.hpp"

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <string>

namespace tether::klipper::host {
namespace {

class TempDir {
public:
    TempDir()
    {
        path_ = std::filesystem::temp_directory_path() /
                ("tk_util_test_" + std::to_string(::getpid()) + "_" +
                 std::to_string(counter_++));
        std::filesystem::create_directories(path_);
    }
    ~TempDir()
    {
        std::error_code ec;
        std::filesystem::remove_all(path_, ec);
    }
    std::string ptyPath() const { return (path_ / "printer").string(); }
    static int counter_;
    std::filesystem::path path_;
};
int TempDir::counter_ = 0;

} // namespace

TEST(HostUtil, CreatePtyExposesSlaveSymlink) {
    TempDir dir;
    const std::string link = dir.ptyPath();

    int master = -1;
    ASSERT_NO_THROW(master = createPty(link));
    ASSERT_GE(master, 0);

    // Slave side reachable through the symlink.
    EXPECT_TRUE(std::filesystem::is_symlink(link));
    int slave = ::open(link.c_str(), O_RDWR | O_NOCTTY);
    ASSERT_GE(slave, 0);
    ::close(slave);

    // Master must be non-blocking (upstream set_nonblock).
    int flags = ::fcntl(master, F_GETFL, 0);
    ASSERT_GE(flags, 0);
    EXPECT_TRUE(flags & O_NONBLOCK);

    // Echo must be disabled on the master (upstream termios tweak).
    struct termios attrs;
    ASSERT_EQ(::tcgetattr(master, &attrs), 0);
    EXPECT_EQ(attrs.c_lflag & ECHO, 0);

    // Data written to the slave is readable on the master.
    int writer = ::open(link.c_str(), O_WRONLY | O_NOCTTY);
    ASSERT_GE(writer, 0);
    // Canonical-mode pty: input is line-buffered, so terminate with \n.
    ASSERT_EQ(::write(writer, "hi\n", 3), 3);
    ::close(writer);
    char buf[8] = {};
    // Poll briefly — pty delivery is async.
    for (int i = 0; i < 100; ++i) {
        ssize_t n = ::read(master, buf, sizeof(buf));
        if (n > 0) {
            // ONLCR output processing maps \n -> \r\n (upstream leaves the
            // default termios otherwise untouched).
            EXPECT_EQ(std::string(buf, static_cast<size_t>(n)), "hi\r\n");
            break;
        }
        ::usleep(1000);
        if (i == 99)
            FAIL() << "no pty data received";
    }
    ::close(master);
}

TEST(HostUtil, CreatePtyReplacesStaleLink) {
    TempDir dir;
    const std::string link = dir.ptyPath();

    // Pre-existing regular file at the link path must be replaced.
    {
        std::ofstream f(link);
        f << "stale";
    }
    int master = createPty(link);
    ASSERT_GE(master, 0);
    EXPECT_TRUE(std::filesystem::is_symlink(link));
    ::close(master);
}

TEST(HostUtil, CreatePtyBadDirThrows) {
    EXPECT_THROW(createPty("/nonexistent-dir-xyz/printer"),
                 std::runtime_error);
}

TEST(HostUtil, InfoReadersReturnNonEmpty) {
    // On any Linux host these return at least "?" — never throw.
    EXPECT_FALSE(getCpuInfo().empty());
    EXPECT_FALSE(getDeviceInfo().empty());
    EXPECT_FALSE(getLinuxVersion().empty());
}

TEST(HostUtil, CpuInfoCountsProcessors) {
    // /proc/cpuinfo always has >= 1 "processor" entry on Linux.
    const std::string info = getCpuInfo();
    EXPECT_NE(info.find("core"), std::string::npos);
}

} // namespace tether::klipper::host
