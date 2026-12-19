/**
 * @file test_klipper_master_serial_control.cpp
 * @brief R5b — upstream serialhdl reset sequences over a real pty.
 *
 * openpty() gives a real termios-capable UART pair: the slave path is fed
 * to SerialLineControl (which opens its own transient handle, like
 * upstream's fresh pyserial.Serial), and the master observes the wire
 * bytes. DTR/RTS toggles are not observable on a pty, but the baud dance
 * and the stk500v2 escape sequence are.
 */

#include <gtest/gtest.h>

#include "tether/klipper/host/SerialLineControl.hpp"
#include "tether/klipper/host/HubPowerControl.hpp"
#include "tether/klipper/transport/PipeTransport.hpp"

#include <fcntl.h>
#include <pty.h>
#include <string>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>
#include <vector>

#if defined(__linux__)
// Kernel UAPI termios2 layout — same definition as SerialLineControl.cpp.
// The legacy TCGETS termios has no ispeed/ospeed fields and glibc < 2.42
// cannot express BOTHER rates through cfgetospeed(), so the authoritative
// readback for a custom baud is the TCGETS2 ioctl.
struct termios2 {
    tcflag_t c_iflag;
    tcflag_t c_oflag;
    tcflag_t c_cflag;
    tcflag_t c_lflag;
    cc_t c_line;
    cc_t c_cc[19];
    speed_t c_ispeed;
    speed_t c_ospeed;
};
#endif

namespace tether::klipper::host {
namespace {

struct PtyPair {
    int master = -1;
    int slave = -1;
    std::string slavePath;

    bool open()
    {
        char name[256] {};
        struct termios tio {};
        if (::openpty(&master, &slave, name, &tio, nullptr) != 0)
            return false;
        // Master must not block in readMaster().
        ::fcntl(master, F_SETFL, ::fcntl(master, F_GETFL) | O_NONBLOCK);
        slavePath = name;
        return true;
    }
    ~PtyPair()
    {
        if (master >= 0) ::close(master);
        if (slave >= 0) ::close(slave);
    }
    std::string readMaster()
    {
        std::string out;
        char buf[512];
        for (;;) {
            ssize_t n = ::read(master, buf, sizeof(buf));
            if (n <= 0)
                break;
            out.append(buf, static_cast<size_t>(n));
        }
        return out;
    }
};

} // namespace

TEST(SerialLineControl, Stk500v2LeaveWritesEscapeSequence)
{
    PtyPair pty;
    ASSERT_TRUE(pty.open());

    // origBaud 250000 exercises the BOTHER path; pty accepts any baud.
    EXPECT_TRUE(SerialLineControl::stk500v2Leave(pty.slavePath, 250000));

    // The escape sequence is written ~150ms into the run; give the pty a
    // moment then drain.
    usleep(300000);
    std::string wire = pty.readMaster();
    const std::string escape = "\x1b\x01\x00\x01\x0e\x11\x04";
    EXPECT_NE(wire.find(escape), std::string::npos)
        << "expected stk500v2 escape on wire, got " << std::hex
        << [&] { std::string h; for (unsigned char c : wire) { char b[4]; snprintf(b,4,"%02x",c); h+=b; } return h; }();

    // Baud restored to origBaud on the pty's termios (persists after the
    // transient handle closes). The legacy TCGETS termios carries no
    // ispeed/ospeed fields and glibc < 2.42 cfgetospeed() cannot express
    // BOTHER rates, so read back through TCGETS2 — the same ABI the
    // implementation uses.
#if defined(__linux__) && defined(TCGETS2)
    {
        struct termios2 t2 {};
        ASSERT_EQ(::ioctl(pty.slave, TCGETS2, &t2), 0);
        EXPECT_EQ(t2.c_ospeed, static_cast<speed_t>(250000));
        EXPECT_EQ(t2.c_ispeed, static_cast<speed_t>(250000));
    }
#else
    struct termios tio {};
    ASSERT_EQ(::tcgetattr(pty.slave, &tio), 0);
    EXPECT_EQ(cfgetospeed(&tio), static_cast<speed_t>(250000));
#endif
}

TEST(SerialLineControl, ArduinoResetCompletesOnUart)
{
    PtyPair pty;
    ASSERT_TRUE(pty.open());
    EXPECT_TRUE(SerialLineControl::arduinoReset(pty.slavePath));
    // ~300ms of DTR-toggle pauses; drain anything echoed.
    usleep(400000);
    (void)pty.readMaster();
}

TEST(SerialLineControl, CheetahResetCompletesOnUart)
{
    PtyPair pty;
    ASSERT_TRUE(pty.open());
    EXPECT_TRUE(SerialLineControl::cheetahReset(pty.slavePath));
    usleep(800000);
    (void)pty.readMaster();
}

TEST(SerialLineControl, BadPathReturnsFalse)
{
    EXPECT_FALSE(SerialLineControl::stk500v2Leave("/nonexistent/ttyXYZ", 0));
    EXPECT_FALSE(SerialLineControl::arduinoReset("/nonexistent/ttyXYZ"));
    EXPECT_FALSE(SerialLineControl::cheetahReset("/nonexistent/ttyXYZ"));
}

TEST(PipeTransport, DeassertRtsOpenOnUart)
{
    PtyPair pty;
    ASSERT_TRUE(pty.open());

    // ptys do not implement TIOCMGET/TIOCMSET (ENOTTY), so the RTS state
    // itself is unobservable here — this exercises the deassertRts code
    // path and verifies the ioctl failure is tolerated. Real UART
    // verification is part of the R16 hardware campaign.
    transport::PipeTransportConfig cfg;
    cfg.devicePath = pty.slavePath;
    cfg.baudRate = 115200;
    cfg.deassertRts = true;
    transport::PipeTransport t(cfg);
    ASSERT_TRUE(t.open());
    EXPECT_TRUE(t.isOpen());
    EXPECT_GE(t.nativeReadFd(), 0);
    t.close();
    EXPECT_FALSE(t.isOpen());
}

TEST(HubPowerControl, NoHubReturnsFalse)
{
    // CI/dev machines without a power-switching USB hub: must not crash.
    // (On a machine with one this could return true — both are valid.)
    (void)setUsbHubPortPower(false);
}

} // namespace tether::klipper::host
