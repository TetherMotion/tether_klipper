/**
 * @file SerialLineControl.cpp
 * @brief See SerialLineControl.hpp — port of klippy/serialhdl.py sequences.
 */

#include "tether/klipper/host/SerialLineControl.hpp"

#include <cerrno>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <string>
#include <string_view>
#include <thread>
#include <unistd.h>

#if defined(__linux__) || defined(__APPLE__)
#include <sys/ioctl.h>
#include <termios.h>
#define TETHER_HAVE_POSIX_TERMIOS 1
#endif

#if defined(__linux__)
// Kernel UAPI termios2 layout (stable ABI, asm-generic/termbits.h). The
// legacy TCSETS termios has no c_ispeed/c_ospeed fields, so arbitrary baud
// rates can only round-trip through the TCGETS2/TCSETS2 ioctls — this is
// what pyserial and glibc >= 2.42 use internally for BOTHER rates. Defined
// locally because <asm/termbits.h> conflicts with glibc's struct termios.
// The tag name matches the kernel's so the TCGETS2/TCSETS2 ioctl macros
// (which take sizeof(struct termios2)) resolve to the same 44-byte ABI.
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

#ifndef BOTHER
// BOTHER selects c_ispeed/c_ospeed for non-standard baud rates. It is a
// Linux kernel extension defined only in <asm-generic/termbits.h>, which
// glibc's <termios.h> does not pull in — without this fallback the custom
// baud path silently could not be expressed. On Linux BOTHER == CBAUDEX.
#ifndef CBAUDEX
#define CBAUDEX 000000010000
#endif
#define BOTHER CBAUDEX
#endif
#endif

namespace tether::klipper::host {
namespace {

void pauseMs(unsigned ms)
{
    std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}

#ifdef TETHER_HAVE_POSIX_TERMIOS

int openUart(const std::string& port, uint32_t baud)
{
    int fd = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0)
        return -1;
    // pyserial exclusive=True
    ::ioctl(fd, TIOCEXCL, 0);

    struct termios t {};
    if (::tcgetattr(fd, &t) < 0) {
        ::close(fd);
        return -1;
    }
    ::cfmakeraw(&t);
    t.c_cflag |= (CLOCAL | CREAD);
    t.c_cc[VMIN] = 0;
    t.c_cc[VTIME] = 0;
    ::cfsetispeed(&t, static_cast<speed_t>(baud));
    ::cfsetospeed(&t, static_cast<speed_t>(baud));
    if (::tcsetattr(fd, TCSANOW, &t) < 0) {
        ::close(fd);
        return -1;
    }
    // pyserial asserts DTR+RTS on open by default.
    int status = 0;
    if (::ioctl(fd, TIOCMGET, &status) == 0) {
        status |= (TIOCM_DTR | TIOCM_RTS);
        ::ioctl(fd, TIOCMSET, &status);
    }
    return fd;
}

// cfsetispeed/cfsetospeed only know the standard B* rates; arbitrary baud
// (e.g. 250000) needs BOTHER + c_ispeed/c_ospeed. On Linux those fields
// only exist in the termios2 ABI — the legacy TCSETS termios cannot carry
// them, which is why glibc did not gain BOTHER support until 2.42.
bool setBaud(int fd, uint32_t baud)
{
#if defined(__linux__) && defined(TCSETS2)
    struct termios2 t2 {};
    if (::ioctl(fd, TCGETS2, &t2) == 0) {
        // Standard rates keep their B* constant in c_cflag (learned via a
        // scratch glibc termios); unknown rates get BOTHER.
        tcflag_t baudBits = BOTHER;
        struct termios gt {};
        if (::tcgetattr(fd, &gt) == 0 &&
            ::cfsetispeed(&gt, static_cast<speed_t>(baud)) == 0 &&
            ::cfsetospeed(&gt, static_cast<speed_t>(baud)) == 0) {
            baudBits = gt.c_cflag & static_cast<tcflag_t>(CBAUD);
        }
        t2.c_ispeed = baud;
        t2.c_ospeed = baud;
        t2.c_cflag =
            (t2.c_cflag & ~static_cast<tcflag_t>(CBAUD)) | baudBits;
        if (::ioctl(fd, TCSETS2, &t2) == 0)
            return true;
        // Old kernels without termios2 fall through to the legacy path.
    }
#endif
    struct termios t {};
    if (::tcgetattr(fd, &t) < 0)
        return false;
    ::cfsetispeed(&t, static_cast<speed_t>(baud));
    ::cfsetospeed(&t, static_cast<speed_t>(baud));
#ifdef BOTHER
    t.c_cflag = (t.c_cflag & ~static_cast<tcflag_t>(CBAUD)) | BOTHER;
    t.c_ispeed = t.c_ospeed = baud;
#endif
    return ::tcsetattr(fd, TCSANOW, &t) == 0;
}

void setDtr(int fd, bool asserted)
{
    int status = 0;
    if (::ioctl(fd, TIOCMGET, &status) != 0)
        return;
    if (asserted)
        status |= TIOCM_DTR;
    else
        status &= ~TIOCM_DTR;
    ::ioctl(fd, TIOCMSET, &status);
}

void setRts(int fd, bool asserted)
{
    int status = 0;
    if (::ioctl(fd, TIOCMGET, &status) != 0)
        return;
    if (asserted)
        status |= TIOCM_RTS;
    else
        status &= ~TIOCM_RTS;
    ::ioctl(fd, TIOCMSET, &status);
}

void clearHupcl(int fd)
{
    struct termios t {};
    if (::tcgetattr(fd, &t) < 0)
        return;
    t.c_cflag &= ~static_cast<tcflag_t>(HUPCL);
    ::tcsetattr(fd, TCSANOW, &t);
}

// Non-blocking single read (pyserial timeout=0): whatever is available.
std::string readAvail(int fd, size_t maxLen)
{
    std::string buf(maxLen, '\0');
    ssize_t n = ::read(fd, buf.data(), maxLen);
    if (n <= 0)
        return {};
    buf.resize(static_cast<size_t>(n));
    return buf;
}

void writeAll(int fd, std::string_view data)
{
    size_t off = 0;
    while (off < data.size()) {
        ssize_t n = ::write(fd, data.data() + off, data.size() - off);
        if (n <= 0)
            return;
        off += static_cast<size_t>(n);
    }
}

#else // !TETHER_HAVE_POSIX_TERMIOS

// Non-POSIX fallback: sequences are no-ops (matching transports without a
// real UART simply cannot perform them).
int openUart(const std::string&, uint32_t) { return -1; }
bool setBaud(int, uint32_t) { return false; }
void setDtr(int, bool) {}
void setRts(int, bool) {}
void clearHupcl(int) {}
std::string readAvail(int, size_t) { return {}; }
void writeAll(int, std::string_view) {}

#endif

} // namespace

bool SerialLineControl::stk500v2Leave(const std::string& port, uint32_t origBaud)
{
#ifdef TETHER_HAVE_POSIX_TERMIOS
    // Upstream opens the session handle at the configured baud, then
    // stk500v2_leave switches it to 2400/115200 and restores. Our transient
    // handle goes straight to 2400; the transport keeps its own baud.
    int fd = openUart(port, 2400);
    if (fd < 0)
        return false;
    clearHupcl(fd);
    (void)readAvail(fd, 1);
    setBaud(fd, 115200);
    pauseMs(100);
    (void)readAvail(fd, 4096);
    writeAll(fd, "\x1b\x01\x00\x01\x0e\x11\x04");
    pauseMs(50);
    (void)readAvail(fd, 4096);
    if (origBaud != 0)
        setBaud(fd, origBaud);
    ::close(fd);
    return true;
#else
    (void)port;
    (void)origBaud;
    return false;
#endif
}

bool SerialLineControl::arduinoReset(const std::string& port)
{
#ifdef TETHER_HAVE_POSIX_TERMIOS
    int fd = openUart(port, 2400);
    if (fd < 0)
        return false;
    (void)readAvail(fd, 1);
    pauseMs(100);
    setDtr(fd, true);
    pauseMs(100);
    setDtr(fd, false);
    pauseMs(100);
    ::close(fd);
    return true;
#else
    (void)port;
    return false;
#endif
}

bool SerialLineControl::cheetahReset(const std::string& port)
{
#ifdef TETHER_HAVE_POSIX_TERMIOS
    int fd = openUart(port, 2400);
    if (fd < 0)
        return false;
    (void)readAvail(fd, 1);
    pauseMs(100);
    setDtr(fd, true);
    pauseMs(100);
    setDtr(fd, false);
    pauseMs(100);
    setRts(fd, false);
    pauseMs(100);
    setDtr(fd, true);
    pauseMs(100);
    setDtr(fd, false);
    pauseMs(100);
    ::close(fd);
    return true;
#else
    (void)port;
    return false;
#endif
}

} // namespace tether::klipper::host
