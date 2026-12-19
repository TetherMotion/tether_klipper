#include "tether/klipper/host/Util.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <termios.h>
#include <unistd.h>
#include <pty.h>
#include <sys/stat.h>

namespace tether::klipper::host {
namespace {

std::string readFile(const char* path, size_t maxSize)
{
    std::ifstream f(path, std::ios::binary);
    if (!f)
        return {};
    std::string data(maxSize, '\0');
    f.read(data.data(), static_cast<std::streamsize>(maxSize));
    data.resize(static_cast<size_t>(f.gcount()));
    return data;
}

[[noreturn]] void throwErrno(const char* what)
{
    throw std::runtime_error(std::string(what) + ": " + std::strerror(errno));
}

} // namespace

int createPty(const std::string& ptyname)
{
    int masterFd = -1;
    int slaveFd = -1;
    if (::openpty(&masterFd, &slaveFd, nullptr, nullptr, nullptr) < 0)
        throwErrno("openpty");

    // Upstream: os.unlink(ptyname) ignoring errors, then symlink the slave
    // tty onto the requested name.
    ::unlink(ptyname.c_str());

    char slaveName[256];
    if (::ttyname_r(slaveFd, slaveName, sizeof(slaveName)) != 0) {
        ::close(masterFd);
        ::close(slaveFd);
        throwErrno("ttyname");
    }
    if (::chmod(slaveName, 0660) != 0) {
        ::close(masterFd);
        ::close(slaveFd);
        throwErrno("chmod");
    }
    if (::symlink(slaveName, ptyname.c_str()) != 0) {
        ::close(masterFd);
        ::close(slaveFd);
        throwErrno("symlink");
    }

    // Upstream set_nonblock(mfd).
    int flags = ::fcntl(masterFd, F_GETFL, 0);
    if (flags < 0 || ::fcntl(masterFd, F_SETFL, flags | O_NONBLOCK) < 0) {
        ::close(masterFd);
        ::close(slaveFd);
        throwErrno("fcntl(O_NONBLOCK)");
    }

    // Upstream: clear ECHO on the master side.
    struct termios attrs;
    if (::tcgetattr(masterFd, &attrs) == 0) {
        attrs.c_lflag &= ~ECHO;
        ::tcsetattr(masterFd, TCSADRAIN, &attrs);
    }

    // slaveFd intentionally stays open — see header doc.
    return masterFd;
}

std::string getCpuInfo()
{
    std::string data = readFile("/proc/cpuinfo", 1024 * 1024);
    if (data.empty())
        return "?";

    // Count "processor" keys and grab "model name" (upstream logic).
    int coreCount = 0;
    std::string modelName = "?";
    std::istringstream in(data);
    std::string line;
    while (std::getline(in, line)) {
        auto colon = line.find(':');
        if (colon == std::string::npos)
            continue;
        auto key = line.substr(0, colon);
        auto val = line.substr(colon + 1);
        auto trim = [](std::string& s) {
            auto first = s.find_first_not_of(" \t\r\n");
            auto last = s.find_last_not_of(" \t\r\n");
            s = (first == std::string::npos) ? "" : s.substr(first, last - first + 1);
        };
        trim(key);
        trim(val);
        if (key == "processor")
            ++coreCount;
        else if (key == "model name" && modelName == "?")
            modelName = val;
    }
    return std::to_string(coreCount) + " core " + modelName;
}

std::string getDeviceInfo()
{
    std::string data = readFile("/proc/device-tree/model", 256);
    if (data.empty())
        data = readFile("/sys/class/dmi/id/product_name", 256);
    if (data.empty())
        return "?";
    // rstrip(' \0') + strip()
    while (!data.empty() && (data.back() == ' ' || data.back() == '\0' ||
                             data.back() == '\n' || data.back() == '\r' ||
                             data.back() == '\t'))
        data.pop_back();
    auto first = data.find_first_not_of(" \t\r\n");
    if (first == std::string::npos)
        return "?";
    auto last = data.find_last_not_of(" \t\r\n");
    return data.substr(first, last - first + 1);
}

std::string getLinuxVersion()
{
    std::string data = readFile("/proc/version", 4096);
    if (data.empty())
        return "?";
    // strip() — drop trailing whitespace.
    auto last = data.find_last_not_of(" \t\r\n");
    if (last == std::string::npos)
        return "?";
    auto first = data.find_first_not_of(" \t\r\n");
    return data.substr(first, last - first + 1);
}

std::string executablePath()
{
    char buf[4096];
    ssize_t n = ::readlink("/proc/self/exe", buf, sizeof(buf) - 1);
    if (n <= 0)
        return {};
    buf[n] = '\0';
    return std::string(buf, static_cast<size_t>(n));
}

} // namespace tether::klipper::host
