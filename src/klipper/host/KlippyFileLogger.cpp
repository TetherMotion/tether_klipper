#include "tether/klipper/host/KlippyFileLogger.hpp"

#include <cstdio>
#include <filesystem>

namespace tether::klipper::host {

KlippyFileLogger::KlippyFileLogger(const std::string& path,
                                   size_t backupCount)
    : path_(path), backupCount_(backupCount)
{
    out_.open(path_, std::ios::out | std::ios::app);
    rotateAfter_ = nextRotationBoundary();
}

KlippyFileLogger::~KlippyFileLogger() = default;

void KlippyFileLogger::operator()(const std::string& msg)
{
    if (!out_)
        return;
    maybeRotate();
    out_ << msg << '\n';
    out_.flush();
}

void KlippyFileLogger::setRolloverInfo(
    const std::string& name, const std::optional<std::string>& info)
{
    if (info)
        rolloverInfo_[name] = *info;
    else
        rolloverInfo_.erase(name);
}

void KlippyFileLogger::clearRolloverInfo() { rolloverInfo_.clear(); }

std::time_t KlippyFileLogger::nextRotationBoundary() const
{
    // Next local midnight (upstream TimedRotatingFileHandler when='midnight').
    std::time_t now = std::time(nullptr);
    std::tm tm{};
    localtime_r(&now, &tm);
    tm.tm_hour = 0;
    tm.tm_min = 0;
    tm.tm_sec = 0;
    std::time_t midnight = std::mktime(&tm);
    return midnight <= now ? midnight + 24 * 60 * 60 : midnight;
}

void KlippyFileLogger::maybeRotate()
{
    if (rotateAfter_ == 0 || std::time(nullptr) < rotateAfter_)
        return;
    doRollover();
    rotateAfter_ = nextRotationBoundary();
}

void KlippyFileLogger::doRollover()
{
    out_.close();

    // Rotate base -> .1, .1 -> .2, ... keeping backupCount_ files.
    std::error_code ec;
    for (size_t i = backupCount_; i >= 1; --i) {
        if (i == backupCount_) {
            // Overflow slot: drop the oldest backup.
            std::filesystem::remove(path_ + "." +
                                        std::to_string(backupCount_),
                                    ec);
        } else {
            const std::string src = path_ + "." + std::to_string(i);
            const std::string dst =
                path_ + "." + std::to_string(i + 1);
            if (std::filesystem::exists(src, ec))
                std::filesystem::rename(src, dst, ec);
        }
        if (i == 1)
            std::filesystem::rename(path_, path_ + ".1", ec);
    }

    out_.open(path_, std::ios::out | std::ios::trunc);
    if (!out_)
        return;

    // Upstream doRollover: sorted rollover_info blocks, then the marker.
    for (const auto& [name, info] : rolloverInfo_)
        (void)name, out_ << info << '\n';
    std::time_t now = std::time(nullptr);
    char stamp[64];
    std::strftime(stamp, sizeof(stamp), "%c", std::localtime(&now));
    char marker[160];
    std::snprintf(marker, sizeof(marker),
                  "=============== Log rollover at %s ===============",
                  stamp);
    out_ << marker << '\n';
    out_.flush();
}

} // namespace tether::klipper::host
