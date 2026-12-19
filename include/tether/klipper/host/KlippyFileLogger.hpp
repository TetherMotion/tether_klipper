#pragma once

/**
 * @file KlippyFileLogger.hpp
 * @brief Production logfile with midnight rotation and rollover info —
 *        C++ port of upstream klippy/queuelogger.py.
 *
 * Lines are written verbatim (upstream uses the default logging
 * formatter, i.e. message-only). On the first write after local midnight
 * the file is rotated (klippy.log -> .1 .. .<backupCount>) and the
 * accumulated rollover info blocks — per-MCU config summaries registered
 * via setRolloverInfo — are emitted into the fresh file, matching
 * QueueListener.doRollover().
 */

#include <ctime>
#include <fstream>
#include <functional>
#include <map>
#include <optional>
#include <string>

namespace tether::klipper::host {

class KlippyFileLogger {
public:
    /**
     * @param path Logfile path (opened append, created if missing).
     * @param backupCount Rotated backups to keep (upstream backupCount=5).
     */
    explicit KlippyFileLogger(const std::string& path,
                              size_t backupCount = 5);
    ~KlippyFileLogger();

    KlippyFileLogger(const KlippyFileLogger&) = delete;
    KlippyFileLogger& operator=(const KlippyFileLogger&) = delete;

    /// Log-sink compatible: appends one line (rotation checked per call).
    void operator()(const std::string& msg);

    /// True while the underlying file is open for writing.
    bool isOpen() const { return out_.is_open(); }

    /// Test seam: force the midnight-rotation path regardless of time.
    void rotateForTest() { doRollover(); }

    /// Upstream QueueListener.set_rollover_info: info==nullopt erases.
    void setRolloverInfo(const std::string& name,
                         const std::optional<std::string>& info);
    /// Upstream QueueListener.clear_rollover_info (per restart attempt).
    void clearRolloverInfo();

private:
    void maybeRotate();
    void doRollover();
    /// Next local-midnight boundary as time_t (0 = compute on demand).
    std::time_t nextRotationBoundary() const;

    std::string path_;
    size_t backupCount_;
    std::ofstream out_;
    /// Sorted container — upstream iterates sorted(rollover_info).
    std::map<std::string, std::string> rolloverInfo_;
    std::time_t rotateAfter_ = 0;
};

} // namespace tether::klipper::host
