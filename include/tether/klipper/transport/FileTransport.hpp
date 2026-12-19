#pragma once

/**
 * @file FileTransport.hpp
 * @brief Write-only file transport for klippy debugoutput mode.
 *
 * Upstream serialhdl.connect_file() points the serialqueue at a debug
 * output file: every outgoing protocol block is appended to the file and
 * nothing is ever read back. This transport mirrors that — open()
 * truncates the file, write() appends, reads always report empty.
 */

#include "tether/klipper/transport/IByteStreamTransport.hpp"

#include <atomic>
#include <string>

namespace tether::klipper::transport {

class FileTransport : public IByteStreamTransport {
public:
    explicit FileTransport(std::string path) : path_(std::move(path)) {}
    ~FileTransport() override;

    bool open() override;
    bool isOpen() const override { return open_; }
    void close() override;

    size_t write(std::span<const uint8_t> data) override;
    size_t available() const override { return 0; }
    size_t read(uint8_t* out, size_t maxLen,
                bool canBlock = false) override;

private:
    std::string path_;
    int fd_ = -1;
    std::atomic<bool> open_{false};
};

} // namespace tether::klipper::transport
