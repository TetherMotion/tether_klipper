#include "tether/klipper/transport/FileTransport.hpp"

#include <fcntl.h>
#include <unistd.h>

namespace tether::klipper::transport {

FileTransport::~FileTransport() { close(); }

bool FileTransport::open()
{
    if (open_)
        return true;
    fd_ = ::open(path_.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0666);
    if (fd_ < 0)
        return false;
    open_ = true;
    return true;
}

void FileTransport::close()
{
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
    open_ = false;
}

size_t FileTransport::write(std::span<const uint8_t> data)
{
    if (!open_ || fd_ < 0 || data.empty())
        return 0;
    ssize_t n = ::write(fd_, data.data(), data.size());
    return n > 0 ? static_cast<size_t>(n) : 0;
}

size_t FileTransport::read(uint8_t* out, size_t maxLen, bool canBlock)
{
    (void)out;
    (void)maxLen;
    (void)canBlock;
    return 0;
}

} // namespace tether::klipper::transport
