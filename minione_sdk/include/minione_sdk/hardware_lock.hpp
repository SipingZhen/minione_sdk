#pragma once

#include <cerrno>
#include <cstdlib>
#include <fcntl.h>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <sys/file.h>
#include <unistd.h>

namespace minione
{

class HardwareLock
{
public:
    HardwareLock()
    {
        // Parent launcher scripts (e.g. recalibrate_zero.sh, joint_sine/run.sh) may already hold the flock.
        if (const char* held = std::getenv("MINIONE_LOCK_HELD"); held && std::string(held) == "1")
        {
            return;
        }
        const auto lock_path = resolve_lock_path();
        if (lock_path.has_parent_path())
        {
            std::error_code ec;
            std::filesystem::create_directories(lock_path.parent_path(), ec);
        }
        fd_ = ::open(lock_path.c_str(), O_CREAT | O_RDWR | O_CLOEXEC, 0666);
        if (fd_ < 0)
        {
            throw std::runtime_error("failed to open hardware lock file " + lock_path.string());
        }
        if (::flock(fd_, LOCK_EX | LOCK_NB) != 0)
        {
            const int err = errno;
            ::close(fd_);
            fd_ = -1;
            if (err == EWOULDBLOCK || err == EAGAIN)
            {
                throw std::runtime_error("hardware lock (" + lock_path.string() +
                                         ") is held by another Minione process; stop it before accessing CAN ports");
            }
            throw std::runtime_error("failed to lock hardware lock file " + lock_path.string());
        }
    }

    ~HardwareLock()
    {
        if (fd_ >= 0)
        {
            ::close(fd_);
            fd_ = -1;
        }
    }

    HardwareLock(const HardwareLock&) = delete;
    HardwareLock& operator=(const HardwareLock&) = delete;

private:
    static std::filesystem::path resolve_lock_path()
    {
        if (const char* override_path = std::getenv("MINIONE_HARDWARE_LOCK"); override_path && *override_path)
        {
            return std::filesystem::path(override_path);
        }
        std::error_code ec;
        const auto exe = std::filesystem::read_symlink("/proc/self/exe", ec);
        if (!ec)
        {
            // Prefer an explicit "deployment" directory first so colcon's build/deployment/build/...
            // and build/deployment/install/... both resolve to build/deployment/hardware.lock.
            for (auto dir = exe.parent_path(); !dir.empty() && dir != dir.root_path(); dir = dir.parent_path())
            {
                if (dir.filename() == "deployment")
                {
                    return dir / "hardware.lock";
                }
            }
            for (auto dir = exe.parent_path(); !dir.empty() && dir != dir.root_path(); dir = dir.parent_path())
            {
                if (dir.filename() == "build")
                {
                    return dir / "deployment" / "hardware.lock";
                }
            }
        }
        return std::filesystem::path("/tmp/minione_hardware.lock");
    }

    int fd_ = -1;
};

} // namespace minione
