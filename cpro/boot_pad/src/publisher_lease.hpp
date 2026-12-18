#pragma once
#include <cerrno>
#include <cstdio>
#include <fcntl.h>
#include <string>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>

namespace cpro {

// Process-lifetime exclusive lease for the one LowCmd publisher.
//
// flock(2) is attached to the open file description, so a second process that
// opens the same path fails LOCK_EX|LOCK_NB while the first still holds the fd.
// The kernel releases the lock when the owner exits or closes the fd, including
// crashes, so a dead publisher cannot leave an immortal userspace flag behind.
//
// Contract for the real publisher (not enforced by this class alone):
//   * acquire() before authorizing any LowCmd writer/lease-dependent operation;
//   * keep the object alive until the writer thread has been joined and the
//     DDS publisher is closed; release only after that;
//   * never unlink the lock file while another process might open it; the file
//     is intentionally left in place and ownership is represented only by lock;
//   * this only fences cooperating local processes. The old vendor publisher
//     and robot-side control authority still have to be checked separately.
//
// No DDS, RPC, device access or signal handling happens here.
class PublisherLease {
public:
    PublisherLease() = default;
    PublisherLease(const PublisherLease&) = delete;
    PublisherLease& operator=(const PublisherLease&) = delete;

    ~PublisherLease() { release(); }

    bool acquire(const std::string& path) {
        if (fd_ >= 0) return true;
        const int fd = ::open(path.c_str(),
                              O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0600);
        if (fd < 0) return false;
        if (::flock(fd, LOCK_EX | LOCK_NB) != 0) {
            const int saved = errno;
            ::close(fd);
            errno = saved;
            return false;
        }
        char buf[64];
        const int n = std::snprintf(buf, sizeof(buf), "%ld\n",
                                    static_cast<long>(::getpid()));
        if (n <= 0 || ::ftruncate(fd, 0) != 0 ||
            ::pwrite(fd, buf, static_cast<size_t>(n), 0) != n) {
            const int saved = errno;
            ::close(fd);
            errno = saved;
            return false;
        }
        fd_ = fd;
        return true;
    }

    bool held() const { return fd_ >= 0; }

    void release() {
        if (fd_ >= 0) {
            const int fd = fd_;
            fd_ = -1;
            ::close(fd);
        }
    }

private:
    int fd_ = -1;
};

}  // namespace cpro
