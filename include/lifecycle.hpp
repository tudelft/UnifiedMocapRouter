// Copyright 2026 Delft University of Technology / The Paparazzi Team
//
// This program is free software: you can redistribute it and/or modify it
// under the terms of the GNU General Public License as published by the Free
// Software Foundation, either version 3 of the License, or (at your option)
// any later version.
//
// This program is distributed in the hope that it will be useful, but WITHOUT
// ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
// FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
// more details.
//
// You should have received a copy of the GNU General Public License along
// with this program. If not, see <https://www.gnu.org/licenses/>.

#ifndef H_LIFECYCLE
#define H_LIFECYCLE

#include <atomic>
#include <chrono>
#include <csignal>
#include <fcntl.h>
#include <functional>
#include <mutex>
#include <poll.h>
#include <stdexcept>
#include <string>
#include <termios.h>
#include <thread>
#include <unistd.h>

class RouterError : public std::runtime_error
{
public:
    using std::runtime_error::runtime_error;
};

namespace lifecycle {

namespace detail {

struct State
{
    std::atomic<bool> flag{false};
    std::atomic<int> sigint_count{0};
    std::atomic<int> pipe_read_fd{-1};
    std::atomic<int> pipe_write_fd{-1};
    std::atomic<int> extra_wake_write_fd{-1};
    std::atomic<bool> termios_valid{false};
    struct termios saved_termios = {};
    std::mutex hook_mutex;
    std::function<void()> on_shutdown_hook;

    static State &instance()
    {
        static State s;
        return s;
    }
};

inline void signal_handler(int sig)
{
    State &s = State::instance();
    s.flag.store(true, std::memory_order_relaxed);

    const int wfd = s.pipe_write_fd.load(std::memory_order_relaxed);
    if (wfd >= 0) {
        const char byte = 1;
        const ssize_t written = ::write(wfd, &byte, 1);
        (void)written;
    }

    const int extra_wfd = s.extra_wake_write_fd.load(std::memory_order_relaxed);
    if (extra_wfd >= 0) {
        const char byte = 1;
        const ssize_t written = ::write(extra_wfd, &byte, 1);
        (void)written;
    }

    // Emergency escape hatch on repeated Ctrl+C (e.g. if a third-party SDK call is wedged):
    // restore terminal settings using async-signal-safe tcsetattr() and exit with 130.
    if (sig == SIGINT) {
        const int count = s.sigint_count.fetch_add(1, std::memory_order_relaxed) + 1;
        if (count >= 2) {
            if (s.termios_valid.load(std::memory_order_acquire)) {
                ::tcsetattr(STDIN_FILENO, TCSANOW, &s.saved_termios);
            }
            static const char msg[] = "\nForce quitting on repeated Ctrl+C...\n";
            const ssize_t r = ::write(STDERR_FILENO, msg, sizeof(msg) - 1U);
            (void)r;
            ::_exit(130);
        }
    }
}

} // namespace detail

inline void install_signal_handlers()
{
    detail::State &s = detail::State::instance();
    s.flag.store(false, std::memory_order_relaxed);
    s.sigint_count.store(0, std::memory_order_relaxed);

    if (s.pipe_read_fd.load(std::memory_order_relaxed) < 0) {
        int fds[2]{-1, -1};
        if (::pipe(fds) == 0) {
            for (int fd : fds) {
                const int flags = ::fcntl(fd, F_GETFL, 0);
                if (flags >= 0) {
                    ::fcntl(fd, F_SETFL, flags | O_NONBLOCK);
                }
                const int fd_flags = ::fcntl(fd, F_GETFD, 0);
                if (fd_flags >= 0) {
                    ::fcntl(fd, F_SETFD, fd_flags | FD_CLOEXEC);
                }
            }
            s.pipe_read_fd.store(fds[0], std::memory_order_release);
            s.pipe_write_fd.store(fds[1], std::memory_order_release);
        }
    }

    struct sigaction sa = {};
    sa.sa_handler = detail::signal_handler;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0; // Do not set SA_RESTART so blocking syscalls wake cleanly
    sigaction(SIGINT, &sa, nullptr);
    sigaction(SIGTERM, &sa, nullptr);
    sigaction(SIGHUP, &sa, nullptr);

    struct sigaction ign = {};
    ign.sa_handler = SIG_IGN;
    sigemptyset(&ign.sa_mask);
    sigaction(SIGPIPE, &ign, nullptr);
}

inline bool shutdown_requested() noexcept
{
    return detail::State::instance().flag.load(std::memory_order_relaxed);
}

inline int wake_read_fd() noexcept
{
    return detail::State::instance().pipe_read_fd.load(std::memory_order_acquire);
}

inline void set_extra_wake_fd(int fd) noexcept
{
    detail::State::instance().extra_wake_write_fd.store(fd, std::memory_order_release);
}

inline void register_termios_restore(const struct termios &orig) noexcept
{
    detail::State &s = detail::State::instance();
    s.saved_termios = orig;
    s.termios_valid.store(true, std::memory_order_release);
}

inline void unregister_termios_restore() noexcept
{
    detail::State::instance().termios_valid.store(false, std::memory_order_release);
}

inline void set_shutdown_hook(std::function<void()> hook)
{
    detail::State &s = detail::State::instance();
    std::lock_guard<std::mutex> lock(s.hook_mutex);
    s.on_shutdown_hook = std::move(hook);
}

inline void request_shutdown() noexcept
{
    detail::State &s = detail::State::instance();
    s.flag.store(true, std::memory_order_relaxed);
    const int wfd = s.pipe_write_fd.load(std::memory_order_acquire);
    if (wfd >= 0) {
        const char byte = 1;
        const ssize_t written = ::write(wfd, &byte, 1);
        (void)written;
    }
    const int extra_wfd = s.extra_wake_write_fd.load(std::memory_order_acquire);
    if (extra_wfd >= 0) {
        const char byte = 1;
        const ssize_t written = ::write(extra_wfd, &byte, 1);
        (void)written;
    }
    std::function<void()> hook_copy;
    {
        std::lock_guard<std::mutex> lock(s.hook_mutex);
        hook_copy = s.on_shutdown_hook;
    }
    if (hook_copy) {
        hook_copy();
    }
}

inline void invoke_shutdown_hook_if_needed() noexcept
{
    if (!shutdown_requested()) {
        return;
    }
    detail::State &s = detail::State::instance();
    std::function<void()> hook_copy;
    {
        std::lock_guard<std::mutex> lock(s.hook_mutex);
        hook_copy = std::move(s.on_shutdown_hook);
    }
    if (hook_copy) {
        hook_copy();
    }
}

// Sleep for up to duration_us, waking immediately (< 100 us) if shutdown is requested.
inline void sleep_interruptible_us(uint64_t duration_us) noexcept
{
    if (duration_us == 0 || shutdown_requested()) {
        return;
    }
    const int rfd = wake_read_fd();
    if (rfd < 0 || duration_us < 1000ULL) {
        std::this_thread::sleep_for(std::chrono::microseconds(duration_us));
        return;
    }
    const int timeout_ms = static_cast<int>(std::min<uint64_t>(duration_us / 1000ULL, 60000ULL));
    struct pollfd pfd = {};
    pfd.fd = rfd;
    pfd.events = POLLIN;
    ::poll(&pfd, 1, timeout_ms);
}

inline void cleanup() noexcept
{
    detail::State &s = detail::State::instance();
    s.extra_wake_write_fd.store(-1, std::memory_order_release);
    s.termios_valid.store(false, std::memory_order_release);
    {
        std::lock_guard<std::mutex> lock(s.hook_mutex);
        s.on_shutdown_hook = nullptr;
    }
    const int rfd = s.pipe_read_fd.exchange(-1, std::memory_order_acq_rel);
    if (rfd >= 0) {
        ::close(rfd);
    }
    const int wfd = s.pipe_write_fd.exchange(-1, std::memory_order_acq_rel);
    if (wfd >= 0) {
        ::close(wfd);
    }
}

} // namespace lifecycle

#endif // H_LIFECYCLE
