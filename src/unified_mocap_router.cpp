// Copyright 2024 Anton Bredenbeck, Till Blaha (Delft University of Technology)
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

#include "unified_mocap_router.hpp"

#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <poll.h>
#include <string>
#include <termios.h>
#include <thread>
#include <unistd.h>

#include "lifecycle.hpp"
#include "version_info.hpp"
#include "mocap.hpp"
#include "agent.hpp"

namespace {

class ScopedTermios
{
public:
    ScopedTermios()
    {
        if (::isatty(STDIN_FILENO) != 1) {
            return;
        }
        if (::tcgetattr(STDIN_FILENO, &orig_) == 0) {
            lifecycle::register_termios_restore(orig_);
            struct termios raw = orig_;
            raw.c_lflag &= static_cast<tcflag_t>(~(ICANON | ECHO));
            raw.c_cc[VMIN] = 1;
            raw.c_cc[VTIME] = 0;
            if (::tcsetattr(STDIN_FILENO, TCSANOW, &raw) == 0) {
                active_ = true;
            } else {
                lifecycle::unregister_termios_restore();
            }
        }
    }

    ScopedTermios(const ScopedTermios &) = delete;
    ScopedTermios &operator=(const ScopedTermios &) = delete;

    ~ScopedTermios()
    {
        if (active_) {
            ::tcsetattr(STDIN_FILENO, TCSANOW, &orig_);
            lifecycle::unregister_termios_restore();
        }
    }

    bool is_tty() const noexcept { return active_; }

private:
    struct termios orig_ = {};
    bool active_{false};
};

} // namespace

UnifiedMocapRouter::UnifiedMocapRouter(Mocap *mocap, Agent *agent)
    : mocap{mocap},
      agent{agent},
      desc{"Allowed options"},
      vm{}
{
    if (!this->mocap || !this->agent) {
        throw RouterError("UnifiedMocapRouter constructed with null Mocap or Agent");
    }
    this->mocap->enroll_agent(this->agent);
}

UnifiedMocapRouter::~UnifiedMocapRouter()
{
    lifecycle::set_shutdown_hook(nullptr);
    if (this->keyThread.joinable()) {
        lifecycle::request_shutdown();
        this->keyThread.join();
    }
}

void UnifiedMocapRouter::keystroke_loop()
{
    ScopedTermios tty_guard;

    if (this->quiet) {
        std::cout << "\nListening to messages! Press q to quit" << std::endl;
    } else {
        std::cout << "\nListening to messages! Press q to quit, Press t to toggle message printing" << std::endl;
    }

    const int wake_fd = lifecycle::wake_read_fd();
    bool watch_stdin = tty_guard.is_tty();

    while (!lifecycle::shutdown_requested()) {
        struct pollfd fds[2] = {};
        nfds_t nfds = 0;

        int wake_idx = -1;
        int stdin_idx = -1;
        if (wake_fd >= 0) {
            wake_idx = static_cast<int>(nfds);
            fds[nfds].fd = wake_fd;
            fds[nfds].events = POLLIN;
            ++nfds;
        }
        if (watch_stdin) {
            stdin_idx = static_cast<int>(nfds);
            fds[nfds].fd = STDIN_FILENO;
            fds[nfds].events = POLLIN;
            ++nfds;
        }

        if (nfds == 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            continue;
        }

        const int ready = ::poll(fds, nfds, 250);
        if (lifecycle::shutdown_requested()) {
            break;
        }
        if (ready <= 0) {
            continue;
        }

        // Note: do NOT drain wake_fd here so any other threads polling wake_fd
        // (e.g. sleep_interruptible_us / MavlinkAgent) stay woken as well.
        if (wake_idx >= 0 && (fds[wake_idx].revents & (POLLIN | POLLHUP | POLLERR))) {
            break;
        }

        if (stdin_idx >= 0 && (fds[stdin_idx].revents & (POLLIN | POLLHUP | POLLERR))) {
            char ch = 0;
            const ssize_t n = ::read(STDIN_FILENO, &ch, 1);
            if (n <= 0) {
                watch_stdin = false; // EOF / closed stdin: never spin
                continue;
            }
            if (ch == 'q') {
                lifecycle::request_shutdown();
                break;
            }
            if (ch == 't' && !this->quiet) {
                this->agent->togglePrintMessages();
            }
        }
    }

    lifecycle::invoke_shutdown_hook_if_needed();
    std::cout << "Shutting down..." << std::endl;
}

int UnifiedMocapRouter::start(int argc, const char *argv[])
{
    this->add_base_po();
    this->mocap->add_extra_po(this->desc);
    this->agent->add_extra_po(this->desc);

    if (!this->parse_base_po(argc, argv)) {
        return 0; // --help printed
    }
    this->mocap->parse_extra_po(this->vm);
    this->agent->parse_extra_po(this->vm);

    Agent *agent_ptr = this->agent;
    lifecycle::set_shutdown_hook([agent_ptr]() { agent_ptr->request_stop(); });

    const int ret = this->mocap->connect();
    if (ret != 0) {
        throw RouterError("Error connecting to mocap server. exiting");
    }

    if (lifecycle::shutdown_requested()) {
        return 0;
    }

    this->agent->pre_start();
    if (lifecycle::shutdown_requested()) {
        return 0;
    }

    this->keyThread = std::thread(&UnifiedMocapRouter::keystroke_loop, this);
    this->agent->post_start();

    if (this->keyThread.joinable()) {
        this->keyThread.join();
    }
    lifecycle::set_shutdown_hook(nullptr);
    return 0;
}

void UnifiedMocapRouter::add_base_po()
{
    this->desc.add_options()
        ("help,h", "produce help message")
        ("version,v", "produce version information")
        ("publish_divisor,d", po::value<unsigned int>(), "Publish every <publish_divisor> sample of the incoming MoCap data")
        ("publish_frequency,f", po::value<float>(), "Publish at least at this frequency, if there are new samples.")
        ("filter_twist", po::value<float>(), "Enable low-pass filtering of both velocity and angular rates with the given cutoff frequency in Hz.")
        ("filter_vel", po::value<float>(), "Enable/override low-pass filter cutoff frequency for linear velocity in Hz (0 to disable).")
        ("filter_rate", po::value<float>(), "Enable/override low-pass filter cutoff frequency for angular rates in Hz (0 to disable).")
        ("filter_order", po::value<unsigned int>(), "Low-pass filter order [1, 2] (default 1; 2 uses an overshoot-free critically-damped cascade).")
        ("mocap_update_rate", po::value<float>(), "Optional mocap update rate in Hz (compatibility option; filtering adapts automatically using frame timestamps).")
        ("coordinate_system,c", po::value<std::string>(), "coordinate system convention to use [ned, enu]")
        ("coordinate_north,r", po::value<std::string>(), "where north should be relative to the observer. Either non-zero number describing right-hand rotation of north axis from the far side, or one of [right, far, left, near].")
        ("streaming_ids,s", po::value<std::vector<unsigned int>>()->multitoken(), "streaming ids to track")
        ("streaming_names", po::value<std::vector<std::string>>()->multitoken(), "streaming names to track. Alternative to -s")
        ("craft_noses,n", po::value<std::vector<std::string>>()->multitoken(), "direction of aircraft noses when creating the rigid body in the mocap software. space-separated list of [right, far, left, near]")
        ("quiet,q", "no message printing")
    ;
}

bool UnifiedMocapRouter::parse_base_po(int argc, char const *argv[])
{
    try {
        po::store(po::parse_command_line(argc, argv, this->desc), this->vm);
        po::notify(vm);
    } catch (const po::error &e) {
        std::cerr << "Error: " << e.what() << "\n\n" << this->desc << std::endl;
        throw RouterError("");
    }

    if (vm.count("version")) {
        std::cout << UMR_VERSION_STRING << std::endl;
        return false;
    }

    if (vm.count("help")) {
        std::cout << UMR_VERSION_STRING << "\n\n" << desc << std::endl;
        return false;
    }

    if (vm.count("quiet")) {
        this->quiet = true;
        std::cout << "### " << UMR_VERSION_STRING << ": " << this->mocap->name << " -> " << this->agent->name << " ###\n" << std::endl;
    } else {
        this->banner();
        this->mocap->banner();
        this->agent->banner();
        std::cout << "\n" << UMR_VERSION_STRING << "\n" << std::endl;
    }

    CoordinateSystem co = CoordinateSystem::NED;
    if (vm.count("coordinate_system")) {
        std::string co_name = vm["coordinate_system"].as<std::string>();
        po::to_lower(co_name);

        if (co_name == "ned") {
            co = CoordinateSystem::NED;
        } else if (co_name == "enu") {
            co = CoordinateSystem::ENU;
        } else {
            throw RouterError("Coordinate system " + co_name + " not defined. Exiting");
        }
        std::cout << "Coordinate system set to " << co << std::endl;
    } else {
        throw RouterError("Coordinate System not set, exiting");
    }

    this->agent->set_csys(co);

    constexpr float half_pi = 1.57079632679489661923f;
    constexpr float pi = 3.14159265358979323846f;
    float true_north_rad = 0.f;
    if (vm.count("coordinate_north")) {
        std::string co_north = vm["coordinate_north"].as<std::string>();
        po::to_lower(co_north);

        if (co_north == "right") {
            true_north_rad = -half_pi;
        } else if (co_north == "far") {
            true_north_rad = 0.f;
        } else if (co_north == "left") {
            true_north_rad = +half_pi;
        } else if (co_north == "near") {
            true_north_rad = +pi;
        } else {
            char *endptr = nullptr;
            errno = 0;
            const float deg = std::strtof(co_north.c_str(), &endptr);
            if (errno != 0 || endptr == co_north.c_str() || *endptr != '\0' || !std::isfinite(deg) || deg == 0.0f) {
                throw RouterError("Coordinate system argument " + co_north +
                                  " is neither [near, far, right, left], nor non-zero float (for 0.0 use far). Exiting");
            }
            true_north_rad = (pi / 180.f) * deg;
        }

        std::cout << "Coordinate system north set to " << co_north << std::endl;
    } else {
        throw RouterError("Coordinate System north not set, exiting");
    }

    this->agent->set_north(true_north_rad);

    if (vm.count("publish_frequency") + vm.count("publish_divisor") == 0) {
        throw RouterError("must pass at least one of --publish_frequency/-f or --publish_divisor/-d");
    }

    if (vm.count("publish_frequency")) {
        this->publish_frequency = vm["publish_frequency"].as<float>();
        if (!std::isfinite(this->publish_frequency) || this->publish_frequency <= 0.f) {
            throw RouterError("publish_frequency must be greater than 0");
        }
        std::cout << "If input data permets, publishing at "
                  << this->publish_frequency << " Hz" << std::endl;
    }

    if (vm.count("publish_divisor")) {
        this->publish_div = vm["publish_divisor"].as<unsigned int>();
        if (this->publish_div == 0) {
            throw RouterError("publish_divisor must be greater than 0");
        }
        std::cout << "Publishing every "
                  << this->publish_div << " th sample that will be received." << std::endl;
    }

    this->agent->set_publish_speed(this->publish_div, this->publish_frequency);

    if (vm.count("mocap_update_rate") > 0) {
        const float mocap_rate = vm["mocap_update_rate"].as<float>();
        if (!std::isfinite(mocap_rate) || mocap_rate <= 0.f) {
            throw RouterError("mocap_update_rate must be greater than 0 Hz");
        }
    }

    float filter_vel_hz = 0.f;
    float filter_rate_hz = 0.f;
    if (vm.count("filter_twist") > 0) {
        const float filter_twist_hz = vm["filter_twist"].as<float>();
        if (!std::isfinite(filter_twist_hz) || filter_twist_hz < 1e-3f) {
            throw RouterError("filter_twist cutoff frequency must be at least 0.001 Hz");
        }
        filter_vel_hz = filter_twist_hz;
        filter_rate_hz = filter_twist_hz;
    }

    if (vm.count("filter_vel") > 0) {
        const float val = vm["filter_vel"].as<float>();
        if (!std::isfinite(val) || val < 0.f || (val > 0.f && val < 1e-3f)) {
            throw RouterError("filter_vel must be 0 (disabled) or at least 0.001 Hz");
        }
        filter_vel_hz = val;
    }

    if (vm.count("filter_rate") > 0) {
        const float val = vm["filter_rate"].as<float>();
        if (!std::isfinite(val) || val < 0.f || (val > 0.f && val < 1e-3f)) {
            throw RouterError("filter_rate must be 0 (disabled) or at least 0.001 Hz");
        }
        filter_rate_hz = val;
    }

    unsigned int filter_order = 1U;
    if (vm.count("filter_order") > 0) {
        filter_order = vm["filter_order"].as<unsigned int>();
        if (filter_order != 1U && filter_order != 2U) {
            throw RouterError("filter_order must be 1 or 2");
        }
    }

    const bool filtering_enabled = (filter_vel_hz > 0.f) || (filter_rate_hz > 0.f);
    if (filtering_enabled) {
        std::cout << "Enabling dt-adaptive low-pass filtering (order " << filter_order
                  << "): velocity=" << filter_vel_hz << " Hz, angular_rate=" << filter_rate_hz
                  << " Hz" << std::endl;
    }

    if ((vm.count("streaming_ids") > 0) + (vm.count("streaming_names") > 0) != 1) {
        throw RouterError("Must supply either --streaming_ids/-s or --streaming_names. Exiting");
    }

    if (vm.count("streaming_ids")) {
        this->streaming_ids = vm["streaming_ids"].as<std::vector<unsigned int>>();
    }

    if (vm.count("streaming_names")) {
        this->streaming_names = vm["streaming_names"].as<std::vector<std::string>>();
    }

    if (vm.count("craft_noses")) {
        this->craft_nose_strings = vm["craft_noses"].as<std::vector<std::string>>();
        const size_t num_targets =
            vm.count("streaming_ids") ? this->streaming_ids.size() : this->streaming_names.size();
        if (this->craft_nose_strings.size() != num_targets) {
            throw RouterError("Streaming IDs or streaming names input must be the same length as craft_noses!");
        }

        this->mocap->reserve_rigid_bodies(num_targets);

        for (size_t i = 0; i < this->craft_nose_strings.size(); ++i) {
            std::string str = this->craft_nose_strings[i];
            po::to_lower(str);

            ArenaDirection dir = ArenaDirection::FAR;
            if (str == "right") {
                dir = ArenaDirection::RIGHT;
            } else if (str == "far") {
                dir = ArenaDirection::FAR;
            } else if (str == "left") {
                dir = ArenaDirection::LEFT;
            } else if (str == "near") {
                dir = ArenaDirection::NEAR;
            } else {
                throw RouterError("A/C Nose Direction " + str + " not defined. Exiting");
            }

            if (vm.count("streaming_ids") > 0) {
                std::cout << "Creating rigid body with streaming id " << this->streaming_ids[i]
                          << " and nose direction " << dir << std::endl;
                RigidBody rb(this->streaming_ids[i], dir);
                if (filtering_enabled) {
                    rb.setDerivativeFilterOrder(filter_order);
                    rb.enableDerivativeFiltering(filter_vel_hz, filter_rate_hz);
                }
                this->mocap->track_rigid_body(rb);
                this->agent->register_rigid_body(rb);
            } else {
                std::cout << "Creating rigid body with streaming name " << this->streaming_names[i]
                          << " and nose direction " << dir << std::endl;
                RigidBody rb(static_cast<unsigned int>(i), this->streaming_names[i], dir);
                if (filtering_enabled) {
                    rb.setDerivativeFilterOrder(filter_order);
                    rb.enableDerivativeFiltering(filter_vel_hz, filter_rate_hz);
                }
                this->mocap->track_rigid_body(rb);
                this->agent->register_rigid_body(rb);
            }
        }
    } else {
        throw RouterError("A/C nose direction not set, exiting");
    }

    return true;
}

void UnifiedMocapRouter::banner()
{
    // generator and font: https://patorjk.com/software/taag/#p=display&f=Small&t=Type%20Something%20
    std::cout << R"(
#####################################################################################
##  _   _      _  __ _        _ __  __                   ___          _            ##
## | | | |_ _ (_)/ _(_)___ __| |  \/  |___  __ __ _ _ __| _ \___ _  _| |_ ___ _ _  ##
## | |_| | ' \| |  _| / -_) _` | |\/| / _ \/ _/ _` | '_ \   / _ \ || |  _/ -_) '_| ##
##  \___/|_||_|_|_| |_\___\__,_|_|  |_\___/\__\__,_| .__/_|_\___/\_,_|\__\___|_|   ##
##                                                 |_|                             ##
#####################################################################################)";
}
