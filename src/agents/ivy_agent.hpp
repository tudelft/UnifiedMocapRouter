// Copyright 2024 Till Blaha (Delft University of Technology)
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

#ifndef IVY_AGENT_HPP
#define IVY_AGENT_HPP

#include "agent.hpp"

#include <Ivy/ivy.h>
#include <Ivy/ivychannel.h>
#include <Ivy/ivyloop.h>
#include <atomic>
#include <cinttypes>
#include <fcntl.h>
#include <iostream>
#include <mutex>
#include <unistd.h>

class IvyAgent : public Agent
{
public:
    IvyAgent()
    {
        this->name = "ivy";
    }

    ~IvyAgent() override
    {
        lifecycle::set_extra_wake_fd(-1);
        std::lock_guard<std::mutex> lock(this->_ivy_mutex);
        if (this->_ivy_active.exchange(false, std::memory_order_acq_rel)) {
            IvyStop();
        }
        for (int &fd : this->_wake_fds) {
            if (fd >= 0) {
                ::close(fd);
                fd = -1;
            }
        }
    }

    void banner() override
    {
        std::cout << R"(
##  ___           ##
## |_ _|_ ___  _  ##
##  | |\ V / || | ##
## |___|\_/ \_, | ##
##          |__/  ##
####################)" << std::endl;
    }

    void add_extra_po(po::options_description &desc) override
    {
        desc.add_options()
            ("ac_id,ac", po::value<std::vector<unsigned int>>()->multitoken(), "Aircraft Id(s) to forward IVY messages to.")
            ("broadcast_address,b", po::value<std::string>(), "Ivy broadcast ip address.")
        ;
    }

    void parse_extra_po(const po::variables_map &vm) override
    {
        if (vm.count("ac_id")) {
            this->_ac_id = vm["ac_id"].as<std::vector<unsigned int>>();
            if (this->_ac_id.size() != this->streaming_ids.size()) {
                throw RouterError("Number of ac_ids and streaming_ids passed must be equal");
            }
            std::cout << "AC IDs set to";
            for (unsigned int id : this->_ac_id) {
                std::cout << " " << id << " ";
            }
            std::cout << std::endl;
        } else {
            throw RouterError("No aircraft id passed, but is required.");
        }

        if (vm.count("broadcast_address")) {
            std::string val = vm["broadcast_address"].as<std::string>();
            std::cout << "Ivy broadcast ip set to " << val << std::endl;
            this->bip = std::move(val);
        } else {
            std::cout << "No ivy broadcast ip passed, assume 127.255.255.255" << std::endl;
            this->bip = "127.255.255.255";
        }
    }

    void pre_start() override
    {
        if (::pipe(this->_wake_fds) == 0) {
            for (int fd : this->_wake_fds) {
                const int fl = ::fcntl(fd, F_GETFL, 0);
                if (fl >= 0) {
                    ::fcntl(fd, F_SETFL, fl | O_NONBLOCK);
                }
                const int fd_fl = ::fcntl(fd, F_GETFD, 0);
                if (fd_fl >= 0) {
                    ::fcntl(fd, F_SETFD, fd_fl | FD_CLOEXEC);
                }
            }
        }

        IvyInit("Mocap2Ivy", "Mocap2Ivy READY", nullptr, nullptr, nullptr, nullptr);
        IvyStart(this->bip.c_str());
        this->_ivy_active.store(true, std::memory_order_release);

        if (this->_wake_fds[0] >= 0) {
            this->_wake_channel = IvyChannelAdd(
                this->_wake_fds[0], this, nullptr, &IvyAgent::on_wake_channel_read, nullptr);
            lifecycle::set_extra_wake_fd(this->_wake_fds[1]);
        }

        this->initialized.store(true, std::memory_order_release);
    }

    void post_start() override
    {
        if (lifecycle::shutdown_requested()) {
            request_stop();
            return;
        }
        IvyMainLoop();
    }

    void request_stop() override
    {
        if (this->_wake_fds[1] >= 0) {
            const char byte = 1;
            const ssize_t r = ::write(this->_wake_fds[1], &byte, 1);
            (void)r;
        } else {
            std::lock_guard<std::mutex> lock(this->_ivy_mutex);
            if (this->_ivy_active.exchange(false, std::memory_order_acq_rel)) {
                IvyStop();
            }
        }
    }

    bool publish_data(int idx, pose_t &pose, twist_t &twist) override
    {
        if (idx < 0 || static_cast<size_t>(idx) >= this->_ac_id.size()) {
            return false;
        }
        std::lock_guard<std::mutex> lock(this->_ivy_mutex);
        if (!this->_ivy_active.load(std::memory_order_relaxed)) {
            return false;
        }
        IvySendMsg("datalink EXTERNAL_POSE %u %" PRIu64 "  %f %f %f  %f %f %f  %f %f %f %f",
                   this->_ac_id[static_cast<size_t>(idx)],
                   static_cast<uint64_t>(pose.timeUs / 1000U),
                   pose.x, pose.y, pose.z,
                   twist.vx, twist.vy, twist.vz,
                   pose.qw, pose.qx, pose.qy, pose.qz);

        return true;
    }

private:
    static void on_wake_channel_read(Channel channel, IVY_HANDLE fd, void *data)
    {
        (void)channel;
        char buf[16];
        while (::read(fd, buf, sizeof(buf)) > 0) {}

        auto *self = static_cast<IvyAgent *>(data);
        if (self) {
            std::lock_guard<std::mutex> lock(self->_ivy_mutex);
            if (self->_ivy_active.exchange(false, std::memory_order_acq_rel)) {
                IvyStop();
            }
        }
    }

    std::vector<unsigned int> _ac_id;
    std::string bip;
    int _wake_fds[2]{-1, -1};
    Channel _wake_channel{nullptr};
    std::mutex _ivy_mutex;
    std::atomic<bool> _ivy_active{false};
};

#endif // ifndef IVY_AGENT_HPP
