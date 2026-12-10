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

#ifndef UDP_AGENT_HPP
#define UDP_AGENT_HPP

#include "agent.hpp"

#include <arpa/inet.h>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstring>
#include <iostream>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

static_assert(offsetof(pose_t, qw) == sizeof(uint64_t) + 6 * sizeof(float) && sizeof(pose_t) <= 40,
              "pose_t binary UDP wire layout changed");
static_assert(offsetof(twist_t, wz) == sizeof(uint64_t) + 5 * sizeof(float) && sizeof(twist_t) <= 32,
              "twist_t binary UDP wire layout changed");

class UdpAgent : public Agent
{
public:
    UdpAgent() : _port{5005}, _socket_fd{-1}
    {
        this->name = "udp";
    }

    ~UdpAgent() override
    {
        if (this->_socket_fd >= 0) {
            ::close(this->_socket_fd);
            this->_socket_fd = -1;
        }
    }

    void banner() override
    {
        std::cout << R"(
##  _  _  __   __   ##
## | | | |   \| _ \ ##
## | |_| | |) |  _/ ##
##  \___/|___/|_|   ##
######################)" << std::endl;
    }

    void add_extra_po(po::options_description &desc) override
    {
        desc.add_options()
            ("client_ip,i", po::value<std::string>(), "IP to stream the UDP data to.")
            ("port,p", po::value<unsigned short int>(), "UDP Port.")
            ("ac_id,ac", po::value<std::vector<unsigned int>>()->multitoken(), "Optional Aircraft ID corresponding to the rigid body id(s). These ids will be included in the UDP messages")
        ;
    }

    void parse_extra_po(const po::variables_map &vm) override
    {
        if (vm.count("client_ip")) {
            std::string val = vm["client_ip"].as<std::string>();
            std::cout << "UDP client ip " << val << std::endl;
            this->_client_ip = std::move(val);
        } else {
            throw RouterError("No UDP client ip passed");
        }

        if (vm.count("port")) {
            const unsigned short int val = vm["port"].as<unsigned short int>();
            std::cout << "Streaming UDP on port " << val << std::endl;
            this->_port = val;
        } else {
            std::cout << "No UDP port given. Assume 5005" << std::endl;
            this->_port = 5005;
        }

        if (this->streaming_ids.size() > 1) {
            throw RouterError("Number of streaming_ids and ac_ids must be equal to 1 for the udp client. Multiple not (yet) supported");
        }

        if (vm.count("ac_id")) {
            this->_ac_id = vm["ac_id"].as<std::vector<unsigned int>>();
            if (this->_ac_id.size() != this->streaming_ids.size()) {
                throw RouterError("Number of ac_ids must be equal to streaming_ids");
            }
            std::cout << "AC IDs set to";
            for (unsigned int id : this->_ac_id) {
                std::cout << " " << id << " ";
            }
            std::cout << std::endl;
        } else {
            this->_ac_id.push_back(0);
            std::cout << "No ac_id passed. Assuming 0." << std::endl;
        }
    }

    void pre_start() override
    {
        std::memset(&this->_remote_endpoint, 0, sizeof(this->_remote_endpoint));
        this->_remote_endpoint.sin_family = AF_INET;
        this->_remote_endpoint.sin_port = htons(this->_port);
        if (::inet_pton(AF_INET, this->_client_ip.c_str(), &this->_remote_endpoint.sin_addr) != 1) {
            throw RouterError("Invalid UDP client IP address: " + this->_client_ip);
        }

        this->_socket_fd = ::socket(AF_INET, SOCK_DGRAM, 0);
        if (this->_socket_fd < 0) {
            throw RouterError(std::string("Failed to open UDP socket: ") + std::strerror(errno));
        }
        int broadcast = 1;
        ::setsockopt(this->_socket_fd, SOL_SOCKET, SO_BROADCAST, &broadcast, sizeof(broadcast));
        this->initialized.store(true, std::memory_order_release);
    }

    bool publish_data(int idx, pose_t &pose, twist_t &twist) override
    {
        if (idx < 0 || static_cast<size_t>(idx) >= this->_ac_id.size()) {
            return false;
        }
        static constexpr size_t Ni = sizeof(this->_ac_id[0]);
        static constexpr size_t Np = sizeof(pose_t);
        static constexpr size_t Nd = sizeof(twist_t);

        uint8_t buf[Ni + Np + Nd];
        std::memcpy(buf, &(this->_ac_id[static_cast<size_t>(idx)]), Ni);
        std::memcpy(buf + Ni, &pose, Np);
        std::memcpy(buf + Ni + Np, &twist, Nd);

        const ssize_t sent = ::sendto(this->_socket_fd, buf, sizeof(buf), 0,
                                      reinterpret_cast<const struct sockaddr *>(&this->_remote_endpoint),
                                      sizeof(this->_remote_endpoint));
        if (sent < 0) {
            const auto now = std::chrono::steady_clock::now();
            if (now - this->_last_err_log >= std::chrono::seconds(1)) {
                this->_last_err_log = now;
                std::cout << "UDP sendto error: " << std::strerror(errno) << std::endl;
            }
            return false;
        }
        return true;
    }

private:
    std::vector<unsigned int> _ac_id;
    unsigned short int _port;
    std::string _client_ip;
    int _socket_fd;
    struct sockaddr_in _remote_endpoint = {};
    std::chrono::steady_clock::time_point _last_err_log{};
};

#endif // ifndef UDP_AGENT_HPP
