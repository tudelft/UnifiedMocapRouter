// Copyright 2024/25 Evangelios Ntoures, Till Blaha (Delft University of Technology)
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

#ifndef MAVLINK_AGENT_HPP
#define MAVLINK_AGENT_HPP

#include "agent.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <mutex>
#include <poll.h>
#include <unistd.h>
#include <vector>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <sys/time.h>

#include <mavlink/common/mavlink.h>

enum MAVLinkAp { PX4 = 0, ARDUCOPTER, ARDUPLANE };

inline std::ostream &operator<<(std::ostream &lhs, MAVLinkAp e)
{
    switch (e) {
    case PX4: lhs << "px4"; break;
    case ARDUCOPTER: lhs << "arducopter"; break;
    case ARDUPLANE: lhs << "arduplane"; break;
    }
    return lhs;
}

class MavlinkAgent : public Agent
{
public:
    MavlinkAgent()
    {
        this->name = "mavlink";
    }

    ~MavlinkAgent() override
    {
        if (this->socket_fd >= 0) {
            ::close(this->socket_fd);
            this->socket_fd = -1;
        }
    }

    void banner() override
    {
        std::cout << R"(
##  __  __          _ _      _    ##
## |  \/  |__ ___ _| (_)_ _ | |__ ##
## | |\/| / _` \ V / | | ' \| / / ##
## |_|  |_\__,_|\_/|_|_|_||_|_\_\ ##
####################################)" << std::endl;
    }

    void add_extra_po(po::options_description &desc) override
    {
        desc.add_options()
            ("client_ip,i", po::value<std::string>(), "IP to stream/bind MAVLink data. Default 127.0.0.1")
            ("port,p", po::value<unsigned short int>(), "Port. Default 14551 for UDP mode and 5760 for TCP mode (not recommended for vehicle uplink).")
            ("tcp", po::bool_switch()->default_value(false), "Use TCP client mode instead of UDP. Default is disabled/UDP.")
            ("udp_client", po::bool_switch()->default_value(false), "Send UDP datagrams directly to client_ip:port without binding that port locally or waiting for a heartbeat.")
            ("system_ids,sid", po::value<std::vector<unsigned short int>>()->multitoken(), "MAVLink destination system id(s) [1..255] in the same order as streaming IDs. Default 42.")
            ("autopilot,a", po::value<std::string>(), "One of [arducopter, arduplane, px4]")
        ;
    }

    void parse_extra_po(const po::variables_map &vm) override
    {
        this->use_tcp = (vm.count("tcp") > 0) && vm["tcp"].as<bool>();
        this->use_udp_client = (vm.count("udp_client") > 0) && vm["udp_client"].as<bool>();
        if (this->use_tcp && this->use_udp_client) {
            throw RouterError("Cannot enable both --tcp and --udp_client simultaneously");
        }

        if (this->csys != CoordinateSystem::NED) {
            std::cout << "WARNING: MAVLink pose messages (VISION_POSITION_ESTIMATE / ATT_POS_MOCAP) "
                         "expect NED coordinates ('-c ned'), but ENU was selected!" << std::endl;
        }

        if (vm.count("client_ip")) {
            this->_client_ip = vm["client_ip"].as<std::string>();
        } else {
            this->_client_ip = "127.0.0.1";
        }

        if (vm.count("port")) {
            const unsigned short int val = vm["port"].as<unsigned short int>();
            if (val == 0) {
                throw RouterError("MAVLink port must be between 1 and 65535");
            }
            this->_port = val;
        } else {
            this->_port = this->use_tcp ? 5760 : 14551;
        }

        std::cout << "MAVLink Agent will connect to " << this->_client_ip << ":" << this->_port
                  << " using " << (this->use_tcp ? "TCP" : (this->use_udp_client ? "UDP (direct client)" : "UDP"))
                  << std::endl;

        std::vector<unsigned short int> raw_sys_ids;
        if (vm.count("system_ids")) {
            raw_sys_ids = vm["system_ids"].as<std::vector<unsigned short int>>();
        } else {
            std::cout << "No MAVLink system ids given, using default of 42" << std::endl;
            raw_sys_ids = {42};
        }

        if (raw_sys_ids.size() != this->streaming_ids.size()) {
            throw RouterError("Number of MAVLink system IDs (" + std::to_string(raw_sys_ids.size()) +
                              ") must match the number of streaming IDs/names (" +
                              std::to_string(this->streaming_ids.size()) + "). Exiting");
        }

        this->_mav_system_ids.clear();
        this->_mav_system_ids.reserve(raw_sys_ids.size());
        for (size_t i = 0; i < raw_sys_ids.size(); ++i) {
            const unsigned short int sid = raw_sys_ids[i];
            if (sid < 1 || sid > 255) {
                throw RouterError("MAVLink system ID " + std::to_string(sid) +
                                  " is out of valid range [1..255]");
            }
            const uint8_t sid_u8 = static_cast<uint8_t>(sid);
            if (std::find(this->_mav_system_ids.begin(), this->_mav_system_ids.end(), sid_u8) !=
                this->_mav_system_ids.end()) {
                throw RouterError("Duplicate MAVLink system ID " + std::to_string(sid) +
                                  " in --system_ids");
            }
            this->_mav_system_ids.push_back(sid_u8);
        }

        // Dedicated MAVLink channel status per vehicle so each sysid gets contiguous sequence numbers
        this->_tx_status.assign(this->_mav_system_ids.size(), mavlink_status_t{});

        std::cout << "MAVLink system IDs mappings:" << std::endl;
        for (size_t i = 0; i < this->streaming_ids.size(); ++i) {
            std::cout << " - Rigid body '" << this->streaming_names[i]
                      << "' (ID " << this->streaming_ids[i] << ") -> MAVLink System ID "
                      << static_cast<unsigned int>(this->_mav_system_ids[i]) << std::endl;
        }

        if (vm.count("autopilot")) {
            std::string ap_name = vm["autopilot"].as<std::string>();
            po::to_lower(ap_name);

            if (ap_name == "px4") {
                this->ap = MAVLinkAp::PX4;
            } else if (ap_name == "arducopter") {
                this->ap = MAVLinkAp::ARDUCOPTER;
            } else if (ap_name == "arduplane") {
                this->ap = MAVLinkAp::ARDUPLANE;
                std::cout << "WARNING: Autopilot type " << ap_name << " not yet supported." << std::endl;
            } else {
                throw RouterError("Autopilot type " + ap_name + " not defined. Exiting");
            }
            std::cout << "Autopilot type set to " << this->ap << std::endl;
        } else {
            throw RouterError("Autopilot type not set, exiting");
        }
    }

    void pre_start() override
    {
        std::memset(&this->_target_addr, 0, sizeof(this->_target_addr));
        this->_target_addr.sin_family = AF_INET;
        if (::inet_pton(AF_INET, this->_client_ip.c_str(), &(this->_target_addr.sin_addr)) != 1) {
            throw RouterError("Invalid MAVLink IP address: " + this->_client_ip);
        }
        this->_target_addr.sin_port = htons(this->_port);

        const int sock_type = (this->use_tcp ? SOCK_STREAM : SOCK_DGRAM) | SOCK_CLOEXEC;
        socket_fd = ::socket(PF_INET, sock_type, 0);
        if (socket_fd < 0) {
            throw RouterError(std::string("MAVLink socket error: ") + std::strerror(errno));
        }

        if (this->use_tcp) {
            connect_tcp_interruptible(this->_target_addr);
            configure_tcp_socket_options(socket_fd);
            this->_tcp_connected = !lifecycle::shutdown_requested();
            this->initialized.store(this->_tcp_connected, std::memory_order_release);
            return;
        }

        if (this->use_udp_client) {
            bind_ephemeral_udp_and_set_remote(this->_target_addr);
            this->initialized.store(true, std::memory_order_release);
            return;
        }

        if (::bind(socket_fd, reinterpret_cast<struct sockaddr *>(&this->_target_addr), sizeof(this->_target_addr)) != 0) {
            if (errno == EADDRNOTAVAIL) {
                // Non-local IP: bind ephemeral local port and stream directly to remote UDP target
                bind_ephemeral_udp_and_set_remote(this->_target_addr);
                std::cout << "Remote MAVLink UDP target " << this->_client_ip << ":" << this->_port
                          << " configured for direct streaming." << std::endl;
                this->initialized.store(true, std::memory_order_release);
                return;
            }
            throw RouterError(std::string("MAVLink bind error: ") + std::strerror(errno));
        }

        struct timeval tv = {};
        tv.tv_sec = 0;
        tv.tv_usec = 100000;
        if (::setsockopt(socket_fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv)) < 0) {
            throw RouterError(std::string("MAVLink setsockopt error: ") + std::strerror(errno));
        }

        std::cout << "Waiting for heartbeat..." << std::endl;
        const int wake_fd = lifecycle::wake_read_fd();
        while (!this->_heartbeat_received && !lifecycle::shutdown_requested()) {
            struct pollfd pfds[2] = {};
            pfds[0].fd = socket_fd;
            pfds[0].events = POLLIN;
            nfds_t nfds = 1;
            if (wake_fd >= 0) {
                pfds[1].fd = wake_fd;
                pfds[1].events = POLLIN;
                nfds = 2;
            }
            const int ready = ::poll(pfds, nfds, 250);
            if (lifecycle::shutdown_requested()) {
                break;
            }
            if (ready > 0 && (pfds[0].revents & POLLIN)) {
                receive_some();
            }
        }

        if (!lifecycle::shutdown_requested()) {
            this->initialized.store(true, std::memory_order_release);
        }
    }

    bool publish_data(int idx, pose_t &pose, twist_t &twist) override
    {
        (void)twist;
        if (idx < 0 || static_cast<size_t>(idx) >= this->_mav_system_ids.size()) {
            return false;
        }

        drain_incoming_nonblocking();

        const size_t body_idx = static_cast<size_t>(idx);
        switch (this->ap) {
            case MAVLinkAp::PX4:
                return send_vision_position_estimate(body_idx, pose);
            case MAVLinkAp::ARDUCOPTER:
                return send_att_pos_mocap(body_idx, pose);
            case MAVLinkAp::ARDUPLANE:
                return send_gps_input(body_idx, pose);
        }

        return false;
    }

    void quaternion_to_euler(const pose_t &pose, float *euler)
    {
        // 3-2-1 rotation sequence (yaw then pitch then roll), NED coordinates assumed
        const double sinr_cosp = 2.0 * (pose.qw * pose.qx + pose.qy * pose.qz);
        const double cosr_cosp = 1.0 - 2.0 * (pose.qx * pose.qx + pose.qy * pose.qy);
        euler[0] = static_cast<float>(std::atan2(sinr_cosp, cosr_cosp));

        // Clamp argument to [-1, 1] so rounding near +/-90 deg pitch never produces NaN
        constexpr double half_pi = 1.57079632679489661923;
        const double s = std::max(-1.0, std::min(1.0, 2.0 * (pose.qw * pose.qy - pose.qx * pose.qz)));
        const double sinp = std::sqrt(1.0 + s);
        const double cosp = std::sqrt(1.0 - s);
        euler[1] = static_cast<float>(2.0 * std::atan2(sinp, cosp) - half_pi);

        const double siny_cosp = 2.0 * (pose.qw * pose.qz + pose.qx * pose.qy);
        const double cosy_cosp = 1.0 - 2.0 * (pose.qy * pose.qy + pose.qz * pose.qz);
        euler[2] = static_cast<float>(std::atan2(siny_cosp, cosy_cosp));
    }

    uint64_t current_exposure_timestamp_us() const noexcept
    {
        const time_sync::SampleTiming &timing = this->currentSampleTiming();
        if (this->_timesync_active.load(std::memory_order_acquire)) {
            // Active bidirectional MAVLink TIMESYNC: stamp in CLOCK_MONOTONIC microseconds
            // matching our TIMESYNC.tc1 clock domain (immune to NTP wall-clock slewing).
            if (timing.valid && timing.exposureSteadyNs > 0) {
                return timing.exposureSteadyNs / 1000ULL;
            }
            return time_sync::steady_now_ns() / 1000ULL;
        }
        // Unidirectional / passive link (no TIMESYNC peer): stamp in UNIX epoch microseconds.
        return time_sync::exposure_system_ns(timing) / 1000ULL;
    }

    bool send_mavlink_msg_locked(const mavlink_message_t &message)
    {
        if (!this->use_tcp && !this->src_addr_set) {
            return false;
        }

        uint8_t buf[MAVLINK_MAX_PACKET_LEN];
        const uint16_t len = mavlink_msg_to_send_buffer(buf, &message);

        if (this->use_tcp) {
            if (!ensure_tcp_connected_nonblocking()) {
                return false;
            }
            size_t total_sent = 0;
            while (total_sent < len) {
                const ssize_t ret = ::send(socket_fd, buf + total_sent, len - total_sent, MSG_NOSIGNAL);
                if (ret <= 0) {
                    if (ret < 0 && errno == EINTR && !lifecycle::shutdown_requested()) {
                        continue;
                    }
                    log_rate_limited("MAVLink TCP send error (closing for reconnect): ", errno);
                    close_tcp_locked();
                    return false;
                }
                total_sent += static_cast<size_t>(ret);
            }
            return true;
        }

        const ssize_t ret =
            ::sendto(socket_fd, buf, len, 0, reinterpret_cast<const struct sockaddr *>(&src_addr), src_addr_len);
        if (ret != static_cast<ssize_t>(len)) {
            log_rate_limited("MAVLink UDP sendto error: ", errno);
            return false;
        }
        return true;
    }

    bool send_vision_position_estimate(size_t idx, pose_t &pose)
    {
        const uint64_t timestamp_us = current_exposure_timestamp_us();

        float euler[3];
        quaternion_to_euler(pose, euler);

        float cov[21] = {};
        cov[0] = NAN;

        std::lock_guard<std::mutex> lock(this->_send_mutex);
        mavlink_message_t message;
        mavlink_msg_vision_position_estimate_pack_status(
            this->_mav_system_ids[idx],
            MAV_COMP_ID_PERIPHERAL,
            &this->_tx_status[idx],
            &message,
            timestamp_us,
            pose.x,
            pose.y,
            pose.z,
            euler[0],
            euler[1],
            euler[2],
            cov,
            0);

        return send_mavlink_msg_locked(message);
    }

    bool send_att_pos_mocap(size_t idx, pose_t &pose)
    {
        const uint64_t timestamp_us = current_exposure_timestamp_us();

        const float q[4] = {pose.qw, pose.qx, pose.qy, pose.qz};
        float cov[21] = {};
        cov[0] = NAN;

        std::lock_guard<std::mutex> lock(this->_send_mutex);
        mavlink_message_t message;
        mavlink_msg_att_pos_mocap_pack_status(
            this->_mav_system_ids[idx],
            MAV_COMP_ID_PERIPHERAL,
            &this->_tx_status[idx],
            &message,
            timestamp_us,
            q,
            pose.x,
            pose.y,
            pose.z,
            cov);

        return send_mavlink_msg_locked(message);
    }

    bool send_gps_input(size_t idx, pose_t &pose)
    {
        (void)pose;
        const uint64_t timestamp_us = current_exposure_timestamp_us();

        std::lock_guard<std::mutex> lock(this->_send_mutex);
        mavlink_message_t message;
        mavlink_msg_gps_input_pack_status(
            this->_mav_system_ids[idx],
            MAV_COMP_ID_PERIPHERAL,
            &this->_tx_status[idx],
            &message,
            timestamp_us,
            0,
            254,
            0,
            1,
            3,
            386300000,
            242000000,
            0,
            UINT16_MAX,
            UINT16_MAX,
            0, 0, 0, 0, 0, 0,
            15,
            0);

        return send_mavlink_msg_locked(message);
    }

    void receive_some()
    {
        uint8_t buffer[2048];
        src_addr_len = sizeof(src_addr);

        const ssize_t ret = ::recvfrom(
            socket_fd, buffer, sizeof(buffer), 0, reinterpret_cast<struct sockaddr *>(&src_addr), &src_addr_len);
        if (ret <= 0) {
            return;
        }

        src_addr_set = true;
        parse_incoming_bytes(buffer, static_cast<size_t>(ret));
    }

    void parse_incoming_bytes(const uint8_t *buffer, size_t len)
    {
        mavlink_message_t message;
        mavlink_status_t status;
        for (size_t i = 0; i < len; ++i) {
            if (mavlink_frame_char_buffer(&this->_rx_msg, &this->_rx_status, buffer[i], &message, &status) ==
                MAVLINK_FRAMING_OK) {
                if (message.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
                    handle_heartbeat(&message);
                } else if (message.msgid == MAVLINK_MSG_ID_TIMESYNC) {
                    handle_timesync(&message);
                }
            }
        }
    }

    void drain_incoming_nonblocking()
    {
        uint8_t buffer[2048];
        for (int iter = 0; iter < 16; ++iter) {
            ssize_t ret = -1;
            if (this->use_tcp) {
                std::lock_guard<std::mutex> lock(this->_send_mutex);
                if (!this->_tcp_connected || this->_tcp_rx_eof || socket_fd < 0) {
                    return;
                }
                ret = ::recv(socket_fd, buffer, sizeof(buffer), MSG_DONTWAIT);
                if (ret == 0) {
                    this->_tcp_rx_eof = true; // half-closed peer RX; allow TX to continue until send fails
                    return;
                }
            } else {
                if (socket_fd < 0) {
                    return;
                }
                struct sockaddr_in peer_addr = {};
                socklen_t peer_len = sizeof(peer_addr);
                ret = ::recvfrom(socket_fd, buffer, sizeof(buffer), MSG_DONTWAIT,
                                 reinterpret_cast<struct sockaddr *>(&peer_addr), &peer_len);
                if (ret > 0 && !this->use_udp_client) {
                    this->src_addr = peer_addr;
                    this->src_addr_len = peer_len;
                    this->src_addr_set = true;
                }
            }

            if (ret <= 0) {
                break;
            }
            parse_incoming_bytes(buffer, static_cast<size_t>(ret));
        }
    }

    void handle_timesync(const mavlink_message_t *message)
    {
        mavlink_timesync_t ts;
        mavlink_msg_timesync_decode(message, &ts);

        // Only respond to incoming TIMESYNC requests (tc1 == 0); never reply to responses (tc1 != 0)
        if (ts.tc1 != 0) {
            return;
        }

        uint8_t reply_sysid = this->_mav_system_ids.empty() ? 42 : this->_mav_system_ids[0];
        if (ts.target_system != 0 &&
            std::find(this->_mav_system_ids.begin(), this->_mav_system_ids.end(), ts.target_system) !=
                this->_mav_system_ids.end()) {
            reply_sysid = ts.target_system;
        } else if (std::find(this->_mav_system_ids.begin(), this->_mav_system_ids.end(),
                             static_cast<uint8_t>(message->sysid)) != this->_mav_system_ids.end()) {
            reply_sysid = static_cast<uint8_t>(message->sysid);
        }

        this->_timesync_active.store(true, std::memory_order_release);

        std::lock_guard<std::mutex> lock(this->_send_mutex);
        mavlink_message_t reply;
        mavlink_msg_timesync_pack_status(
            reply_sysid,
            MAV_COMP_ID_PERIPHERAL,
            &this->_timesync_tx_status,
            &reply,
            static_cast<int64_t>(time_sync::steady_now_ns()),
            ts.ts1,
            message->sysid,
            message->compid);
        send_mavlink_msg_locked(reply);
    }

    void handle_heartbeat(const mavlink_message_t *message)
    {
        mavlink_heartbeat_t heartbeat;
        mavlink_msg_heartbeat_decode(message, &heartbeat);

        std::printf("Got heartbeat from sysid %u (", static_cast<unsigned int>(message->sysid));
        switch (heartbeat.autopilot) {
            case MAV_AUTOPILOT_GENERIC:
                std::printf("generic");
                break;
            case MAV_AUTOPILOT_ARDUPILOTMEGA:
                std::printf("ArduPilot");
                break;
            case MAV_AUTOPILOT_PX4:
                std::printf("PX4");
                break;
            default:
                std::printf("MAV_AUTOPILOT=%d", heartbeat.autopilot);
                break;
        }
        std::printf(" autopilot)\n");
        this->_heartbeat_received = true;
    }

private:
    static void configure_tcp_socket_options(int fd) noexcept
    {
        int one = 1;
        ::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));

        struct timeval snd_tv = {};
        snd_tv.tv_sec = 0;
        snd_tv.tv_usec = 250000; // 250 ms max block on congested TCP link
        ::setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &snd_tv, sizeof(snd_tv));
    }

    void bind_ephemeral_udp_and_set_remote(const struct sockaddr_in &remote)
    {
        struct sockaddr_in local_any = {};
        local_any.sin_family = AF_INET;
        local_any.sin_addr.s_addr = htonl(INADDR_ANY);
        local_any.sin_port = htons(0);
        if (::bind(socket_fd, reinterpret_cast<struct sockaddr *>(&local_any), sizeof(local_any)) != 0) {
            throw RouterError(std::string("MAVLink UDP local bind error: ") + std::strerror(errno));
        }
        this->src_addr = remote;
        this->src_addr_len = sizeof(remote);
        this->src_addr_set = true;
    }

    void close_tcp_locked() noexcept
    {
        if (socket_fd >= 0) {
            ::close(socket_fd);
            socket_fd = -1;
        }
        this->_tcp_connected = false;
        this->_tcp_connecting = false;
        this->_tcp_rx_eof = false;
        this->_timesync_active.store(false, std::memory_order_relaxed);
    }

    void log_rate_limited(const char *prefix, int err_num) noexcept
    {
        const auto now = std::chrono::steady_clock::now();
        if (now - this->_last_err_log >= std::chrono::seconds(1)) {
            this->_last_err_log = now;
            std::printf("%s%s\n", prefix, std::strerror(err_num));
        }
    }

    // Zero-blocking TCP auto-reconnect state machine on the real-time path
    bool ensure_tcp_connected_nonblocking() noexcept
    {
        if (this->_tcp_connected && socket_fd >= 0) {
            return true;
        }
        if (lifecycle::shutdown_requested()) {
            return false;
        }

        if (this->_tcp_connecting && socket_fd >= 0) {
            struct pollfd pfd = {};
            pfd.fd = socket_fd;
            pfd.events = POLLOUT;
            const int ready = ::poll(&pfd, 1, 0);
            if (ready == 0) {
                return false; // handshake still in flight
            }
            int so_err = 0;
            socklen_t so_len = sizeof(so_err);
            if (ready > 0 && ::getsockopt(socket_fd, SOL_SOCKET, SO_ERROR, &so_err, &so_len) == 0 && so_err == 0) {
                const int flags = ::fcntl(socket_fd, F_GETFL, 0);
                if (flags >= 0) {
                    ::fcntl(socket_fd, F_SETFL, flags & ~O_NONBLOCK);
                }
                configure_tcp_socket_options(socket_fd);
                this->_tcp_connecting = false;
                this->_tcp_connected = true;
                std::printf("Reconnected to MAVLink TCP endpoint %s:%u\n",
                            this->_client_ip.c_str(), static_cast<unsigned int>(this->_port));
                return true;
            }
            close_tcp_locked();
            return false;
        }

        const auto now = std::chrono::steady_clock::now();
        if (now - this->_last_reconnect_attempt < std::chrono::seconds(1)) {
            return false;
        }
        this->_last_reconnect_attempt = now;

        socket_fd = ::socket(PF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (socket_fd < 0) {
            return false;
        }

        const int rc = ::connect(
            socket_fd, reinterpret_cast<const struct sockaddr *>(&this->_target_addr), sizeof(this->_target_addr));
        if (rc == 0) {
            const int flags = ::fcntl(socket_fd, F_GETFL, 0);
            if (flags >= 0) {
                ::fcntl(socket_fd, F_SETFL, flags & ~O_NONBLOCK);
            }
            configure_tcp_socket_options(socket_fd);
            this->_tcp_connected = true;
            this->_tcp_connecting = false;
            std::printf("Reconnected to MAVLink TCP endpoint %s:%u\n",
                        this->_client_ip.c_str(), static_cast<unsigned int>(this->_port));
            return true;
        }
        if (errno == EINPROGRESS) {
            this->_tcp_connecting = true;
            return false;
        }

        close_tcp_locked();
        return false;
    }

    void connect_tcp_interruptible(const struct sockaddr_in &addr)
    {
        const int orig_flags = ::fcntl(socket_fd, F_GETFL, 0);
        if (orig_flags >= 0) {
            ::fcntl(socket_fd, F_SETFL, orig_flags | O_NONBLOCK);
        }

        int rc = ::connect(socket_fd, reinterpret_cast<const struct sockaddr *>(&addr), sizeof(addr));
        if (rc < 0 && errno != EINPROGRESS) {
            throw RouterError("MAVLink TCP connect to " + this->_client_ip + ":" +
                              std::to_string(this->_port) + " failed: " + std::strerror(errno));
        }

        if (rc != 0) {
            const int wake_fd = lifecycle::wake_read_fd();
            struct pollfd pfds[2] = {};
            pfds[0].fd = socket_fd;
            pfds[0].events = POLLOUT;
            nfds_t nfds = 1;
            if (wake_fd >= 0) {
                pfds[1].fd = wake_fd;
                pfds[1].events = POLLIN;
                nfds = 2;
            }

            const int ready = ::poll(pfds, nfds, 5000);
            if (lifecycle::shutdown_requested()) {
                return;
            }
            if (ready <= 0) {
                throw RouterError("MAVLink TCP connect to " + this->_client_ip + ":" +
                                  std::to_string(this->_port) + " timed out");
            }
            int so_err = 0;
            socklen_t so_len = sizeof(so_err);
            if (::getsockopt(socket_fd, SOL_SOCKET, SO_ERROR, &so_err, &so_len) < 0 || so_err != 0) {
                throw RouterError("MAVLink TCP connect to " + this->_client_ip + ":" +
                                  std::to_string(this->_port) + " failed: " +
                                  std::strerror(so_err ? so_err : errno));
            }
        }

        if (orig_flags >= 0) {
            ::fcntl(socket_fd, F_SETFL, orig_flags);
        }
        std::cout << "Connected to MAVLink TCP endpoint " << this->_client_ip << ":"
                  << this->_port << std::endl;
    }

    bool use_tcp{false};
    bool use_udp_client{false};
    bool _tcp_connected{false};
    bool _tcp_connecting{false};
    bool _tcp_rx_eof{false};
    std::atomic<bool> _timesync_active{false};
    unsigned short int _port{14551};
    std::string _client_ip{"127.0.0.1"};
    std::vector<uint8_t> _mav_system_ids;
    std::vector<mavlink_status_t> _tx_status;
    mavlink_status_t _timesync_tx_status = {};

    mavlink_message_t _rx_msg = {};
    mavlink_status_t _rx_status = {};

    int socket_fd{-1};
    std::mutex _send_mutex;
    struct sockaddr_in _target_addr = {};
    struct sockaddr_in src_addr = {};
    socklen_t src_addr_len = sizeof(src_addr);
    bool src_addr_set{false};
    MAVLinkAp ap{MAVLinkAp::PX4};
    bool _heartbeat_received{false};
    std::chrono::steady_clock::time_point _last_err_log{};
    std::chrono::steady_clock::time_point _last_reconnect_attempt{};
};

#endif // MAVLINK_AGENT_HPP