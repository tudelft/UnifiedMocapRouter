// Copyright 2024 Anton Bredenbeck (Delft University of Technology)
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

#ifndef ROS2PX4_AGENT_HPP
#define ROS2PX4_AGENT_HPP

#include "agent.hpp"
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <thread>
#include "rclcpp/rclcpp.hpp"
#include "px4_msgs/msg/timesync_status.hpp"
#include "px4_msgs/msg/vehicle_odometry.hpp"

class ROS2PX4Agent : public Agent, public rclcpp::Node
{
public:
    ROS2PX4Agent() : Node("mocap_publisher",
                         rclcpp::NodeOptions().arguments(
                                {"--ros-args",
                                "--disable-rosout-logs",
                                "--log-level", "rclcpp:=error"})),
                    _px4_topics{"/fmu/in/vehicle_visual_odometry"},
                    _timesync_topic{"/fmu/out/timesync_status"}
    {
        this->name = "ros2px4";
    }

    void banner() override
    {
        std::cout<< R"(
##  ___  ___  ___   ___         _____  ___ _   ##
## | _ \/ _ \/ __| |_  )  ___  | _ \ \/ / | |  ##
## |   / (_) \__ \  / /  |___| |  _/>  <|_  _| ##
## |_|_\\___/|___/ /___|       |_| /_/\_\ |_|  ##                                                                              
#################################################)" << std::endl;
    }

    void add_extra_po(po::options_description &desc) override
    {
        desc.add_options()
            ("px4_topics,o", po::value<std::vector<std::string> >()->multitoken(), "ROS2 topics to publish the px4 msgs on")
            ("timesync_topic", po::value<std::string>(), "PX4 TimesyncStatus topic (default /fmu/out/timesync_status)")
        ;
    }

    void parse_extra_po(const po::variables_map &vm) override
    {
        if (this->csys != CoordinateSystem::NED) {
            std::cout << "WARNING: PX4 VehicleOdometry expects NED coordinates and FRD body rates ('-c ned'), "
                         "but ENU was selected!" << std::endl;
        }
        if (vm.count("px4_topics")) {
            this->_px4_topics = vm["px4_topics"].as<std::vector<std::string> >();
            std::cout << "PX4 publishing topics: {";
            for (const std::string &topic : this->_px4_topics) std::cout << " " << topic;
            std::cout << " }" << std::endl;
        } else {
            std::cout << "No PX4 Topics specified, Defaulting to: {";
            for (const std::string &topic : this->_px4_topics) std::cout << " " << topic;
            std::cout << " }" << std::endl;
        }

        if (vm.count("timesync_topic")) {
            this->_timesync_topic = vm["timesync_topic"].as<std::string>();
        }
    }

    void pre_start() override
    {
        if (this->_px4_topics.size() != this->streaming_ids.size()) {
            throw RouterError("Number of px4 topics does not match number of streaming ids. Exiting.");
        }
        for (unsigned int i = 0; i < this->_px4_topics.size(); i++) {
            this->_px4_publishers.push_back(
                this->create_publisher<px4_msgs::msg::VehicleOdometry>(this->_px4_topics.at(i), rclcpp::SensorDataQoS()));
        }
        if (!this->_timesync_topic.empty()) {
            this->_timesync_sub = this->create_subscription<px4_msgs::msg::TimesyncStatus>(
                this->_timesync_topic,
                rclcpp::SensorDataQoS(),
                [this](const px4_msgs::msg::TimesyncStatus::SharedPtr msg) { this->on_timesync(msg); });
        }
        this->initialized.store(true, std::memory_order_release);
    }

    void post_start() override
    {
        while (rclcpp::ok() && !lifecycle::shutdown_requested()) {
            rclcpp::spin_some(this->get_node_base_interface());
            lifecycle::sleep_interruptible_us(10000ULL);
        }
    }

    void request_stop() override
    {
        if (rclcpp::ok()) {
            rclcpp::shutdown();
        }
    }

    bool publish_data(int idx, pose_t &pose, twist_t &twist) override
    {
        if (idx < 0 || static_cast<size_t>(idx) >= this->_px4_publishers.size()) {
            return false;
        }
        uint64_t t = rclcpp::Clock(RCL_STEADY_TIME).now().nanoseconds();
        if (this->_last_timestamp != 0 && this->publish_frequency > 0.f) {
            this->publish_duration += 0.1f * (1.f / this->publish_frequency - 1e-9f * static_cast<float>(t - this->_last_timestamp));
        }
        this->_last_timestamp = t;

        px4_msgs::msg::VehicleOdometry px4_vehicle_odometry{};

        const uint64_t now_steady_ns = time_sync::steady_now_ns();
        const uint64_t last_sync_ns = this->_last_sync_steady_ns.load(std::memory_order_acquire);
        const int mode = this->_clock_mode.load(std::memory_order_relaxed);
        const time_sync::SampleTiming &timing = this->currentSampleTiming();

        // Populate PX4 boot-clock microseconds only when fresh TimesyncStatus (< 10 s) is available;
        // otherwise leave at 0 so PX4 uxrce_dds_client stamps arrival time cleanly instead of rejecting.
        if (mode != 0 && last_sync_ns > 0 && (now_steady_ns - last_sync_ns) <= 10000000000ULL) {
            const int64_t offset_us = this->_remote_minus_px4_us.load(std::memory_order_relaxed);
            uint64_t remote_exp_us = 0;
            uint64_t remote_now_us = 0;
            if (mode == 1) { // CLOCK_MONOTONIC / steady_clock domain
                remote_now_us = now_steady_ns / 1000ULL;
                remote_exp_us = (timing.valid && timing.exposureSteadyNs > 0)
                                    ? (timing.exposureSteadyNs / 1000ULL)
                                    : remote_now_us;
            } else { // CLOCK_REALTIME / system_clock domain
                remote_now_us = time_sync::system_now_ns() / 1000ULL;
                remote_exp_us = time_sync::exposure_system_ns(timing) / 1000ULL;
            }
            const int64_t px4_now_us = static_cast<int64_t>(remote_now_us) - offset_us;
            const int64_t px4_exp_us = static_cast<int64_t>(remote_exp_us) - offset_us;
            if (px4_now_us > 0 && px4_exp_us > 0) {
                px4_vehicle_odometry.timestamp = static_cast<uint64_t>(px4_now_us);
                px4_vehicle_odometry.timestamp_sample = static_cast<uint64_t>(px4_exp_us);
            }
        }

        // Frame definitions
        px4_vehicle_odometry.pose_frame = px4_msgs::msg::VehicleOdometry::POSE_FRAME_NED;
        px4_vehicle_odometry.velocity_frame = px4_msgs::msg::VehicleOdometry::VELOCITY_FRAME_NED;

        /* Then store */
        px4_vehicle_odometry.position = {pose.x, pose.y, pose.z};
        px4_vehicle_odometry.q = {pose.qw, pose.qx, pose.qy, pose.qz};
        px4_vehicle_odometry.velocity = {twist.vx, twist.vy, twist.vz};
        px4_vehicle_odometry.angular_velocity = {twist.wx, twist.wy, twist.wz};

        // Publish
        this->_px4_publishers.at(idx)->publish(px4_vehicle_odometry);

        return true;
    }

private:
    static uint64_t abs_diff_u64(uint64_t a, uint64_t b) noexcept { return (a >= b) ? (a - b) : (b - a); }

    void on_timesync(const px4_msgs::msg::TimesyncStatus::SharedPtr &msg) noexcept
    {
        if (!msg || msg->timestamp == 0) {
            return;
        }
        const uint64_t rx_steady_ns = time_sync::steady_now_ns();
        const uint64_t rx_steady_us = rx_steady_ns / 1000ULL;
        const uint64_t rx_sys_us = time_sync::system_now_ns() / 1000ULL;

        int detected_mode = 1; // 1 = steady_clock, 2 = system_clock
        int64_t offset_us = static_cast<int64_t>(rx_steady_us) - static_cast<int64_t>(msg->timestamp);

        if (msg->remote_timestamp > 0) {
            if (abs_diff_u64(msg->remote_timestamp, rx_steady_us) < 10000000ULL) {
                detected_mode = 1;
                offset_us = msg->estimated_offset;
            } else if (abs_diff_u64(msg->remote_timestamp, rx_sys_us) < 10000000ULL) {
                detected_mode = 2;
                offset_us = msg->estimated_offset;
            }
        }

        this->_remote_minus_px4_us.store(offset_us, std::memory_order_relaxed);
        this->_clock_mode.store(detected_mode, std::memory_order_relaxed);
        this->_last_sync_steady_ns.store(rx_steady_ns, std::memory_order_release);
    }

    std::vector<rclcpp::Publisher<px4_msgs::msg::VehicleOdometry>::SharedPtr> _px4_publishers;
    rclcpp::Subscription<px4_msgs::msg::TimesyncStatus>::SharedPtr _timesync_sub;

    std::vector<std::string> _px4_topics;
    std::string _timesync_topic;

    uint64_t _last_timestamp{0};
    std::atomic<int> _clock_mode{0};
    std::atomic<int64_t> _remote_minus_px4_us{0};
    std::atomic<uint64_t> _last_sync_steady_ns{0};

};

#endif //ROS2PX4_AGENT_HPP