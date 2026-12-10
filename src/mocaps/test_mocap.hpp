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

#ifndef H_TEST_MOCAP
#define H_TEST_MOCAP

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <iostream>
#include <thread>
#include <vector>

class TestMocap : public Mocap
{
public:
    TestMocap() : Mocap{}, stopFlag{false}, freq{10.f}
    {
        this->name = "test";
    }

    ~TestMocap() override
    {
        stop_sending_data();
    }

    void banner() override
    {
        std::cout << R"(
##  _____       _    ##
## |_   _|__ __| |_  ##
##   | |/ -_|_-<  _| ##
##   |_|\___/__/\__| ##
#######################)";
    }

    void add_extra_po(po::options_description &desc) override
    {
        desc.add_options()
            ("test_freq", po::value<float>(), "Test Mocap new sample frequency")
            ("test_motion", po::bool_switch()->default_value(false), "Generate smooth 6-DOF circular/attitude motion instead of a static pose")
            ;
    }

    void parse_extra_po(const po::variables_map &vm) override
    {
        if (vm.count("test_freq") == 1) {
            const float requested = vm["test_freq"].as<float>();
            if (!std::isfinite(requested) || requested <= 0.f) {
                throw RouterError("--test_freq must be a positive number.");
            }
            this->freq = std::max(1.f, requested); // limit to 1Hz min
        } else {
            throw RouterError("--test_freq must be given exactly once.");
        }
        this->motion = (vm.count("test_motion") > 0) && vm["test_motion"].as<bool>();
    }

    int connect() override
    {
        const int intervalUs = std::max(100, static_cast<int>(1000000.f / this->freq));
        testDataSender = std::thread(&TestMocap::send_test_data, this, intervalUs);
        return 0;
    }

    void send_test_data(int intervalUs)
    {
        const uint64_t t0_ns = time_sync::steady_now_ns();
        while (!stopFlag.load(std::memory_order_acquire) && !lifecycle::shutdown_requested()) {
            const uint64_t now_steady_ns = time_sync::steady_now_ns();
            const uint64_t microseconds = now_steady_ns / 1000ULL;
            const time_sync::SampleTiming frame_timing{now_steady_ns, true};

            pose_t newPose{
                microseconds,
                1.f, 2.f, 3.f,     // position
                0.f, 0.f, 0.f, 1.f // quaternion (x,y,z,w)
            };

            if (this->motion) {
                const double t = static_cast<double>(now_steady_ns - t0_ns) * 1.0e-9;
                constexpr double omega = 1.2; // rad/s orbital frequency
                newPose.x = static_cast<float>(1.5 * std::cos(omega * t));
                newPose.y = static_cast<float>(1.5 * std::sin(omega * t));
                newPose.z = static_cast<float>(1.2 + 0.3 * std::sin(2.0 * omega * t));

                const double roll = 0.20 * std::sin(1.7 * omega * t);
                const double pitch = 0.15 * std::cos(1.3 * omega * t);
                const double yaw = omega * t;
                const double cr = std::cos(0.5 * roll), sr = std::sin(0.5 * roll);
                const double cp = std::cos(0.5 * pitch), sp = std::sin(0.5 * pitch);
                const double cy = std::cos(0.5 * yaw), sy = std::sin(0.5 * yaw);
                newPose.qw = static_cast<float>(cr * cp * cy + sr * sp * sy);
                newPose.qx = static_cast<float>(sr * cp * cy - cr * sp * sy);
                newPose.qy = static_cast<float>(cr * sp * cy + sr * cp * sy);
                newPose.qz = static_cast<float>(cr * cp * sy - sr * sp * cy);
            }

            for (auto &rb : this->RBs) {
                rb.setNewPoseENU_NorthFarSide(newPose, frame_timing);
            }

            if (this->agent && !this->RBs.empty()) {
                this->agent->set_time_offset(0.0f);
                this->agent->new_data_available(this->RBs);
            }

            // Single interruptible wait: wakes in < 100 us on 'q', SIGINT, or SIGTERM
            lifecycle::sleep_interruptible_us(static_cast<uint64_t>(intervalUs));
        }
    }

    void stop_sending_data()
    {
        stopFlag.store(true, std::memory_order_release);
        if (testDataSender.joinable()) {
            testDataSender.join();
        }
    }

private:
    std::thread testDataSender;
    std::atomic<bool> stopFlag;
    float freq;
    bool motion{false};
};

#endif // H_TEST_MOCAP