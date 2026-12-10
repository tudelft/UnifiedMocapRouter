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

#include <algorithm>
#include <cstdio>

#include "agent.hpp"
#include "pose_calculations.hpp"

void Agent::banner()
{
}

void Agent::register_rigid_body(const RigidBody &RB)
{
    this->streaming_ids.push_back(RB.streaming_id);
    this->streaming_names.push_back(RB.streaming_name);
}

void Agent::set_publish_speed(unsigned int div, float freq)
{
    this->publish_every = div;
    this->publish_frequency = freq;
}

void Agent::set_csys(CoordinateSystem csys)
{
    this->csys = csys;
}

void Agent::set_north(float true_north_rad)
{
    this->true_north_rad = true_north_rad;
}

void Agent::set_time_offset(float offset)
{
    this->time_offset.store(offset, std::memory_order_relaxed);
}

void Agent::new_data_available(std::vector<RigidBody> &RBs)
{
    if (!initialized.load(std::memory_order_acquire)) {
        return;
    }

    uint64_t min_interval_us = 0;
    const bool use_freq = (this->publish_frequency > 0.f);
    if (use_freq) {
        const double period_s =
            std::max(0.0, static_cast<double>(1.f / this->publish_frequency + this->publish_duration));
        min_interval_us = static_cast<uint64_t>(1.0e6 * period_s);
    }

    const bool should_print = this->printMessages.load(std::memory_order_relaxed);

    for (size_t i = 0; i < RBs.size(); ++i) {
        const unsigned int unpub = RBs[i].getNumUnpublishedSamples();
        if (unpub == 0) {
            continue;
        }
        const bool divisorReady = (this->publish_every > 0) && (unpub >= this->publish_every);
        bool frequencyReady = false;
        if (use_freq) {
            const uint64_t latest = RBs[i].getLatestSampleTime();
            const uint64_t last_pub = RBs[i].getLastPublishedSampleTime();
            frequencyReady =
                (last_pub == 0) || (latest < last_pub) || ((latest - last_pub) >= min_interval_us);
        }

        if (divisorReady || frequencyReady) {
            pose_t pose = RBs[i].getPoseIn(this->csys, this->true_north_rad);
            twist_t twist = RBs[i].getTwistIn(this->csys, this->true_north_rad);
            if (!is_valid_pose(pose) || !is_valid_twist(twist)) {
                continue;
            }
            this->current_sample_timing = RBs[i].getLatestSampleTiming();
            this->publish_data(static_cast<int>(i), pose, twist);
            if (should_print) {
                this->print_data(static_cast<int>(i), pose, twist);
            }
            RBs[i].setPublished();
        }
    }
}

void Agent::print_data(int idx, pose_t &pose, twist_t &twist)
{
    (void)idx;
    std::printf(
        "\t\tx\ty\tz\tqx\tqy\tqz\tqw\n"
        "Published: \t%+3.3f\t%+3.3f\t%+3.3f\t%+3.3f\t%+3.3f\t%+3.3f\t%+3.3f\n"
        "\t\tvx\tvy\tvz\twx\twy\twz\n"
        "Published: \t%+3.3f\t%+3.3f\t%+3.3f\t%+3.3f\t%+3.3f\t%+3.3f\n\n",
        pose.x, pose.y, pose.z, pose.qx, pose.qy, pose.qz, pose.qw,
        twist.vx, twist.vy, twist.vz, twist.wx, twist.wy, twist.wz);
}

bool Agent::publish_data(int idx, pose_t &pose, twist_t &twist)
{
    (void)idx;
    (void)pose;
    (void)twist;
    return false;
}

void Agent::pre_start()
{
    this->initialized.store(true, std::memory_order_release);
}

void Agent::post_start()
{
}

void Agent::request_stop()
{
}

void Agent::add_extra_po(po::options_description &desc)
{
    (void)desc;
}

void Agent::parse_extra_po(const po::variables_map &vm)
{
    (void)vm;
}

