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

#ifndef H_AGENT
#define H_AGENT

#include <atomic>
#include <string>
#include <vector>

#include "lifecycle.hpp"
#include "program_options.hpp"
#include "pose_calculations.hpp"
#include "rigid_body.hpp"
#include "time_sync.hpp"

class Agent
{
protected:
    unsigned int publish_every{0};
    float publish_frequency{0.f};
    float publish_duration{0.f};
    CoordinateSystem csys{CoordinateSystem::NED};
    float true_north_rad{0.f};
    std::atomic<float> time_offset{0.f};
    time_sync::SampleTiming current_sample_timing{};

    std::vector<unsigned int> streaming_ids;
    std::vector<std::string> streaming_names;

    std::atomic<bool> initialized{false};

public:
    std::atomic<bool> printMessages{false};

    Agent() = default;
    Agent(const Agent &other) = delete;
    Agent &operator=(const Agent &other) = delete;
    virtual ~Agent() = default;

    void set_publish_speed(unsigned int div, float freq);
    void set_csys(CoordinateSystem csys);
    void set_north(float true_north_rad);
    void set_time_offset(float offset);
    const time_sync::SampleTiming &currentSampleTiming() const noexcept { return current_sample_timing; }
    void new_data_available(std::vector<RigidBody> &RBs);
    void register_rigid_body(const RigidBody &RB);

    virtual void banner();
    std::string name; // Name of the agent printed in --quiet mode

    // Lifecycle hooks implemented by derived classes
    virtual void pre_start();
    virtual void post_start();
    virtual void request_stop();

    // Extra Program Options
    virtual void add_extra_po(po::options_description &desc);
    virtual void parse_extra_po(const po::variables_map &vm);

    // Publishing functions
    virtual void print_data(int idx, pose_t &pose, twist_t &twist);
    virtual bool publish_data(int idx, pose_t &pose, twist_t &twist);

    inline void togglePrintMessages() noexcept
    {
        bool prev = printMessages.load(std::memory_order_relaxed);
        while (!printMessages.compare_exchange_weak(prev, !prev, std::memory_order_relaxed)) {}
    }
};

#endif // H_AGENT