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

#ifndef H_MOCAP
#define H_MOCAP

#include <cstdint>
#include <string>
#include <vector>

#include "lifecycle.hpp"
#include "program_options.hpp"
#include "pose_calculations.hpp"
#include "rigid_body.hpp"
#include "agent.hpp"

class Mocap
{
protected:
    Agent *agent{nullptr};
    std::vector<RigidBody> RBs;

public:
    Mocap() = default;
    Mocap(const Mocap &other) = delete;
    Mocap &operator=(const Mocap &other) = delete;
    virtual ~Mocap() = default;

    void enroll_agent(Agent *a) { this->agent = a; }
    void reserve_rigid_bodies(std::size_t count) { this->RBs.reserve(count); }
    void track_rigid_body(const RigidBody &rb) { this->RBs.push_back(rb); }

    std::string name; // Name of the mocap system printed in --quiet mode

    virtual void banner();

    // Extra Program Options
    virtual void add_extra_po(po::options_description &desc);
    virtual void parse_extra_po(const po::variables_map &vm);
    virtual int connect();

    virtual void set_time_offset(uint64_t cam_time);
};

#endif // H_MOCAP