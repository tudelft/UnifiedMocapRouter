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

#ifndef H_UNIFIED_OPTITRACK_ROUTER
#define H_UNIFIED_OPTITRACK_ROUTER

#include <string>
#include <thread>
#include <vector>

#include "program_options.hpp"
#include "mocap.hpp"
#include "agent.hpp"
#include "pose_calculations.hpp"

class UnifiedMocapRouter
{
private:
    Mocap *mocap{nullptr};
    Agent *agent{nullptr};
    bool quiet{false};
    float publish_frequency{0.f};
    unsigned int publish_div{0};

    std::vector<unsigned int> streaming_ids;
    std::vector<std::string> streaming_names;
    std::vector<std::string> craft_nose_strings;

    void banner();
    void add_base_po();
    bool parse_base_po(int argc, char const *argv[]);

    std::thread keyThread;

    void keystroke_loop();

public:
    UnifiedMocapRouter(Mocap *mocap, Agent *agent);
    UnifiedMocapRouter(const UnifiedMocapRouter &other) = delete;
    UnifiedMocapRouter &operator=(const UnifiedMocapRouter &other) = delete;
    ~UnifiedMocapRouter();

    /* Function that needs to be called after creating
     * this object, to start everything. Returns process exit status. */
    int start(int argc, char const *argv[]);

    po::options_description desc;
    po::variables_map vm;
};

#endif // H_UNIFIED_OPTITRACK_ROUTER