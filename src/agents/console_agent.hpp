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

#ifndef CONSOLE_AGENT_HPP
#define CONSOLE_AGENT_HPP

#include "agent.hpp"

#include <iostream>

class ConsoleAgent : public Agent
{
public:
    ConsoleAgent()
    {
        this->name = "console";
    }

    ~ConsoleAgent() override = default;

    void banner() override
    {
        std::cout << R"(
##   ___                  _      ##
##  / __|___ _ _  ___ ___| |___  ##
## | (__/ _ \ ' \(_-</ _ \ / -_) ##
##  \___\___/_||_/__/\___/_\___| ##
###################################)" << std::endl;
    }

private:
    void add_extra_po(po::options_description &desc) override
    {
        (void)desc;
    }

    void parse_extra_po(const po::variables_map &vm) override
    {
        (void)vm;
    }

    void pre_start() override
    {
        this->initialized.store(true, std::memory_order_release);
    }

    bool publish_data(int idx, pose_t &pose, twist_t &twist) override
    {
        (void)idx;
        (void)pose;
        (void)twist;
        return true;
    }
};

#endif // ifndef CONSOLE_AGENT_HPP
