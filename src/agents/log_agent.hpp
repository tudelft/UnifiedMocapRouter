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

#ifndef LOG_AGENT_HPP
#define LOG_AGENT_HPP

#include "agent.hpp"

#include <cerrno>
#include <cinttypes>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <vector>

enum LogType { CSV = 0 };

inline std::ostream &operator<<(std::ostream &lhs, LogType e)
{
    switch (e) {
    case CSV:
        lhs << "CSV";
        break;
    }
    return lhs;
}

class LogAgent : public Agent
{
public:
    LogAgent() : _logType{LogType::CSV}, _ioBuffer(65536)
    {
        this->name = "log";
    }

    ~LogAgent() override
    {
        if (_logFile.is_open()) {
            _logFile.flush();
            _logFile.close();
        }
    }

    void banner() override
    {
        std::cout << R"(
##  _               ##
## | |   ___  __ _  ##
## | |__/ _ \/ _` | ##
## |____\___/\__, | ##
##           |___/  ##
######################)" << std::endl;
    }

private:
    void add_extra_po(po::options_description &desc) override
    {
        desc.add_options()
            ("filename,o", po::value<std::string>(), "The filename to log to.")
            ("logtype,t", po::value<std::string>(), "Currently only 'csv' supported.")
        ;
    }

    void parse_extra_po(const po::variables_map &vm) override
    {
        if (vm.count("filename")) {
            this->_logFilename = vm["filename"].as<std::string>();
            std::cout << "Logfile set to " << this->_logFilename << std::endl;
        } else {
            throw RouterError("Logfile argument not passed");
        }

        if (vm.count("logtype")) {
            std::string val = vm["logtype"].as<std::string>();
            po::to_lower(val);

            if (val == "csv") {
                this->_logType = LogType::CSV;
            } else {
                throw RouterError("Unsupported logtype '" + val + "' (only 'csv' is supported)");
            }

            std::cout << "Logging type set to " << this->_logType << std::endl;
        } else {
            std::cout << "Logging type not passed, defaulting to "
                      << this->_logType << std::endl;
        }
    }

    void pre_start() override
    {
        _logFile.rdbuf()->pubsetbuf(_ioBuffer.data(), static_cast<std::streamsize>(_ioBuffer.size()));
        errno = 0;
        _logFile.open(_logFilename, std::ios::out | std::ios::trunc);
        if (!_logFile.is_open()) {
            throw RouterError("Failed to open logfile '" + _logFilename + "': " + std::strerror(errno));
        }

        _logFile << "timestamp[us],RBid,x[m],y[m],z[m],qx,qy,qz,qw,vx[m/s],vy[m/s],vz[m/s],wxbody[rad/s],wybody[rad/s],wzbody[rad/s]\n";
        _logFile.flush();
        this->initialized.store(true, std::memory_order_release);
    }

    bool publish_data(int idx, pose_t &pose, twist_t &twist) override
    {
        if (idx < 0 || static_cast<size_t>(idx) >= this->streaming_ids.size()) {
            return false;
        }
        char line[320];
        const int n = std::snprintf(
            line, sizeof(line),
            "%" PRIu64 ",%u,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g\n",
            pose.timeUs,
            this->streaming_ids[static_cast<size_t>(idx)],
            pose.x, pose.y, pose.z,
            pose.qx, pose.qy, pose.qz, pose.qw,
            twist.vx, twist.vy, twist.vz,
            twist.wx, twist.wy, twist.wz);
        if (n <= 0) {
            return false;
        }
        const std::size_t write_len =
            (static_cast<std::size_t>(n) < sizeof(line)) ? static_cast<std::size_t>(n) : (sizeof(line) - 1U);
        _logFile.write(line, static_cast<std::streamsize>(write_len));
        return static_cast<bool>(_logFile);
    }

private:
    LogType _logType;
    std::string _logFilename;
    std::vector<char> _ioBuffer;
    std::ofstream _logFile;
};

#endif // ifndef LOG_AGENT_HPP
