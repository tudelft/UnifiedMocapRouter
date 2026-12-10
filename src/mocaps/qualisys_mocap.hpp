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

#ifndef H_QUALISYS_MOCAP
#define H_QUALISYS_MOCAP

#include <atomic>
#include <cmath>
#include <cstring>
#include <iostream>
#include <thread>
#include <unistd.h>
#include <vector>

#include "RTPacket.h"
#include "RTProtocol.h"

#include "pose_calculations.hpp"

enum QualisysType {
    Error = 0,
    Command,
    XML,
    Data,
    NoMoreData,
    C3Cfile,
    Event,
    Discover,
    QTMfile
};

enum QualisysComponent {
    _6D = 5
};

// todo: gcc packing?
typedef struct qualisys_header_s {
    unsigned int Size;
    unsigned int Type;
} qualisys_header_t;

typedef struct qualisys_packet_s {
    qualisys_header_t header;
    char* data;
} qualisys_packet_t;

// udp streaming packet header
typedef struct qualisys_data_header_s {
    unsigned int Size;
    unsigned int Type;
    unsigned long long MarkerTimestamp;
    unsigned int MarkerFrameNumber;
    unsigned int ComponentCount;
} qualisys_data_header_t;

// 6DOF components
typedef struct qualisys_6dof_header_s {
    unsigned int ComponentSize;
    unsigned int ComponentType;
    unsigned int BodyCount;
    unsigned short dropRate;
    unsigned short outOfSyncRate;
} qualisys_6dof_header_t;

typedef struct qualisys_6dof_body_s {
    float x;  // position
    float y;
    float z;
    float r00; // rotation matrix
    float r01;
    float r02;
    float r10;
    float r11;
    float r12;
    float r20;
    float r21;
    float r22;
} qualisys_6dof_body_t;



class QualisysMocap : public Mocap
{
private:
    std::string server_addr;
    unsigned short int base_port{22222};
    unsigned short int stream_port{12345};
    ArenaDirection long_edge{ArenaDirection::RIGHT};

    bool bigEndian{false};
    bool connected{false};
    CRTProtocol rtProtocol;
    time_sync::MinDelayClockSync clock_sync{4000000ULL}; // 4 ms default QTM solve+wire floor

    std::thread receiverThread;
    std::atomic<bool> shouldStop{false};

public:
    QualisysMocap()
    {
        this->name = "qualisys";
    }

    ~QualisysMocap() override
    {
        this->shouldStop.store(true, std::memory_order_release);
        if (this->receiverThread.joinable()) {
            this->receiverThread.join();
        }
        if (this->connected) {
            this->rtProtocol.StopCapture();
            this->rtProtocol.Disconnect();
            this->connected = false;
        }
    }

    void banner() override
    {
        // ASCII art generator https://patorjk.com/software/taag/#p=display&f=Small&t=Console%20
        std::cout<< R"(
##   ___            _ _             ##
##  / _ \ _  _ __ _| (_)____  _ ___ ##
## | (_) | || / _` | | (_-< || (_-< ##
##  \__\_\\_,_\__,_|_|_/__/\_, /__/ ##
##                         |__/     ##
######################################)";
    }

    void add_extra_po(po::options_description &desc) override
    {
        desc.add_options()
            ("mocap_ip", po::value<std::string>(), "QTM IP.")
            ("mocap_base_port", po::value<unsigned short int>(), "QTM TCP base port.")
            ("mocap_stream_port", po::value<unsigned short int>(), "Arbitrary UDP port 1024-65535 for streaming.")
            ("mocap_proc_delay_ms", po::value<float>(), "Estimated QTM camera-to-network baseline processing delay in ms (default 4.0).")
            ("long_edge,l", po::value<std::string>(), "direction of long edge during Motive ground-plane calibration [right, far, left, near]")
            ;
    }

    void parse_extra_po(const po::variables_map &vm) override
    {
        if (vm.count("mocap_ip")) {
            std::string val = vm["mocap_ip"].as<std::string>();
            std::cout << "QTM server ip " << val << std::endl;
            this->server_addr = std::move(val);
        } else {
            throw RouterError("No QTM server ip passed");
        }

        if (vm.count("mocap_base_port")) {
            const unsigned short int val = vm["mocap_base_port"].as<unsigned short int>();
            std::cout << "Connecting to QTM using TCP base port " << val << std::endl;
            this->base_port = val;
        } else {
            std::cout << "No QTM TCP port given. Assume 22222" << std::endl;
            this->base_port = 22222;
        }

        if (vm.count("mocap_stream_port")) {
            const unsigned short int val = vm["mocap_stream_port"].as<unsigned short int>();
            std::cout << "Telling QTM to stream on UDP port " << val << std::endl;
            this->stream_port = val;
        } else {
            std::cout << "No QTM udp port given. Assume 12345" << std::endl;
            this->stream_port = 12345;
        }

        if (vm.count("mocap_proc_delay_ms")) {
            const float delay_ms = vm["mocap_proc_delay_ms"].as<float>();
            if (!std::isfinite(delay_ms) || delay_ms < 0.f || delay_ms > 500.f) {
                throw RouterError("mocap_proc_delay_ms must be between 0 and 500 ms");
            }
            this->clock_sync.set_base_delay_ns(static_cast<uint64_t>(delay_ms * 1.0e6f));
        }

        if (vm.count("long_edge")) {
            std::string le = vm["long_edge"].as<std::string>();
            po::to_lower(le);

            if (le == "right") {
                this->long_edge = ArenaDirection::RIGHT;
            } else if (le == "far") {
                this->long_edge = ArenaDirection::FAR;
            } else if (le == "left") {
                this->long_edge = ArenaDirection::LEFT;
            } else if (le == "near") {
                this->long_edge = ArenaDirection::NEAR;
            } else {
                throw RouterError("Long Edge Direction " + le + " not defined. Exiting");
            }
            std::cout << "Long Edge direction set to " << this->long_edge << std::endl;
        } else {
            std::cout << "Long Edge direction not set, defaulting to "
                      << this->long_edge << std::endl;
        }
    }

    int connect() override
    {
        constexpr int majorVersion = 1;
        constexpr int minorVersion = 24;
        if (!this->rtProtocol.Connect(this->server_addr.c_str(), this->base_port, &this->stream_port, majorVersion, minorVersion, this->bigEndian)) {
            throw RouterError(std::string("rtProtocol.Connect: ") + this->rtProtocol.GetErrorString());
        }
        this->connected = true;

        bool data_available = false;
        if (!this->rtProtocol.Read6DOFSettings(data_available)) {
            throw RouterError("Error in Qualisys Read6DOFSettings");
        }

        if (!this->rtProtocol.StreamFrames(CRTProtocol::RateFrequencyDivisor, 1, this->stream_port, nullptr, CRTProtocol::cComponent6d)) {
            throw RouterError(std::string("rtProtocol.StreamFrames: ") + this->rtProtocol.GetErrorString());
        }

        this->receiverThread = std::thread(&QualisysMocap::data_handler, this);
        return 0;
    }

    void data_handler()
    {
        while (!this->shouldStop.load(std::memory_order_acquire) && !lifecycle::shutdown_requested()) {
            if (!this->agent) {
                break;
            }
            bool anyTracked = false;

            CRTPacket::EPacketType packetType;
            // Bounded 100 ms receive timeout so shutdown never blocks indefinitely if QTM pauses
            if (rtProtocol.Receive(packetType, true, 100000) == CNetwork::ResponseType::success) {
                if (packetType == CRTPacket::PacketData) {
                    const uint64_t rx_steady_ns = time_sync::steady_now_ns();
                    float fX = 0.f, fY = 0.f, fZ = 0.f;
                    float rmatVec[9] = {};

                    CRTPacket *rtPacket = rtProtocol.GetRTPacket();
                    if (!rtPacket) {
                        continue;
                    }
                    const uint64_t markerTimeUs = rtPacket->GetTimeStamp();
                    const time_sync::SampleTiming frame_timing =
                        this->clock_sync.estimate(markerTimeUs, rx_steady_ns);
                    const double age_s =
                        (rx_steady_ns > frame_timing.exposureSteadyNs)
                            ? (static_cast<double>(rx_steady_ns - frame_timing.exposureSteadyNs) * 1.0e-9)
                            : 0.0;
                    this->agent->set_time_offset(static_cast<float>(age_s));

                    for (unsigned int i = 0; i < rtPacket->Get6DOFBodyCount(); i++) {
                        if (rtPacket->Get6DOFBody(i, fX, fY, fZ, rmatVec)) {
                            const char *pTmpStr = rtProtocol.Get6DOFBodyName(i);
                            if (!pTmpStr) {
                                continue;
                            }

                            RigidBody *theRb = nullptr;
                            for (auto &rb : this->RBs) {
                                if (std::strcmp(pTmpStr, rb.streaming_name.c_str()) == 0) {
                                    theRb = &rb;
                                    break;
                                }
                            }

                            if (!theRb || std::isnan(fX) || std::isnan(fY) || std::isnan(fZ)) {
                                continue;
                            }

                            anyTracked = true;

                            quaternion_t quat{};
                            rotationMatrix_t rotM = {{
                                {rmatVec[0], rmatVec[3], rmatVec[6]},
                                {rmatVec[1], rmatVec[4], rmatVec[7]},
                                {rmatVec[2], rmatVec[5], rmatVec[8]}
                            }};

                            quaternion_of_rotationMatrix(&quat, &rotM);

                            pose_t newPoseENU_longEdgeEast = {
                                markerTimeUs,
                                1e-3f * fX, 1e-3f * fY, 1e-3f * fZ,
                                quat.x, quat.y, quat.z, quat.w
                            };

                            pose_t newPoseENU_northFarSide = newPoseENU_longEdgeEast;

                            switch (this->long_edge) {
                                case ArenaDirection::RIGHT:
                                case ArenaDirection::TRUE_NORTH:
                                    break;
                                case ArenaDirection::FAR:
                                    newPoseENU_northFarSide.y = newPoseENU_longEdgeEast.x;
                                    newPoseENU_northFarSide.x = -newPoseENU_longEdgeEast.y;
                                    newPoseENU_northFarSide.qy = newPoseENU_longEdgeEast.qx;
                                    newPoseENU_northFarSide.qx = -newPoseENU_longEdgeEast.qy;
                                    break;
                                case ArenaDirection::LEFT:
                                    newPoseENU_northFarSide.y = -newPoseENU_longEdgeEast.y;
                                    newPoseENU_northFarSide.x = -newPoseENU_longEdgeEast.x;
                                    newPoseENU_northFarSide.qy = -newPoseENU_longEdgeEast.qy;
                                    newPoseENU_northFarSide.qx = -newPoseENU_longEdgeEast.qx;
                                    break;
                                case ArenaDirection::NEAR:
                                    newPoseENU_northFarSide.y = -newPoseENU_longEdgeEast.x;
                                    newPoseENU_northFarSide.x = newPoseENU_longEdgeEast.y;
                                    newPoseENU_northFarSide.qy = -newPoseENU_longEdgeEast.qx;
                                    newPoseENU_northFarSide.qx = newPoseENU_longEdgeEast.qy;
                                    break;
                            }

                            theRb->setNewPoseENU_NorthFarSide(newPoseENU_northFarSide, frame_timing);
                        }
                    }

                    if (this->agent->printMessages.load(std::memory_order_relaxed) && !anyTracked) {
                        std::cout << "Received QTM RT data for " << rtPacket->Get6DOFBodyCount()
                                  << " 6DOF rigid bodies for host time: " << markerTimeUs
                                  << "us, but none are tracked" << std::endl;
                    }

                    if (anyTracked) {
                        this->agent->new_data_available(this->RBs);
                    }
                }
            }
        }
    }
};
#endif // H_QUALISYS_MOCAP