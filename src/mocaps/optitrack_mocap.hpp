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

#ifndef H_OPTITRACK_MOCAP
#define H_OPTITRACK_MOCAP

#include <cinttypes>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include <NatNetTypes.h>
#include <NatNetCAPI.h>
#include <NatNetClient.h>
#include <NatNetRequests.h>

enum UpAxis { NOTDETECTED = -1, X = 0, Y, Z };

inline std::ostream &operator<<(std::ostream &lhs, ErrorCode e)
{
    switch (e) {
    case ErrorCode_OK: lhs << "OK"; break;
    case ErrorCode_Internal: lhs << "Internal"; break;
    case ErrorCode_External: lhs << "External"; break;
    case ErrorCode_Network: lhs << "Network"; break;
    case ErrorCode_Other: lhs << "Other"; break;
    case ErrorCode_InvalidArgument: lhs << "InvalidArgument"; break;
    case ErrorCode_InvalidOperation: lhs << "InvalidOperation"; break;
    case ErrorCode_InvalidSize: lhs << "InvalidSize"; break;
    default: lhs << "Unknown(" << static_cast<int>(e) << ")"; break;
    }
    return lhs;
}

inline std::ostream &operator<<(std::ostream &lhs, UpAxis e)
{
    switch (e) {
    case NOTDETECTED: lhs << "NOTDETECTED"; break;
    case X: lhs << "X"; break;
    case Y: lhs << "Y"; break;
    case Z: lhs << "Z"; break;
    }
    return lhs;
}

inline void NATNET_CALLCONV DataHandler(sFrameOfMocapData *data, void *pUserData);

class OptiTrackMocap : public Mocap
{
public:
    OptiTrackMocap()
    {
        this->name = "optitrack";
    }

    ~OptiTrackMocap() override
    {
        if (this->pClient) {
            this->pClient->SetFrameReceivedCallback(nullptr, nullptr);
            this->pClient->Disconnect();
            this->pClient.reset();
        }
    }

    void banner() override
    {
        // ASCII art generator https://patorjk.com/software/taag/#p=display&f=Small&t=Console%20
        std::cout << R"(
##   ___       _   _ _____            _    ##
##  / _ \ _ __| |_(_)_   _| _ __ _ __| |__ ##
## | (_) | '_ \  _| | | || '_/ _` / _| / / ##
##  \___/| .__/\__|_| |_||_| \__,_\__|_\_\ ##
##       |_|                               ##
#############################################)";
    }

    void add_extra_po(po::options_description &desc) override
    {
        // add extra commandlien options if you need to.
        // avoid those already used in UnifiedMocapRouter::read_po()
        //desc.add_options()
        //    ("dontmindme,d", po::value<std::string>(), "Optimal extra argument for demonstration purposes")
        //    ("listofint,i", po::value<std::vector<unsigned int>>()->multitoken(), "Optional list of values for demonstration purposes")
        //;
        desc.add_options()
            ("long_edge,l", po::value<std::string>(), "direction of long edge during Motive ground-plane calibration [right, far, left, near]")
        ;
    }

    void parse_extra_po(const po::variables_map &vm) override
    {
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
        ErrorCode ret;

        static constexpr unsigned int DISCOVERY_TIMEOUT = 1000;
        static constexpr unsigned int MAX_DISCOVERY = 10;
        std::cout<<std::endl<<"Discovering NatNet servers (timeout " << DISCOVERY_TIMEOUT << "ms)... ";

        int n = 1;
        sNatNetDiscoveredServer availableServers[MAX_DISCOVERY]; // just support one for now
        ret = NatNet_BroadcastServerDiscovery(availableServers, &n, DISCOVERY_TIMEOUT);
        if ((ret != ErrorCode_OK) || (n == 0)) {
            if (ret != ErrorCode_OK)
                std::cout << "Failed with Error code " << ret << std::endl;
            else {
                std::cout << "Failed: No servers found" << std::endl;
                ret = ErrorCode_Network;
            }

            std::cout<<std::endl<<"Troubleshooting: " << std::endl;
            std::cout<<"1. Verify connected to Motive network" << std::endl;
            std::cout<<"2. Verify that 'interface' is NOT set to 'loopback' in Motive 'Data Streaming Pane'" << std::endl;
            return ret;

        } else if (n > 1) {
            std::cout << "Failed: more than 1 server found:" << std::endl;
            for (int i = 0; i < static_cast<int>(MAX_DISCOVERY) && i < n; i++) {
                std::cout << availableServers[i].serverAddress << std::endl;
            }
            std::cout << "Make sure you are connected by ethernet OR wi-fi, but not both" << std::endl;
            return ErrorCode_Network;
        }

        std::cout << "Successful!" << std::endl;

        this->connectParams = {};
        this->connectParams.connectionType =
            availableServers[0].serverDescription.ConnectionMulticast ? ConnectionType_Multicast : ConnectionType_Unicast;
        this->connectParams.serverCommandPort = availableServers[0].serverCommandPort;
        this->connectParams.serverDataPort = availableServers[0].serverDescription.ConnectionDataPort;
        this->connectParams.serverAddress = availableServers[0].serverAddress;
        this->connectParams.localAddress = availableServers[0].localAddress;

        char mcastBuf[kNatNetIpv4AddrStrLenMax];
        std::snprintf(
            mcastBuf, sizeof(mcastBuf),
            "%" PRIu8 ".%" PRIu8 ".%" PRIu8 ".%" PRIu8,
            availableServers[0].serverDescription.ConnectionMulticastAddress[0],
            availableServers[0].serverDescription.ConnectionMulticastAddress[1],
            availableServers[0].serverDescription.ConnectionMulticastAddress[2],
            availableServers[0].serverDescription.ConnectionMulticastAddress[3]
        );
        this->multicastAddress = mcastBuf;
        this->connectParams.multicastAddress = this->multicastAddress.c_str();

        if (!this->pClient) {
            this->pClient = std::make_unique<NatNetClient>();
        }

        std::cout << std::endl << "Attempting connection to " << this->connectParams.serverAddress << "... ";
        ret = this->pClient->Connect(this->connectParams);
        if (ret == ErrorCode_OK) {
            std::cout << "Successful!" << std::endl;
        } else {
            std::cout << "Failed with unknown error code " << ret << std::endl;
            return ret;
        }

        void *response = nullptr;
        int nBytes = 0;

        // detect host clock settings (for accurate time calcs and version detection)
        std::cout << "Detecting Server Configuration.. ";
        std::memset(&(this->serverConfig), 0, sizeof(this->serverConfig));
        ret = this->pClient->GetServerDescription(&(this->serverConfig));
        if (ret == ErrorCode_OK) {
            std::cout << "Done" << std::endl;
        } else {
            std::cout << "Error code " << ret << std::endl;
            return ret;
        }

        // abort if unsupported NatNetVersion
        if (this->serverConfig.NatNetVersion[0] < 3) {
            std::cout << "ERROR: NatNet Version < 3 detected. Use Motive 2.x or newer"
                      << std::endl;
            return ErrorCode::ErrorCode_External;
        }

        // detect up axis
        std::cout << "Detecting up axis... ";
        ret = this->pClient->SendMessageAndWait("GetProperty,,Up Axis", &response, &nBytes);
        if (ret == ErrorCode_OK && response != nullptr && nBytes > 0) {
            const int axis_val = static_cast<const char *>(response)[0] - '0';
            if (axis_val >= 0 && axis_val <= 2) {
                this->up_axis = static_cast<UpAxis>(axis_val);
            } else {
                this->up_axis = UpAxis::NOTDETECTED;
            }
            std::cout << this->up_axis << std::endl;
        } else {
            std::cout << "Error code " << ret << std::endl;
            return ret;
        }

        ret = this->pClient->SetFrameReceivedCallback( DataHandler, this );
        if (ret != ErrorCode_OK) {
            std::cout << "Registering frame received callback failed with Error Code " << ret << std::endl;
            return ret;
        }

        // inform user
        std::cout << std::endl << "INFO: if you see this message but you still don't receive messages, check:" << std::endl;
        std::cout << "1. Rigid body streaming id(s) are correct" << std::endl;
        std::cout << "2. Rigid body(s) are selected in Motive" << std::endl;
        std::cout << "3. 'Multicast' is selected in 'Data Streaming Pane' in Motive" << std::endl;
        std::cout << "4. If you're running a VM, consider using 'bridge' network or pass through a USB-Ethernet adaptor." << std::endl;

        return ErrorCode_OK;
    }

    void set_time_offset(uint64_t cam_time) override
    {
        if (this->agent && this->pClient) {
            this->agent->set_time_offset(
                static_cast<float>(this->pClient->SecondsSinceHostTimestamp(cam_time)));
        }
    }

    void data_handler(sFrameOfMocapData *data)
    {
        if (!data || !this->agent || lifecycle::shutdown_requested()) {
            return;
        }
        const uint64_t rx_steady_ns = time_sync::steady_now_ns();
        const double clk_hz = static_cast<double>(this->serverConfig.HighResClockFrequency);
        const uint64_t timeAtExpoUs =
            (clk_hz > 0.0) ? static_cast<uint64_t>(data->CameraMidExposureTimestamp / (clk_hz * 1e-6)) : 0ULL;

        // Bit 2 of params: 0 = Live mode, 1 = Edit/Replay (.tak) mode
        const bool is_live_mode = (data->params & 0x04) == 0;
        time_sync::SampleTiming frame_timing{};
        if (is_live_mode && this->pClient) {
            const double age_s = this->pClient->SecondsSinceHostTimestamp(data->CameraMidExposureTimestamp);
            if (std::isfinite(age_s) && age_s >= 0.0 && age_s <= 1.0) {
                const uint64_t age_ns = static_cast<uint64_t>(age_s * 1.0e9);
                const uint64_t exp_ns = (rx_steady_ns > age_ns) ? (rx_steady_ns - age_ns) : 1ULL;
                frame_timing = time_sync::SampleTiming{exp_ns, true};
                this->agent->set_time_offset(static_cast<float>(age_s));
            }
        }
        if (!frame_timing.valid) {
            frame_timing = this->fallback_clock_sync.estimate(timeAtExpoUs, rx_steady_ns);
            const double age_s =
                (rx_steady_ns > frame_timing.exposureSteadyNs)
                    ? (static_cast<double>(rx_steady_ns - frame_timing.exposureSteadyNs) * 1.0e-9)
                    : 0.0;
            this->agent->set_time_offset(static_cast<float>(age_s));
        }

        // loop over bodies in frame and process the ones we listen to
        bool anyTracked = false;
	    for (int i=0; i < data->nRigidBodies; i++) {
            unsigned int rb_id = data->RigidBodies[i].ID;

            RigidBody* theRb = nullptr;
            for (auto& rb : this->RBs) {
                if (rb.streaming_id == rb_id) {
                    theRb = &rb;
                    break;
                }
            }

            if (!theRb) {
                continue; // untracked by us
            }

            bool bTrackingValid = data->RigidBodies[i].params & 0x01;
            if (!bTrackingValid)
                continue;

            anyTracked = true;

            pose_t newPose {
                timeAtExpoUs,
                data->RigidBodies[i].x,
                data->RigidBodies[i].y,
                data->RigidBodies[i].z,
                data->RigidBodies[i].qx,
                data->RigidBodies[i].qy,
                data->RigidBodies[i].qz,
                data->RigidBodies[i].qw,
            };
            if (!is_valid_pose(newPose)) {
                continue;
            }

            pose_t newPoseYUP = newPose;

            // TODO: convert!!!
            switch(this->up_axis)
            {
                case UpAxis::X:
                    // Transform from X-Up to Y-Up
                    newPoseYUP.x = -newPose.y;
                    newPoseYUP.y = newPose.x;
                    newPoseYUP.z = newPose.z;

                    newPoseYUP.qw = newPose.qw;
                    newPoseYUP.qx = -newPose.qy;
                    newPoseYUP.qy = newPose.qx;
                    newPoseYUP.qz = newPose.qz;
                    break;
                case UpAxis::Y:
                    // We do nothing because this is what we want to have
                    break;
                case UpAxis::Z:
                    // Transform from X-Up to Y-Up
                    newPoseYUP.x = newPose.x;
                    newPoseYUP.y = newPose.z;
                    newPoseYUP.z = -newPose.y;

                    newPoseYUP.qw = newPose.qw;
                    newPoseYUP.qx = newPose.qx;
                    newPoseYUP.qy = newPose.qz;
                    newPoseYUP.qz = -newPose.qy;
                    break;
                case UpAxis::NOTDETECTED:
                default:
                    std::cerr << "The up-axis is not detected. Aborting." << std::endl;
                    lifecycle::request_shutdown();
                    return;
            }

            // convert yup to ENU with east being the long edge of the calib triangle
            pose_t newPoseENU_longEdgeEast = {
                timeAtExpoUs,
                newPoseYUP.z, newPoseYUP.x, newPoseYUP.y,
                newPoseYUP.qz, newPoseYUP.qx, newPoseYUP.qy, newPoseYUP.qw,
            };

            pose_t newPoseENU_northFarSide = newPoseENU_longEdgeEast;

            switch (long_edge)
            {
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

        if (this->agent->printMessages.load(std::memory_order_relaxed) && !anyTracked) {
            std::cout << "Received NatNet data for " << data->nRigidBodies
                      << " rigid bodies for host time: " << timeAtExpoUs
                      << "us, but none are tracked" << std::endl;
        }

        if (anyTracked) {
            this->agent->new_data_available(this->RBs);
        }
    }

private:
    std::unique_ptr<NatNetClient> pClient;
    std::string multicastAddress;
    sNatNetClientConnectParams connectParams = {};
    sServerDescription serverConfig = {};
    UpAxis up_axis{UpAxis::NOTDETECTED};
    ArenaDirection long_edge{ArenaDirection::RIGHT};
    time_sync::MinDelayClockSync fallback_clock_sync{4000000ULL}; // 4 ms nominal camera+solve floor
};

inline void NATNET_CALLCONV DataHandler(sFrameOfMocapData *data, void *pUserData)
{
    if (!data || !pUserData) {
        return;
    }
    auto *that = static_cast<OptiTrackMocap *>(pUserData);
    that->data_handler(data);
}

#endif // H_OPTITRACK_MOCAP