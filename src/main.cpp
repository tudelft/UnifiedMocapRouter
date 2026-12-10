// Copyright 2024 Till Blaha, Anton Bredenbeck (Delft University of Technology)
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

#include <cstdio>
#include <cstring>
#include <iostream>
#include <memory>
#include <strings.h>

#include "lifecycle.hpp"
#include "unified_mocap_router.hpp"
#include "version_info.hpp"
#include "mocap.hpp"
#include "agent.hpp"


#ifdef USE_MOCAP_TEST
    #include "test_mocap.hpp"
#endif

#ifdef USE_MOCAP_OPTITRACK
    #include "optitrack_mocap.hpp"
#endif

#ifdef USE_MOCAP_QUALISYS
    #include "qualisys_mocap.hpp"
#endif



#ifdef USE_AGENT_CONSOLE
    #include "console_agent.hpp"
#endif

#ifdef USE_AGENT_IVY
    #include "ivy_agent.hpp"
#endif

#ifdef USE_AGENT_UDP
    #include "udp_agent.hpp"
#endif

#ifdef USE_AGENT_MAVLINK
    #include "mavlink_agent.hpp"
#endif

#ifdef USE_AGENT_LOG
    #include "log_agent.hpp"
#endif

#ifdef USE_AGENT_ROS2
    #include "ros2_agent.hpp"
    #include "rclcpp/rclcpp.hpp"
#endif

#ifdef USE_AGENT_ROS2PX4
    #include "ros2px4_agent.hpp"
    #include "rclcpp/rclcpp.hpp"
#endif

static void print_usage(char const *prog_name) {
    printf("%s\n", UMR_VERSION_STRING);
    printf("\nUsage: %s [-v|--version] | MOCAP AGENT [-h|--help] [options]\n\n", prog_name);
    printf("NOTE: Specify -v/--version for version info, or MOCAP and AGENT followed by -h/--help for agent options!\n\n");
    printf("Available MOCAPs: ");
#ifdef USE_MOCAP_TEST
    printf("test ");
#endif
#ifdef USE_MOCAP_OPTITRACK
    printf("optitrack ");
#endif
#ifdef USE_MOCAP_QUALISYS
    printf("qualisys ");
#endif
    printf("\n");

    printf("Available AGENTs: ");
#ifdef USE_AGENT_CONSOLE
    printf("console ");
#endif
#ifdef USE_AGENT_LOG
    printf("log ");
#endif
#ifdef USE_AGENT_IVY
    printf("ivy ");
#endif
#ifdef USE_AGENT_UDP
    printf("udp ");
#endif
#ifdef USE_AGENT_MAVLINK
    printf("mavlink ");
#endif
#ifdef USE_AGENT_ROS2
    printf("ros2 ");
#endif
#ifdef USE_AGENT_ROS2PX4
    printf("ros2px4 ");
#endif
    printf("\n\n");
}

static bool is_version_flag(const char *arg) noexcept
{
    return arg != nullptr && (std::strcmp(arg, "-v") == 0 || std::strcmp(arg, "--version") == 0);
}

int main(int argc, char const *argv[])
{
    if ((argc >= 2 && is_version_flag(argv[1])) || (argc == 3 && is_version_flag(argv[2]))) {
        std::cout << UMR_VERSION_STRING << std::endl;
        return 0;
    }

    if (argc < 3) {
        print_usage(argv[0]);
        return 1;
    }

    lifecycle::install_signal_handlers();

    bool ros2_initialized = false;
    int exit_code = 0;

    try {
        // Declare agent BEFORE mocap so mocap is destroyed FIRST (stopping any
        // background receive/callback threads before agent resources close).
        std::unique_ptr<Agent> agent;
        std::unique_ptr<Mocap> mocap;

#ifdef USE_MOCAP_TEST
        if (strcasecmp(argv[1], "test") == 0) {
            mocap = std::make_unique<TestMocap>();
        } else
#endif
#ifdef USE_MOCAP_OPTITRACK
        if (strcasecmp(argv[1], "optitrack") == 0) {
            mocap = std::make_unique<OptiTrackMocap>();
        } else
#endif
#ifdef USE_MOCAP_QUALISYS
        if (strcasecmp(argv[1], "qualisys") == 0) {
            mocap = std::make_unique<QualisysMocap>();
        } else
#endif
        {
            std::cout << "Support for Mocap '" << argv[1] << "' has not been compiled into the program. exiting." << std::endl;
            print_usage(argv[0]);
            lifecycle::cleanup();
            return 1;
        }

#ifdef USE_AGENT_CONSOLE
        if (strcasecmp(argv[2], "console") == 0) {
            agent = std::make_unique<ConsoleAgent>();
        } else
#endif
#ifdef USE_AGENT_IVY
        if (strcasecmp(argv[2], "ivy") == 0) {
            agent = std::make_unique<IvyAgent>();
        } else
#endif
#ifdef USE_AGENT_UDP
        if (strcasecmp(argv[2], "udp") == 0) {
            agent = std::make_unique<UdpAgent>();
        } else
#endif
#ifdef USE_AGENT_MAVLINK
        if (strcasecmp(argv[2], "mavlink") == 0) {
            agent = std::make_unique<MavlinkAgent>();
        } else
#endif
#ifdef USE_AGENT_LOG
        if (strcasecmp(argv[2], "log") == 0) {
            agent = std::make_unique<LogAgent>();
        } else
#endif
#ifdef USE_AGENT_ROS2
        if (strcasecmp(argv[2], "ros2") == 0) {
            rclcpp::InitOptions init_opts;
            init_opts.shutdown_on_signal(false);
            rclcpp::init(argc - 2, argv + 2, init_opts);
            lifecycle::install_signal_handlers();
            ros2_initialized = true;
            rclcpp::get_logger("rclcpp").set_level(rclcpp::Logger::Level::Error);
            agent = std::make_unique<ROS2Agent>();
        } else
#endif
#ifdef USE_AGENT_ROS2PX4
        if (strcasecmp(argv[2], "ros2px4") == 0) {
            rclcpp::InitOptions init_opts;
            init_opts.shutdown_on_signal(false);
            rclcpp::init(argc - 2, argv + 2, init_opts);
            lifecycle::install_signal_handlers();
            ros2_initialized = true;
            rclcpp::get_logger("rclcpp").set_level(rclcpp::Logger::Level::Error);
            agent = std::make_unique<ROS2PX4Agent>();
        } else
#endif
        {
            std::cout << "Support for agent '" << argv[2] << "' was not compiled into the program. exiting." << std::endl;
            print_usage(argv[0]);
            lifecycle::cleanup();
            return 1;
        }

        UnifiedMocapRouter router(mocap.get(), agent.get());
        exit_code = router.start(argc - 2, argv + 2);
    } catch (const RouterError &e) {
        if (e.what()[0] != '\0') {
            std::cerr << e.what() << std::endl;
        }
        exit_code = 1;
    } catch (const std::exception &e) {
        std::cerr << "Fatal error: " << e.what() << std::endl;
        exit_code = 1;
    }

#if defined(USE_AGENT_ROS2) || defined(USE_AGENT_ROS2PX4)
    if (ros2_initialized && rclcpp::ok()) {
        rclcpp::shutdown();
    }
#else
    (void)ros2_initialized;
#endif

    lifecycle::cleanup();
    return exit_code;
}
