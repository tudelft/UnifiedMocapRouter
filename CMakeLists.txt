# Copyright 2024 Anton Bredenbeck, Till Blaha (Delft University of Technology)
#
# This program is free software: you can redistribute it and/or modify it
# under the terms of the GNU General Public License as published by the Free
# Software Foundation, either version 3 of the License, or (at your option)
# any later version.
#
# This program is distributed in the hope that it will be useful, but WITHOUT
# ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
# FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
# more details.
#
# You should have received a copy of the GNU General Public License along
# with this program. If not, see <https://www.gnu.org/licenses/>.

cmake_minimum_required(VERSION 3.14)

#%% Top-level project setup (must precede find_library / find_package so multiarch paths are initialized)
project(mocap-router LANGUAGES C CXX)

# Default to Release (-O3 -DNDEBUG) for single-config generators when unset
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Choose the type of build (Release, Debug, RelWithDebInfo)." FORCE)
endif()

# Extracted files get the time of extraction (CMake 3.24+); quiets newer CMake warnings
if(POLICY CMP0135)
    cmake_policy(SET CMP0135 NEW)
endif()

set(CMAKE_CXX_EXTENSIONS OFF)

#%% Supported MOCAPS & AGENTS (with automatic capability detection when set to "auto" or unset)

# ADD YOUR NEW MOCAP / AGENT TO THESE LISTS!
set(ALL_MOCAPS "optitrack;qualisys;test")
set(ALL_AGENTS "ivy;udp;mavlink;ros2;ros2px4;console;log")

set(MOCAPS "auto" CACHE STRING "Mocaps to build: 'auto', 'all', or list from [${ALL_MOCAPS}]")
set(AGENTS "auto" CACHE STRING "Agents to build: 'auto', 'all', or list from [${ALL_AGENTS}]")

# Normalize commas and whitespace so 'make AGENTS=console,ivy' and 'make AGENTS="console ivy"' work seamlessly
string(REPLACE "," ";" _MOCAPS_NORM "${MOCAPS}")
string(REPLACE " " ";" _MOCAPS_NORM "${_MOCAPS_NORM}")
list(REMOVE_ITEM _MOCAPS_NORM "")

string(REPLACE "," ";" _AGENTS_NORM "${AGENTS}")
string(REPLACE " " ";" _AGENTS_NORM "${_AGENTS_NORM}")
list(REMOVE_ITEM _AGENTS_NORM "")

# Determine NatNet vendor architecture directory (64-bit x86_64 or aarch64)
set(NATNET_ARCH "")
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|amd64|AMD64)$" AND CMAKE_SIZEOF_VOID_P EQUAL 8)
    set(NATNET_ARCH "x86_64")
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64|ARM64)$" AND CMAKE_SIZEOF_VOID_P EQUAL 8)
    set(NATNET_ARCH "arm")
endif()

# Resolve MOCAPS list
if(_MOCAPS_NORM STREQUAL "auto" OR "${_MOCAPS_NORM}" STREQUAL "")
    set(RESOLVED_MOCAPS "")
    if(NOT "${NATNET_ARCH}" STREQUAL "")
        list(APPEND RESOLVED_MOCAPS "optitrack")
    else()
        message(STATUS "[auto] Skipping mocap 'optitrack': no 64-bit NatNet SDK for '${CMAKE_SYSTEM_PROCESSOR}'")
    endif()
    list(APPEND RESOLVED_MOCAPS "qualisys" "test")
elseif(_MOCAPS_NORM STREQUAL "all")
    set(RESOLVED_MOCAPS ${ALL_MOCAPS})
else()
    set(RESOLVED_MOCAPS ${_MOCAPS_NORM})
endif()

foreach(x ${RESOLVED_MOCAPS})
    list(FIND ALL_MOCAPS "${x}" index)
    if(index EQUAL -1)
        message(FATAL_ERROR "Mocap '${x}' not in supported mocap list: ${ALL_MOCAPS}")
    endif()
endforeach()

# Probe optional agent dependencies so 'auto' mode enables everything available on this machine
find_library(IVY_LIB NAMES ivy)
find_path(IVY_INCLUDE_DIR NAMES Ivy/ivy.h)

# Resolve AGENTS list
if(_AGENTS_NORM STREQUAL "auto" OR "${_AGENTS_NORM}" STREQUAL "")
    set(RESOLVED_AGENTS "")

    if(IVY_LIB AND IVY_INCLUDE_DIR)
        list(APPEND RESOLVED_AGENTS "ivy")
    else()
        message(STATUS "[auto] Skipping agent 'ivy': ivy-c-dev not found")
    endif()

    list(APPEND RESOLVED_AGENTS "udp" "mavlink")

    find_package(ament_cmake QUIET)
    find_package(rclcpp QUIET)
    find_package(geometry_msgs QUIET)
    if(ament_cmake_FOUND AND rclcpp_FOUND AND geometry_msgs_FOUND)
        list(APPEND RESOLVED_AGENTS "ros2")
        find_package(rosidl_default_generators QUIET)
        if(rosidl_default_generators_FOUND)
            list(APPEND RESOLVED_AGENTS "ros2px4")
        else()
            message(STATUS "[auto] Skipping agent 'ros2px4': rosidl_default_generators not found")
        endif()
    else()
        message(STATUS "[auto] Skipping agents 'ros2' and 'ros2px4': ROS 2 environment not sourced")
    endif()

    list(APPEND RESOLVED_AGENTS "console" "log")
elseif(_AGENTS_NORM STREQUAL "all")
    set(RESOLVED_AGENTS ${ALL_AGENTS})
else()
    set(RESOLVED_AGENTS ${_AGENTS_NORM})
endif()

if(UMR_REQUIRE_ROS2 AND NOT "ros2" IN_LIST RESOLVED_AGENTS)
    message(FATAL_ERROR "ROS 2 build requested ('make ros2'), but rclcpp/geometry_msgs were not found in the sourced ROS 2 environment.")
endif()

foreach(x ${RESOLVED_AGENTS})
    list(FIND ALL_AGENTS "${x}" index)
    if(index EQUAL -1)
        message(FATAL_ERROR "Agent '${x}' not in supported agent list: ${ALL_AGENTS}")
    endif()
endforeach()

message(STATUS "Building MOCAPS: ${RESOLVED_MOCAPS}")
message(STATUS "Building AGENTS: ${RESOLVED_AGENTS}")
message(STATUS "Build type: ${CMAKE_BUILD_TYPE}")

#%% Sources, executable, and compile definitions

file(GLOB SOURCES "src/*.cpp" "src/agents/*.cpp" "src/common/*.cpp" "src/mocaps/*.cpp")
add_executable(mocap-router ${SOURCES})
target_compile_features(mocap-router PRIVATE cxx_std_14)

foreach(x ${RESOLVED_MOCAPS})
    string(TOUPPER "${x}" uppercase)
    target_compile_definitions(mocap-router PRIVATE "USE_MOCAP_${uppercase}")
endforeach()

foreach(x ${RESOLVED_AGENTS})
    string(TOUPPER "${x}" uppercase)
    target_compile_definitions(mocap-router PRIVATE "USE_AGENT_${uppercase}")
endforeach()

set(UMR_GENERATED_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated")
set(UMR_VERSION_HEADER "${UMR_GENERATED_DIR}/version_info.hpp")
add_custom_target(mocap_router_version ALL
    COMMAND "${CMAKE_COMMAND}"
        "-DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}"
        "-DOUTPUT_FILE=${UMR_VERSION_HEADER}"
        -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/GenerateVersion.cmake"
    BYPRODUCTS "${UMR_VERSION_HEADER}"
    COMMENT "Checking UnifiedMocapRouter git version"
    VERBATIM
)
add_dependencies(mocap-router mocap_router_version)

target_include_directories(mocap-router PRIVATE "${UMR_GENERATED_DIR}" include src/agents src/mocaps scripts)

if(MSVC)
    target_compile_options(mocap-router PRIVATE /W4)
else()
    target_compile_options(mocap-router PRIVATE -Wall -Wextra -Wpedantic)
endif()

set(UMR_BUILD_RPATHS "")

#%% Common external libraries (pthread)
find_package(Threads REQUIRED)
target_link_libraries(mocap-router Threads::Threads)

#%% Mocap vendor-specific libraries (100% offline-first via third_party/)

if("optitrack" IN_LIST RESOLVED_MOCAPS)
    if("${NATNET_ARCH}" STREQUAL "")
        message(FATAL_ERROR "OptiTrack NatNet SDK requires 64-bit x86_64 or aarch64 Linux (detected '${CMAKE_SYSTEM_PROCESSOR}')")
    endif()

    set(VENDORED_NATNET_DIR "${CMAKE_CURRENT_SOURCE_DIR}/third_party/natnet/${NATNET_ARCH}")
    if(EXISTS "${VENDORED_NATNET_DIR}/lib/libNatNet.so" AND EXISTS "${VENDORED_NATNET_DIR}/include/NatNetClient.h")
        set(NATNET_ROOT_DIR "${VENDORED_NATNET_DIR}")
        list(APPEND UMR_BUILD_RPATHS "\$ORIGIN/../third_party/natnet/${NATNET_ARCH}/lib")
    else()
        include(FetchContent)
        set(NATNET_SDK_URL "https://s3.amazonaws.com/naturalpoint/software/NatNetSDKLinux/ubuntu/NatNet_SDK_4.1_ubuntu.tar")
        if(NATNET_ARCH STREQUAL "arm")
            set(NATNET_SDK_URL "https://s3.amazonaws.com/naturalpoint/software/NatNetSDKLinux/ubuntu_arm/NatNet_SDK_4.4_ubuntu_ARM.tar")
        endif()
        FetchContent_Declare(natnet_sdk_content URL ${NATNET_SDK_URL})
        FetchContent_MakeAvailable(natnet_sdk_content)
        set(NATNET_ROOT_DIR "${natnet_sdk_content_SOURCE_DIR}")
        list(APPEND UMR_BUILD_RPATHS "${NATNET_ROOT_DIR}/lib")
    endif()

    add_library(natnet_sdk SHARED IMPORTED)
    set_target_properties(natnet_sdk PROPERTIES IMPORTED_LOCATION "${NATNET_ROOT_DIR}/lib/libNatNet.so")
    target_include_directories(natnet_sdk SYSTEM INTERFACE "${NATNET_ROOT_DIR}/include")
    target_link_libraries(mocap-router natnet_sdk)
endif()

if("qualisys" IN_LIST RESOLVED_MOCAPS)
    set(VENDORED_QUALISYS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/third_party/qualisys_cpp_sdk")
    if(EXISTS "${VENDORED_QUALISYS_DIR}/RTProtocol.cpp")
        add_library(qualisys_cpp_sdk STATIC
            "${VENDORED_QUALISYS_DIR}/Markup.cpp"
            "${VENDORED_QUALISYS_DIR}/Network.cpp"
            "${VENDORED_QUALISYS_DIR}/RTPacket.cpp"
            "${VENDORED_QUALISYS_DIR}/RTProtocol.cpp"
        )
        target_compile_features(qualisys_cpp_sdk PUBLIC cxx_std_14)
        if(NOT MSVC)
            target_compile_options(qualisys_cpp_sdk PRIVATE -w)
        endif()
        target_include_directories(qualisys_cpp_sdk SYSTEM PUBLIC "${VENDORED_QUALISYS_DIR}")
        target_link_libraries(mocap-router qualisys_cpp_sdk)
    else()
        include(ExternalProject)
        set(QUALISYS_INSTALL_DIR "${CMAKE_BINARY_DIR}/qualisys_install")
        ExternalProject_Add(qualisys_cpp_sdk_ext
            GIT_REPOSITORY https://github.com/qualisys/qualisys_cpp_sdk/
            GIT_TAG rt_protocol_1.25
            CMAKE_ARGS
                "-DCMAKE_INSTALL_PREFIX=${QUALISYS_INSTALL_DIR}"
                -DCMAKE_INSTALL_LIBDIR=lib
                -DCMAKE_BUILD_TYPE=Release
                -DCMAKE_POLICY_VERSION_MINIMUM=3.5
            BUILD_BYPRODUCTS "${QUALISYS_INSTALL_DIR}/lib/libqualisys_cpp_sdk.a"
        )
        add_dependencies(mocap-router qualisys_cpp_sdk_ext)
        file(MAKE_DIRECTORY "${QUALISYS_INSTALL_DIR}/include/qualisys_cpp_sdk")
        target_include_directories(mocap-router SYSTEM PUBLIC "${QUALISYS_INSTALL_DIR}/include/qualisys_cpp_sdk")
        target_link_libraries(mocap-router "${QUALISYS_INSTALL_DIR}/lib/libqualisys_cpp_sdk.a")
    endif()
endif()

#%% Agent-specific libraries (100% offline-first via third_party/)

if("ivy" IN_LIST RESOLVED_AGENTS)
    if(NOT IVY_LIB OR NOT IVY_INCLUDE_DIR)
        message(FATAL_ERROR "Agent 'ivy' requested, but ivy-c-dev was not found (Ubuntu: sudo add-apt-repository ppa:paparazzi-uav/ppa && sudo apt install ivy-c-dev)")
    endif()
    target_include_directories(mocap-router SYSTEM PRIVATE "${IVY_INCLUDE_DIR}")
    target_link_libraries(mocap-router "${IVY_LIB}")
endif()

if("mavlink" IN_LIST RESOLVED_AGENTS)
    if(NOT MSVC)
        target_compile_options(mocap-router PRIVATE "-Wno-address-of-packed-member")
    endif()
    if(DEFINED MAVLINK_INCLUDE_DIR AND EXISTS "${MAVLINK_INCLUDE_DIR}/mavlink/common/mavlink.h")
        message(STATUS "Using MAVLINK_INCLUDE_DIR: ${MAVLINK_INCLUDE_DIR}")
        target_include_directories(mocap-router SYSTEM PUBLIC "${MAVLINK_INCLUDE_DIR}")
    elseif(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/third_party/mavlink/mavlink/common/mavlink.h")
        target_include_directories(mocap-router SYSTEM PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/third_party/mavlink")
    elseif(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../../../var/include/mavlink/common/mavlink.h")
        target_include_directories(mocap-router SYSTEM PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/../../../var/include")
    else()
        find_package(Python3 COMPONENTS Interpreter REQUIRED)
        if(Python3_VERSION VERSION_LESS "3.10")
            set(MAVLINK_GIT_TAG "23eb98ca00032a7edc8b6ff1eb8914ec27c7b268")
        else()
            set(MAVLINK_GIT_TAG "12c898d88ce18d24e8caf6338596e98c5005bc97")
        endif()
        include(ExternalProject)
        set(MAVLINK_INSTALL_DIR "${CMAKE_BINARY_DIR}/mavlink_install")
        ExternalProject_Add(mavlink
            GIT_REPOSITORY https://github.com/mavlink/mavlink
            GIT_TAG "${MAVLINK_GIT_TAG}"
            CMAKE_ARGS
                "-DCMAKE_INSTALL_PREFIX=${MAVLINK_INSTALL_DIR}"
                -DMAVLINK_DIALECT=common
                -DMAVLINK_VERSION=2.0
                -DMAVLINK_ENABLE_CXX=OFF
        )
        add_dependencies(mocap-router mavlink)
        file(MAKE_DIRECTORY "${MAVLINK_INSTALL_DIR}/include")
        target_include_directories(mocap-router SYSTEM PUBLIC "${MAVLINK_INSTALL_DIR}/include")
    endif()
endif()

if("ros2" IN_LIST RESOLVED_AGENTS)
    find_package(ament_cmake REQUIRED)
    find_package(rclcpp REQUIRED)
    find_package(geometry_msgs REQUIRED)

    target_link_libraries(mocap-router rclcpp::rclcpp ${geometry_msgs_TARGETS})
endif()

if("ros2px4" IN_LIST RESOLVED_AGENTS)
    find_package(ament_cmake REQUIRED)
    find_package(rclcpp REQUIRED)
    target_link_libraries(mocap-router rclcpp::rclcpp)

    include(FetchContent)
    set(VENDORED_PX4_MSGS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/third_party/px4_msgs")
    if(EXISTS "${VENDORED_PX4_MSGS_DIR}/CMakeLists.txt")
        FetchContent_Declare(
            px4_msgs
            SOURCE_DIR "${VENDORED_PX4_MSGS_DIR}"
            CMAKE_ARGS
                -DBUILD_TESTING=OFF
                -DTHIRDPARTY=ON
                -DPYTHON_EXECUTABLE=""
                -DPYTHON_BINDINGS=OFF
        )
    else()
        FetchContent_Declare(
            px4_msgs
            GIT_REPOSITORY https://github.com/PX4/px4_msgs
            GIT_TAG release/1.15
            DOWNLOAD_COMMAND
                git clone --no-checkout --branch release/1.15 https://github.com/PX4/px4_msgs ${FETCHCONTENT_BASE_DIR}/px4_msgs-src &&
                git -C ${FETCHCONTENT_BASE_DIR}/px4_msgs-src checkout HEAD CMakeLists.txt package.xml msg/VehicleOdometry.msg msg/TimesyncStatus.msg
            CMAKE_ARGS
                -DBUILD_TESTING=OFF
                -DTHIRDPARTY=ON
                -DPYTHON_EXECUTABLE=""
                -DPYTHON_BINDINGS=OFF
        )
    endif()
    FetchContent_MakeAvailable(px4_msgs)
    add_dependencies(mocap-router px4_msgs)

    add_library(px4_msgs_typesupport SHARED IMPORTED)
    set_target_properties(px4_msgs_typesupport PROPERTIES IMPORTED_LOCATION
        "${CMAKE_BINARY_DIR}/_deps/px4_msgs-build/libpx4_msgs__rosidl_typesupport_cpp.so"
    )
    add_library(px4_msgs_fastrtps SHARED IMPORTED)
    set_target_properties(px4_msgs_fastrtps PROPERTIES IMPORTED_LOCATION
        "${CMAKE_BINARY_DIR}/_deps/px4_msgs-build/libpx4_msgs__rosidl_typesupport_fastrtps_cpp.so"
    )
    target_link_libraries(mocap-router px4_msgs_typesupport px4_msgs_fastrtps)
    target_include_directories(mocap-router SYSTEM PUBLIC "${CMAKE_BINARY_DIR}/_deps/px4_msgs-build/rosidl_generator_cpp")
    list(APPEND UMR_BUILD_RPATHS "\$ORIGIN/_deps/px4_msgs-build" "${CMAKE_BINARY_DIR}/_deps/px4_msgs-build")
endif()

if(UMR_BUILD_RPATHS)
    list(REMOVE_DUPLICATES UMR_BUILD_RPATHS)
    set_target_properties(mocap-router PROPERTIES
        BUILD_RPATH "${UMR_BUILD_RPATHS}"
        INSTALL_RPATH "${UMR_BUILD_RPATHS}"
    )
endif()
