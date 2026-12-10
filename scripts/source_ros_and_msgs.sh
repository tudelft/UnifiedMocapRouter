#!/bin/bash
# Copyright 2024 Anton Bredenbeck (Delft University of Technology)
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

# Resolve repository root regardless of current working directory
UMR_ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"

# Check if ROS 2 is installed by checking for the existence of /opt/ros
if [ -d /opt/ros ]; then
    ros_distro=""
    for candidate in kilted jazzy iron humble galactic foxy; do
        if [ -f "/opt/ros/${candidate}/setup.bash" ]; then
            ros_distro="${candidate}"
            break
        fi
    done
    if [ -z "${ros_distro}" ]; then
        ros_distro="$(ls /opt/ros | head -n 1)"
    fi

    if [ -n "${ros_distro}" ] && [ -f "/opt/ros/${ros_distro}/setup.bash" ]; then
        # shellcheck disable=SC1090
        source "/opt/ros/${ros_distro}/setup.bash"
        echo "Sourced ROS 2 ${ros_distro} setup."
    else
        echo "No ROS 2 distribution found under /opt/ros." >&2
        return 1 2>/dev/null || exit 1
    fi
else
    echo "ROS 2 is not installed on this machine." >&2
    return 1 2>/dev/null || exit 1
fi

export LD_LIBRARY_PATH="${UMR_ROOT_DIR}/build/_deps/px4_msgs-build${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"