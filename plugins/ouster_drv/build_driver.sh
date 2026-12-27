#!/bin/bash
# Downloads and builds a version of Ouster's ROS 2 driver, that still talks to firmware 2.0 to 2.3, in ~/ouster_ws.
# Takes a few minutes. Can be run again. A driver installed with apt is neither used nor changed.
set -e
TAG=ros2-v0.13.2
COMMIT=78c96fad2b8c9aa2b7ed166c03ae147f79d675dd
WORKSPACE="$HOME/ouster_ws"
SOURCE="$WORKSPACE/src/ouster-ros"
ROS="${ROS_DISTRO:-jazzy}"

needed=(git libeigen3-dev libpcl-dev libjsoncpp-dev libcurl4-openssl-dev libspdlog-dev python3-colcon-common-extensions
        "ros-$ROS-pcl-conversions" "ros-$ROS-tf2-eigen" "ros-$ROS-tf2-ros" "ros-$ROS-rclcpp-lifecycle")
missing=()
for package in "${needed[@]}"; do
    dpkg -s "$package" 2>/dev/null | grep -q '^Status: .* installed$' || missing+=("$package")
done
if [ ${#missing[@]} -gt 0 ]; then
    echo "These packages are needed first. To install them, run:"
    echo "  sudo apt install ${missing[*]}"
    exit 1
fi

if [ ! -d "$SOURCE" ]; then
    mkdir -p "$WORKSPACE/src"
    # Under another name until it is complete, so that an interrupted download is not taken for the driver
    download="$(mktemp -d "$WORKSPACE/download.XXXXXX")"
    trap 'rm -rf "$download"' EXIT
    git -c advice.detachedHead=false clone --depth 1 --branch "$TAG" --recurse-submodules --shallow-submodules \
        https://github.com/ouster-lidar/ouster-ros.git "$download/ouster-ros"
    mv "$download/ouster-ros" "$SOURCE"
fi
if [ "$(git -C "$SOURCE" rev-parse HEAD)" != "$COMMIT" ]; then
    echo "$SOURCE is not version $TAG of the driver. Move it away and run this again."
    exit 1
fi

# shellcheck disable=SC1090
source "/opt/ros/$ROS/setup.bash"
cd "$WORKSPACE"
# Without support for pcap files, which is not needed for a sensor and would need more packages. Its warnings are not ours to fix.
colcon build --packages-select ouster_sensor_msgs ouster_ros --event-handlers console_stderr- \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DBUILD_PCAP=OFF
echo "The driver is ready. In LIO-SAM Studio, open Ouster Sensor."
