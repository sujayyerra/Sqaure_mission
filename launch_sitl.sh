#!/usr/bin/env bash
# Launch PX4 SITL (Gazebo Harmonic, x500) + Micro XRCE-DDS Agent
# Run from any directory — script resolves PX4 root automatically.
#
# Usage:
#   bash Tools/simulation/sitl_ros2_demo/launch_sitl.sh
#
# Opens two gnome-terminal windows:
#   Window 1: PX4 SITL + Gazebo Harmonic (x500 quadrotor)
#   Window 2: Micro XRCE-DDS Agent on UDP port 8888

set -e

PX4_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"

if [ ! -f "${PX4_ROOT}/build/px4_sitl_default/bin/px4" ]; then
    echo "PX4 not built yet. Building now (first run takes ~10 min)..."
    cd "${PX4_ROOT}" && make px4_sitl_default 2>&1 | tail -5
fi

echo "Launching PX4 SITL + Gazebo in separate terminal..."
gnome-terminal --title="PX4 SITL (x500)" -- bash -c \
    "cd '${PX4_ROOT}' && make px4_sitl gz_x500; exec bash"

echo "Waiting 10s for PX4 to initialize before starting DDS agent..."
sleep 10

echo "Starting Micro XRCE-DDS Agent (UDP port 8888)..."
gnome-terminal --title="Micro XRCE-DDS Agent" -- bash -c \
    "MicroXRCEAgent udp4 -p 8888; exec bash"

echo ""
echo "Stack running. Next steps:"
echo "  ROS2 topics:  source /opt/ros/humble/setup.bash && source ~/ros2_px4_ws/install/setup.bash"
echo "                ros2 topic hz /fmu/out/sensor_combined"
echo "  Relay node:   python3 ${PX4_ROOT}/Tools/simulation/sitl_ros2_demo/px4_relay_node.py"
echo "  RViz2:        rviz2 -d ${PX4_ROOT}/Tools/simulation/sitl_ros2_demo/px4_sensors.rviz"
echo "  Takeoff:      python3 ${PX4_ROOT}/Tools/simulation/sitl_ros2_demo/takeoff.py"
