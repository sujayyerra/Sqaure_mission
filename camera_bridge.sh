#!/usr/bin/env bash
# Bridge Gazebo camera image → ROS2 sensor_msgs/Image
# Requires: ros-humble-ros-gzharmonic installed
#
# Usage:
#   bash Tools/simulation/sitl_ros2_demo/camera_bridge.sh [world] [model_instance]
#
# Defaults: world=default, model instance=x500_mono_cam_0
# ROS2 output topic: /drone/camera/image_raw
# Camera info topic: /drone/camera/camera_info

WORLD="${1:-default}"
MODEL_INSTANCE="${2:-x500_mono_cam_0}"

GZ_CAM="/world/${WORLD}/model/${MODEL_INSTANCE}/link/camera_link/sensor/camera/image"
GZ_CAM_INFO="/world/${WORLD}/model/${MODEL_INSTANCE}/link/camera_link/sensor/camera/camera_info"

echo "Bridging Gazebo camera topics:"
echo "  ${GZ_CAM}"
echo "  → /drone/camera/image_raw"
echo ""

source /opt/ros/humble/setup.bash

ros2 run ros_gz_bridge parameter_bridge \
    "${GZ_CAM}@sensor_msgs/msg/Image[gz.msgs.Image" \
    "${GZ_CAM_INFO}@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo" \
    --ros-args \
    -r "${GZ_CAM}:=/drone/camera/image_raw" \
    -r "${GZ_CAM_INFO}:=/drone/camera/camera_info"
