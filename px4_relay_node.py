#!/usr/bin/env python3
"""Relay px4_msgs → standard sensor_msgs for RViz2.

Subscriptions (px4_msgs):
  /fmu/out/sensor_combined     → /px4/imu          (sensor_msgs/Imu)
  /fmu/out/vehicle_attitude    → fills IMU orientation + tf map→base_link
  /fmu/out/vehicle_global_position → /px4/navsatfix (sensor_msgs/NavSatFix)
  /fmu/out/vehicle_local_position  → /px4/baro_alt_m (std_msgs/Float32)

Prerequisites:
  source /opt/ros/humble/setup.bash
  source ~/ros2_px4_ws/install/setup.bash
  sudo apt install ros-humble-rviz-imu-plugin  # for IMU visualization in RViz2

Usage:
  python3 Tools/simulation/sitl_ros2_demo/px4_relay_node.py
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from px4_msgs.msg import SensorCombined, VehicleAttitude, VehicleGlobalPosition, VehicleLocalPosition
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
from std_msgs.msg import Float32
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


# PX4 publishes BEST_EFFORT + VOLATILE — subscriber must match both
PX4_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)


class PX4Relay(Node):
    def __init__(self):
        super().__init__("px4_relay")

        self._tf_broadcaster = TransformBroadcaster(self)

        # attitude quaternion cache: q = [w, x, y, z] (Hamilton, FRD→NED)
        self._q = [1.0, 0.0, 0.0, 0.0]

        # Publishers
        self._imu_pub = self.create_publisher(Imu, "/px4/imu", 10)
        self._gps_pub = self.create_publisher(NavSatFix, "/px4/navsatfix", 10)
        self._baro_pub = self.create_publisher(Float32, "/px4/baro_alt_m", 10)

        # Subscriptions
        self.create_subscription(SensorCombined, "/fmu/out/sensor_combined",
                                 self._on_sensor_combined, PX4_QOS)
        self.create_subscription(VehicleAttitude, "/fmu/out/vehicle_attitude",
                                 self._on_attitude, PX4_QOS)
        self.create_subscription(VehicleGlobalPosition, "/fmu/out/vehicle_global_position",
                                 self._on_global_pos, PX4_QOS)
        self.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position_v1",
                                 self._on_local_pos, PX4_QOS)

        self.get_logger().info("PX4 relay node started. Publishing /px4/{imu,navsatfix,baro_alt_m}")

    def _stamp_now(self):
        return self.get_clock().now().to_msg()

    def _on_attitude(self, msg: VehicleAttitude):
        # q = [w, x, y, z] from px4 FRD body → NED earth
        w, x, y, z = float(msg.q[0]), float(msg.q[1]), float(msg.q[2]), float(msg.q[3])
        self._q = [w, x, y, z]

        # Broadcast TF: map → base_link (NED→ENU convention flip for ROS2)
        # NED→ENU: rotate 180° around X then swap axes
        # For a simple visual, broadcast directly and note frame is FRD/NED
        t = TransformStamped()
        t.header.stamp = self._stamp_now()
        t.header.frame_id = "map"
        t.child_frame_id = "base_link"
        t.transform.rotation.w = w
        t.transform.rotation.x = x
        t.transform.rotation.y = y
        t.transform.rotation.z = z
        self._tf_broadcaster.sendTransform(t)

    def _on_sensor_combined(self, msg: SensorCombined):
        imu = Imu()
        imu.header.stamp = self._stamp_now()
        imu.header.frame_id = "base_link"

        # Angular velocity (gyro) in rad/s, FRD body frame
        imu.angular_velocity.x = float(msg.gyro_rad[0])
        imu.angular_velocity.y = float(msg.gyro_rad[1])
        imu.angular_velocity.z = float(msg.gyro_rad[2])

        # Linear acceleration in m/s², FRD body frame
        imu.linear_acceleration.x = float(msg.accelerometer_m_s2[0])
        imu.linear_acceleration.y = float(msg.accelerometer_m_s2[1])
        imu.linear_acceleration.z = float(msg.accelerometer_m_s2[2])

        # Fill orientation from cached attitude quaternion
        w, x, y, z = self._q
        imu.orientation.w = float(w)
        imu.orientation.x = float(x)
        imu.orientation.y = float(y)
        imu.orientation.z = float(z)

        # -1 = covariance unknown
        imu.orientation_covariance[0] = -1.0
        imu.angular_velocity_covariance[0] = -1.0
        imu.linear_acceleration_covariance[0] = -1.0

        self._imu_pub.publish(imu)

    def _on_global_pos(self, msg: VehicleGlobalPosition):
        fix = NavSatFix()
        fix.header.stamp = self._stamp_now()
        fix.header.frame_id = "map"

        fix.status.status = int(NavSatStatus.STATUS_FIX if msg.lat_lon_valid
                                else NavSatStatus.STATUS_NO_FIX)
        fix.status.service = int(NavSatStatus.SERVICE_GPS)

        fix.latitude = float(msg.lat)
        fix.longitude = float(msg.lon)
        fix.altitude = float(msg.alt)

        # Diagonal covariance from eph/epv
        eph2 = float(msg.eph) ** 2
        epv2 = float(msg.epv) ** 2
        fix.position_covariance[0] = eph2
        fix.position_covariance[4] = eph2
        fix.position_covariance[8] = epv2
        fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN

        self._gps_pub.publish(fix)

    def _on_local_pos(self, msg: VehicleLocalPosition):
        # z is Down in NED → altitude = -z
        if msg.z_valid:
            alt = Float32()
            alt.data = -msg.z
            self._baro_pub.publish(alt)


def main():
    rclpy.init()
    node = PX4Relay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
