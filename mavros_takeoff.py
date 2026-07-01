#!/usr/bin/env python3
"""Takeoff via MAVROS ROS2 services for PX4 SITL.

Waits for MAVROS connection, arms, switches to TAKEOFF mode, LOITERs at altitude.
Ctrl+C triggers RTL.

Sends GCS heartbeats via pymavlink (background thread) so PX4 clears
gcs_connection_lost flag — required before arming from any external source.

Usage:
    source /opt/ros/humble/setup.bash
    python3 Tools/simulation/sitl_ros2_demo/mavros_takeoff.py
"""

import sys
import time
import threading
from pymavlink import mavutil

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandLong, CommandTOL, SetMode, ParamSetV2
from geometry_msgs.msg import PoseStamped
from rcl_interfaces.msg import ParameterValue


TAKEOFF_ALT = 5.0   # m
GCS_HB_PORT = 14550  # PX4 SITL sends MAVLink GCS stream to this remote port


def _gcs_heartbeat_thread(stop: threading.Event):
    """Send MAV_TYPE_GCS heartbeats to PX4 SITL so it clears gcs_connection_lost."""
    conn = mavutil.mavlink_connection(
        f"udpin:0.0.0.0:{GCS_HB_PORT}", source_system=255,
        source_component=mavutil.mavlink.MAV_COMP_ID_MISSIONPLANNER,
    )
    conn.wait_heartbeat(blocking=True)
    while not stop.is_set():
        conn.mav.heartbeat_send(
            mavutil.mavlink.MAV_TYPE_GCS,
            mavutil.mavlink.MAV_AUTOPILOT_INVALID,
            0, 0, 0,
        )
        time.sleep(1.0)


class MavrosTakeoff(Node):
    def __init__(self):
        super().__init__("mavros_takeoff")

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.state = State()
        self.local_pos = PoseStamped()

        self.create_subscription(State, "/mavros/state", self._state_cb, qos)
        self.create_subscription(
            PoseStamped, "/mavros/local_position/pose", self._pos_cb, qos
        )

        self._arming_client = self.create_client(CommandBool, "/mavros/cmd/arming")
        self._cmd_client = self.create_client(CommandLong, "/mavros/cmd/command")
        self._mode_client = self.create_client(SetMode, "/mavros/set_mode")
        self._param_client = self.create_client(ParamSetV2, "/mavros/param/set")
        self._takeoff_client = self.create_client(CommandTOL, "/mavros/cmd/takeoff")

    def _state_cb(self, msg):
        self.state = msg

    def _pos_cb(self, msg):
        self.local_pos = msg

    def _wait_service(self, client, name, timeout=10.0):
        if not client.wait_for_service(timeout_sec=timeout):
            self.get_logger().error(f"Service {name} not available")
            sys.exit(1)

    def wait_connected(self, timeout=30.0):
        self.get_logger().info("Waiting for MAVROS connection...")
        deadline = time.time() + timeout
        while time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.5)
            if self.state.connected:
                self.get_logger().info(f"Connected. Mode: {self.state.mode}")
                return
        self.get_logger().error("Timed out waiting for connection")
        sys.exit(1)

    def set_param(self, param_id: str, int_value: int) -> bool:
        self._wait_service(self._param_client, "/mavros/param/set")
        req = ParamSetV2.Request()
        req.param_id = param_id
        req.value = ParameterValue()
        req.value.integer_value = int_value
        req.value.type = 2  # INTEGER
        future = self._param_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if future.result() and future.result().success:
            self.get_logger().info(f"Param {param_id} = {int_value}")
            return True
        self.get_logger().warn(f"Param {param_id} set failed — continuing")
        return False

    def set_mode(self, mode: str) -> bool:
        self._wait_service(self._mode_client, "/mavros/set_mode")
        req = SetMode.Request()
        req.custom_mode = mode
        future = self._mode_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if future.result() and future.result().mode_sent:
            self.get_logger().info(f"Mode → {mode}")
            return True
        self.get_logger().warn(f"Mode {mode} set failed")
        return False

    def arm(self) -> bool:
        self._wait_service(self._arming_client, "/mavros/cmd/arming")
        req = CommandBool.Request()
        req.value = True
        future = self._arming_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if future.result() and future.result().success:
            self.get_logger().info("Armed")
            return True
        result = future.result().result if future.result() else -1
        self.get_logger().error(f"Arm rejected (result={result})")
        return False

    def takeoff(self, altitude: float) -> bool:
        self._wait_service(self._takeoff_client, "/mavros/cmd/takeoff")
        req = CommandTOL.Request()
        req.altitude = altitude
        req.latitude = 0.0
        req.longitude = 0.0
        req.min_pitch = 0.0
        req.yaw = 0.0
        future = self._takeoff_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if future.result() and future.result().success:
            self.get_logger().info(f"Takeoff command sent → {altitude}m")
            return True
        self.get_logger().error("Takeoff command failed")
        return False

    def rtl(self):
        self.get_logger().info("RTL...")
        self.set_mode("AUTO.RTL")

    def monitor_altitude(self):
        self.get_logger().info("Monitoring altitude (Ctrl+C to RTL)...")
        try:
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.5)
                z = self.local_pos.pose.position.z
                self.get_logger().info(f"  alt={z:.2f}m  mode={self.state.mode}")
                time.sleep(1.0)
        except KeyboardInterrupt:
            self.rtl()


def main():
    rclpy.init()
    node = MavrosTakeoff()

    # 1. Start GCS heartbeat thread so PX4 clears gcs_connection_lost
    stop_hb = threading.Event()
    hb = threading.Thread(target=_gcs_heartbeat_thread, args=(stop_hb,), daemon=True)
    hb.start()
    node.get_logger().info("GCS heartbeat thread started (port 14550)")
    time.sleep(3.0)  # let PX4 register GCS connection

    # 2. Wait for MAVROS to connect
    node.wait_connected()

    # 3. Disable power monitor check (SITL has no power module)
    node.set_param("COM_POWER_COUNT", 0)
    time.sleep(0.5)

    # 4. Switch to TAKEOFF mode
    node.get_logger().info("Setting mode AUTO.TAKEOFF...")
    node.set_mode("AUTO.TAKEOFF")
    time.sleep(0.5)

    # 5. Arm
    deadline = time.time() + 15.0
    armed = False
    while time.time() < deadline and not armed:
        armed = node.arm()
        if not armed:
            time.sleep(1.0)
            rclpy.spin_once(node, timeout_sec=0.2)

    if not armed:
        node.get_logger().error("Could not arm. Exiting.")
        stop_hb.set()
        sys.exit(1)

    # 6. Monitor
    try:
        node.monitor_altitude()
    finally:
        stop_hb.set()

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
