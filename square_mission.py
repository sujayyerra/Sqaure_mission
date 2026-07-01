#!/usr/bin/env python3
"""MAVROS OFFBOARD square mission for PX4 SITL.

Sequence:
  1. Arm + takeoff to 7m (OFFBOARD mode)
  2. Fly 5x5m square at 7m altitude
  3. Return to home XY
  4. Land via AUTO.LAND

Local position frame: ENU (x=East, y=North, z=Up)

Usage:
    source /opt/ros/humble/setup.bash
    python3 Tools/simulation/sitl_ros2_demo/square_mission.py
"""

import math
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, ParamSetV2, SetMode
from rcl_interfaces.msg import ParameterValue
from pymavlink import mavutil

import argparse

GCS_HB_PORT   = 14550
SETPOINT_HZ   = 20    # Hz — must be >2 for OFFBOARD

def _parse_args():
    p = argparse.ArgumentParser()
    p.add_argument("--alt",    type=float, default=7.0,  help="Takeoff altitude (m)")
    p.add_argument("--side",   type=float, default=5.0,  help="Square side length (m)")
    p.add_argument("--radius", type=float, default=0.4,  help="Waypoint accept radius (m)")
    return p.parse_args()


def _gcs_heartbeat_thread(stop: threading.Event):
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


class SquareMission(Node):
    def __init__(self):
        super().__init__("square_mission")

        be_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.state    = State()
        self.local_pos = PoseStamped()
        self._target  = PoseStamped()
        self._target.header.frame_id = "map"

        self.create_subscription(State,       "/mavros/state",              self._state_cb,  be_qos)
        self.create_subscription(PoseStamped, "/mavros/local_position/pose", self._pos_cb,   be_qos)

        self._sp_pub = self.create_publisher(PoseStamped, "/mavros/setpoint_position/local", 10)

        self._arm_cli   = self.create_client(CommandBool, "/mavros/cmd/arming")
        self._mode_cli  = self.create_client(SetMode,     "/mavros/set_mode")
        self._param_cli = self.create_client(ParamSetV2,  "/mavros/param/set")

        # Publish setpoints continuously at SETPOINT_HZ
        self._sp_timer = self.create_timer(1.0 / SETPOINT_HZ, self._publish_sp)

    # ── callbacks ──────────────────────────────────────────────────────────────

    def _state_cb(self, msg):
        self.state = msg

    def _pos_cb(self, msg):
        self.local_pos = msg

    def _publish_sp(self):
        self._target.header.stamp = self.get_clock().now().to_msg()
        self._sp_pub.publish(self._target)

    # ── helpers ────────────────────────────────────────────────────────────────

    def _spin(self, secs=0.1):
        rclpy.spin_once(self, timeout_sec=secs)

    def set_target(self, x, y, z):
        self._target.pose.position.x = float(x)
        self._target.pose.position.y = float(y)
        self._target.pose.position.z = float(z)
        self._target.pose.orientation.w = 1.0

    def distance_to_target(self):
        p = self.local_pos.pose.position
        t = self._target.pose.position
        return math.sqrt((p.x-t.x)**2 + (p.y-t.y)**2 + (p.z-t.z)**2)

    def wait_connected(self, timeout=30.0):
        self.get_logger().info("Waiting for MAVROS...")
        deadline = time.time() + timeout
        while time.time() < deadline:
            self._spin(0.5)
            if self.state.connected:
                self.get_logger().info(f"Connected. Mode={self.state.mode}")
                return
        self.get_logger().error("MAVROS connect timeout")
        sys.exit(1)

    def set_param(self, param_id, int_val):
        req = ParamSetV2.Request()
        req.param_id = param_id
        req.value = ParameterValue()
        req.value.type = 2
        req.value.integer_value = int_val
        f = self._param_cli.call_async(req)
        rclpy.spin_until_future_complete(self, f, timeout_sec=5.0)

    def set_mode(self, mode):
        req = SetMode.Request()
        req.custom_mode = mode
        f = self._mode_cli.call_async(req)
        rclpy.spin_until_future_complete(self, f, timeout_sec=5.0)
        ok = f.result() and f.result().mode_sent
        self.get_logger().info(f"Mode → {mode} ({'OK' if ok else 'FAIL'})")
        return ok

    def arm(self, timeout=15.0):
        deadline = time.time() + timeout
        while time.time() < deadline:
            req = CommandBool.Request()
            req.value = True
            f = self._arm_cli.call_async(req)
            rclpy.spin_until_future_complete(self, f, timeout_sec=5.0)
            if f.result() and f.result().success:
                self.get_logger().info("Armed")
                return True
            self._spin(1.0)
        self.get_logger().error("Arm failed")
        return False

    def goto(self, x, y, z, label=""):
        self.set_target(x, y, z)
        self.get_logger().info(f"  → {label or f'({x:.1f},{y:.1f},{z:.1f})'}")
        deadline = time.time() + 60.0
        while time.time() < deadline:
            self._spin(0.1)
            d = self.distance_to_target()
            pos = self.local_pos.pose.position
            self.get_logger().info(
                f"    pos=({pos.x:.2f},{pos.y:.2f},{pos.z:.2f}) dist={d:.2f}m",
                throttle_duration_sec=1.0,
            )
            if d < ACCEPT_RADIUS:
                self.get_logger().info(f"  ✓ reached {label}")
                return
        self.get_logger().warn(f"  timeout reaching {label}")

    # ── mission ────────────────────────────────────────────────────────────────

    def run(self):
        # Hold at ground until OFFBOARD + arm sequence completes
        self.set_target(0.0, 0.0, 0.0)

        # Pre-flight setpoint stream (2s minimum before OFFBOARD allowed)
        self.get_logger().info("Streaming setpoints (2s pre-arm)...")
        deadline = time.time() + 2.0
        while time.time() < deadline:
            self._spin(0.05)

        self.set_param("COM_POWER_COUNT", 0)
        time.sleep(0.3)

        # Switch to OFFBOARD
        self.set_mode("OFFBOARD")
        time.sleep(0.5)

        # Arm
        if not self.arm():
            sys.exit(1)

        # ── Phase 1: climb to 7m ──
        self.get_logger().info(f"\n[1/6] Climbing to {TAKEOFF_ALT}m...")
        self.goto(0.0, 0.0, TAKEOFF_ALT, f"home @ {TAKEOFF_ALT}m")
        time.sleep(1.0)

        # ── Phase 2–5: square ──
        s = SQUARE_SIDE
        waypoints = [
            (s,   0.0, TAKEOFF_ALT, f"WP1 ({s},0,{TAKEOFF_ALT})"),
            (s,   s,   TAKEOFF_ALT, f"WP2 ({s},{s},{TAKEOFF_ALT})"),
            (0.0, s,   TAKEOFF_ALT, f"WP3 (0,{s},{TAKEOFF_ALT})"),
            (0.0, 0.0, TAKEOFF_ALT, f"WP4 home @ {TAKEOFF_ALT}m"),
        ]
        for i, (x, y, z, label) in enumerate(waypoints, 2):
            self.get_logger().info(f"\n[{i}/6] {label}")
            self.goto(x, y, z, label)
            time.sleep(0.5)

        # ── Phase 6: land ──
        self.get_logger().info("\n[6/6] Landing...")
        self.set_mode("AUTO.LAND")
        self.get_logger().info("AUTO.LAND sent. Waiting for disarm...")
        deadline = time.time() + 30.0
        while time.time() < deadline:
            self._spin(0.5)
            if not self.state.armed:
                self.get_logger().info("Landed and disarmed.")
                break

        self.get_logger().info("Mission complete.")


def main():
    args = _parse_args()
    global TAKEOFF_ALT, SQUARE_SIDE, ACCEPT_RADIUS
    TAKEOFF_ALT   = args.alt
    SQUARE_SIDE   = args.side
    ACCEPT_RADIUS = args.radius

    rclpy.init()
    node = SquareMission()

    stop_hb = threading.Event()
    hb = threading.Thread(target=_gcs_heartbeat_thread, args=(stop_hb,), daemon=True)
    hb.start()

    node.wait_connected()
    try:
        node.run()
    except KeyboardInterrupt:
        node.get_logger().info("Interrupted — switching to AUTO.LAND")
        node.set_mode("AUTO.LAND")
    finally:
        stop_hb.set()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
