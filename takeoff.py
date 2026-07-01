#!/usr/bin/env python3
"""PyMAVLink SITL takeoff script for PX4.

Arms the x500 quadrotor, commands TAKEOFF mode (climbs to MIS_TAKEOFF_ALT),
then switches to LOITER to hold hover. Ctrl+C triggers RTL.
PX4 SITL sends MAVLink to remote port 14550 by default.

Usage:
    python3 Tools/simulation/sitl_ros2_demo/takeoff.py [--port PORT]
"""

import argparse
import sys
import threading
import time

from pymavlink import mavutil

LOITER_VZ_THRESHOLD = 0.15  # m/s — switch to LOITER when climb settles


def connect(port: int):
    conn_str = f"udpin:0.0.0.0:{port}"
    print(f"Connecting: {conn_str}")
    conn = mavutil.mavlink_connection(conn_str, source_system=255,
                                      source_component=mavutil.mavlink.MAV_COMP_ID_MISSIONPLANNER)
    print("Waiting for heartbeat...", flush=True)
    conn.wait_heartbeat(blocking=True)
    print(f"  Heartbeat: system={conn.target_system} component={conn.target_component}",
          flush=True)

    # Send GCS heartbeats so PX4 clears gcs_connection_lost flag
    print("Sending GCS heartbeats (2s)...", flush=True)
    deadline = time.time() + 2.0
    while time.time() < deadline:
        conn.mav.heartbeat_send(
            mavutil.mavlink.MAV_TYPE_GCS,
            mavutil.mavlink.MAV_AUTOPILOT_INVALID,
            0, 0, 0,
        )
        time.sleep(0.5)

    return conn


def set_mode(conn, mode_name: str):
    """PX4 mode_mapping() returns (base_mode, custom_mode, custom_sub_mode) tuples."""
    mapping = conn.mode_mapping()
    mode_tuple = mapping.get(mode_name)
    if mode_tuple is None:
        print(f"ERROR: mode '{mode_name}' not in {list(mapping.keys())}")
        sys.exit(1)
    base_mode, custom_mode, custom_sub_mode = mode_tuple
    conn.mav.command_long_send(
        conn.target_system, conn.target_component,
        mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
        float(base_mode), float(custom_mode), float(custom_sub_mode),
        0.0, 0.0, 0.0, 0.0,
    )
    deadline = time.time() + 6.0
    while time.time() < deadline:
        msg = conn.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
        if msg and mavutil.mode_string_v10(msg) == mode_name:
            print(f"  Mode: {mode_name}", flush=True)
            return
    print(f"WARNING: mode confirmation timed out (wanted '{mode_name}')")


def set_param(conn, param_id: str, value: float):
    conn.mav.param_set_send(
        conn.target_system, conn.target_component,
        param_id.encode(),
        value,
        mavutil.mavlink.MAV_PARAM_TYPE_INT32,
    )
    conn.recv_match(type="PARAM_VALUE", blocking=True, timeout=2)


def arm(conn):
    # Disable power monitor check (SITL has no real power module)
    set_param(conn, "COM_POWER_COUNT", 0.0)
    time.sleep(0.5)

    print("Arming...", flush=True)
    conn.mav.command_long_send(
        conn.target_system, conn.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
        1.0,  # arm
        0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
    )
    deadline = time.time() + 10.0
    while time.time() < deadline:
        msg = conn.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
        if msg and (msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
            print("  Armed.", flush=True)
            return
    print("WARNING: arm confirmation timed out")


def rtl(conn):
    print("\nRTL...", flush=True)
    conn.mav.command_long_send(
        conn.target_system, conn.target_component,
        mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH,
        0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
    )


def _heartbeat_loop(conn, stop_event):
    """Send GCS heartbeat every second so PX4 maintains GCS connection."""
    while not stop_event.is_set():
        conn.mav.heartbeat_send(
            mavutil.mavlink.MAV_TYPE_GCS,
            mavutil.mavlink.MAV_AUTOPILOT_INVALID,
            0, 0, 0,
        )
        time.sleep(1.0)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=14550,
                        help="Local UDP port PX4 sends MAVLink to (default: 14550)")
    args = parser.parse_args()

    conn = connect(args.port)

    stop_hb = threading.Event()
    hb_thread = threading.Thread(target=_heartbeat_loop, args=(conn, stop_hb), daemon=True)
    hb_thread.start()

    # PX4 SITL takeoff:
    # 1. Force-arm (param2=21196 bypasses preflight in SITL)
    # 2. Switch to TAKEOFF mode — auto-climbs to MIS_TAKEOFF_ALT (default 2.5m)
    # 3. Transition to LOITER when vz settles

    arm(conn)

    print("Setting mode: TAKEOFF", flush=True)
    set_mode(conn, "TAKEOFF")

    print("\nClimbing — monitoring altitude...\n")
    at_altitude = False

    try:
        while True:
            msg = conn.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=2)
            if msg:
                alt_m = msg.relative_alt / 1000.0
                vz_m = msg.vz / 100.0
                print(f"  alt={alt_m:.2f}m  vz={vz_m:+.2f}m/s", flush=True)

                if not at_altitude and alt_m > 0.5 and abs(vz_m) < LOITER_VZ_THRESHOLD:
                    at_altitude = True
                    print(f"\nHover altitude reached ({alt_m:.2f}m). Switching to LOITER.")
                    set_mode(conn, "LOITER")
                    print("Hovering — Ctrl+C to RTL\n")

            time.sleep(0.5)

    except KeyboardInterrupt:
        rtl(conn)
        print("RTL sent. Exiting.")
    finally:
        stop_hb.set()


if __name__ == "__main__":
    main()
