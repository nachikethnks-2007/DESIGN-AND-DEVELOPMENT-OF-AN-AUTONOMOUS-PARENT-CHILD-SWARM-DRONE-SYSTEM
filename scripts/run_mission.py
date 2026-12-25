#!/usr/bin/env python3
"""
Rotor Rebels - Autonomous Parent-Child Swarm Drone Mission Controller
---------------------------------------------------------------------
Demonstrates a clean, repeatable mission over MAVLink (pymavlink) against
two ArduPilot SITL vehicles running inside Gazebo Jetty:

  - Parent (instance 0, sysid 1): launches from Launch Pad (0, 0), climbs to
    10 m, flies 26 m East to Deployment Zone, hovers for deployment window,
    hands over to Child, and executes RTL back to Launch Pad.
  - Child  (instance 1, sysid 2): waits parked at Deployment Zone (26, 0),
    arms on handover, climbs to 4 m, flies a compact search square, and lands.

Usage:
  python3 scripts/run_mission.py
  python3 scripts/run_mission.py --parent-url tcp:127.0.0.1:5760 --child-url tcp:127.0.0.1:5770
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from datetime import datetime

try:
    from pymavlink import mavutil
except ImportError:
    print(
        "[ERROR] pymavlink is not installed.\n"
        "        Install it with: pip install pymavlink",
        file=sys.stderr,
    )
    sys.exit(1)


# Mission parameters (meters in each drone's LOCAL_POSITION_NED frame)
PARENT_TAKEOFF_ALT = 10.0
DEPLOYMENT_NORTH_M = 0.0
DEPLOYMENT_EAST_M = 26.0
DEPLOYMENT_HOVER_SEC = 4.0

CHILD_TAKEOFF_ALT = 4.0
CHILD_SEARCH_HALF_M = 3.0  # 6 m x 6 m square around Deployment Zone center
CHILD_WP_HOLD_SEC = 2.0

POSITION_TOLERANCE_M = 1.2
ALT_TOLERANCE_M = 0.8

# Position-only bitmask for SET_POSITION_TARGET_LOCAL_NED
# Ignores velocity, accel, yaw, and yaw_rate
POS_ONLY_TYPE_MASK = 0b0000111111111000


def log(tag: str, msg: str) -> None:
    """Print clean timestamped console logs suitable for live hackathon demos."""
    ts = datetime.now().strftime("%H:%M:%S")
    print(f"[{ts}] [{tag}] {msg}", flush=True)


def connect_vehicle(url: str, expected_sysid: int, tag: str, timeout: float = 45.0):
    """Connect to a SITL vehicle and wait for a heartbeat matching expected_sysid."""
    log(tag, f"Connecting via {url} (expecting sysid={expected_sysid})...")
    conn = mavutil.mavlink_connection(url)
    deadline = time.time() + timeout
    while time.time() < deadline:
        hb = conn.recv_match(type="HEARTBEAT", blocking=True, timeout=2.0)
        if hb is None:
            continue
        sysid = hb.get_srcSystem()
        if sysid == expected_sysid:
            conn.target_system = sysid
            conn.target_component = hb.get_srcComponent()
            log(tag, f"Heartbeat locked (sysid={sysid}, compid={conn.target_component}).")
            return conn
    raise TimeoutError(f"[{tag}] Timed out waiting for heartbeat from sysid={expected_sysid} on {url}")


def request_data_streams(conn, rate_hz: int = 4) -> None:
    """Request periodic position, attitude, battery, GPS, and EKF status messages."""
    conn.mav.request_data_stream_send(
        conn.target_system,
        conn.target_component,
        mavutil.mavlink.MAV_DATA_STREAM_ALL,
        rate_hz,
        1,
    )


def wait_for_preflight_ready(conn, tag: str, timeout: float = 60.0) -> None:
    """Run a visible Mission Feasibility check (GPS fix, EKF ready, battery voltage)."""
    log(tag, "Running Mission Feasibility pre-flight check...")
    deadline = time.time() + timeout
    gps_ok = False
    ekf_ok = False
    batt_v = None
    sats = 0

    while time.time() < deadline:
        msg = conn.recv_match(
            type=["GPS_RAW_INT", "EKF_STATUS_REPORT", "SYS_STATUS", "STATUSTEXT"],
            blocking=True,
            timeout=1.0,
        )
        if msg is None:
            continue
        mtype = msg.get_type()
        if mtype == "GPS_RAW_INT":
            sats = getattr(msg, "satellites_visible", 0)
            gps_ok = msg.fix_type >= 3 and sats >= 6
        elif mtype == "EKF_STATUS_REPORT":
            # Require attitude + horiz/vert velocity + horiz/vert pos bits
            flags = msg.flags
            ekf_ok = bool(flags & 0x01) and bool(flags & 0x02) and bool(flags & 0x04) and bool(flags & 0x10)
        elif mtype == "SYS_STATUS":
            if msg.voltage_battery > 0 and msg.voltage_battery != 65535:
                batt_v = msg.voltage_battery / 1000.0

        if gps_ok and ekf_ok and batt_v is not None:
            log(
                tag,
                f"FEASIBILITY PASS | GPS=3D({sats} sats) | EKF=READY | Battery={batt_v:.2f} V",
            )
            return

    status = f"GPS_OK={gps_ok}(sats={sats}), EKF_OK={ekf_ok}, BATT={batt_v}"
    log(tag, f"WARN: Pre-flight check timed out ({status}); proceeding cautiously.")


def set_mode(conn, mode_name: str, tag: str, timeout: float = 15.0) -> None:
    """Switch ArduCopter flight mode and confirm via HEARTBEAT."""
    mode_map = conn.mode_mapping()
    if mode_name not in mode_map:
        raise ValueError(f"[{tag}] Mode '{mode_name}' not found in mode mapping.")
    mode_id = mode_map[mode_name]
    conn.mav.set_mode_send(
        conn.target_system,
        mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        mode_id,
    )
    deadline = time.time() + timeout
    while time.time() < deadline:
        hb = conn.recv_match(type="HEARTBEAT", blocking=True, timeout=1.0)
        if hb and hb.get_srcSystem() == conn.target_system and hb.custom_mode == mode_id:
            log(tag, f"Mode confirmed -> {mode_name}")
            return
    log(tag, f"WARN: Mode change to {mode_name} not confirmed within {timeout:.0f}s.")


def arm_vehicle(conn, tag: str, retries: int = 10) -> None:
    """Arm vehicle motors and verify armed flag in HEARTBEAT."""
    for attempt in range(1, retries + 1):
        conn.mav.command_long_send(
            conn.target_system,
            conn.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            1, 0, 0, 0, 0, 0, 0,
        )
        t_end = time.time() + 3.0
        while time.time() < t_end:
            hb = conn.recv_match(type="HEARTBEAT", blocking=True, timeout=0.5)
            if hb and hb.get_srcSystem() == conn.target_system:
                if hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
                    log(tag, "Motors ARMED.")
                    return
        log(tag, f"Arm attempt {attempt}/{retries} pending (waiting for EKF/pre-arm)...")
    raise RuntimeError(f"[{tag}] Failed to arm after {retries} attempts.")


def get_local_ned(conn, timeout: float = 2.0):
    """Return latest (north, east, down) tuple from LOCAL_POSITION_NED or None."""
    msg = conn.recv_match(type="LOCAL_POSITION_NED", blocking=True, timeout=timeout)
    if msg is None:
        return None
    return (msg.x, msg.y, msg.z)


def takeoff_and_wait(conn, target_alt_m: float, tag: str, timeout: float = 40.0) -> None:
    """Command GUIDED takeoff and wait until target altitude is reached."""
    log(tag, f"Taking off to {target_alt_m:.1f} m AGL...")
    conn.mav.command_long_send(
        conn.target_system,
        conn.target_component,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
        0,
        0, 0, 0, 0, 0, 0, target_alt_m,
    )
    deadline = time.time() + timeout
    while time.time() < deadline:
        pos = get_local_ned(conn, timeout=1.0)
        if pos is None:
            continue
        alt = -pos[2]
        if abs(alt - target_alt_m) <= ALT_TOLERANCE_M:
            log(tag, f"Reached target altitude: {alt:.1f} m")
            return
    log(tag, f"WARN: Altitude wait timed out (target {target_alt_m:.1f} m).")


def send_local_ned_target(conn, north_m: float, east_m: float, alt_m: float) -> None:
    """Send a position setpoint in MAV_FRAME_LOCAL_NED."""
    conn.mav.set_position_target_local_ned_send(
        0,  # time_boot_ms
        conn.target_system,
        conn.target_component,
        mavutil.mavlink.MAV_FRAME_LOCAL_NED,
        POS_ONLY_TYPE_MASK,
        north_m,
        east_m,
        -alt_m,  # NED Down is negative altitude
        0, 0, 0,
        0, 0, 0,
        0, 0,
    )


def fly_to_local_ned(
    conn,
    north_m: float,
    east_m: float,
    alt_m: float,
    tag: str,
    label: str,
    timeout: float = 45.0,
) -> None:
    """Fly to (north_m, east_m, alt_m) in vehicle's LOCAL_POSITION_NED frame."""
    log(tag, f"Navigating to {label} (N={north_m:.1f} m, E={east_m:.1f} m, Alt={alt_m:.1f} m)...")
    deadline = time.time() + timeout
    last_send = 0.0
    while time.time() < deadline:
        now = time.time()
        if now - last_send >= 0.5:
            send_local_ned_target(conn, north_m, east_m, alt_m)
            last_send = now
        pos = get_local_ned(conn, timeout=0.5)
        if pos is None:
            continue
        dn = north_m - pos[0]
        de = east_m - pos[1]
        dist_xy = math.hypot(dn, de)
        if dist_xy <= POSITION_TOLERANCE_M:
            log(tag, f"Arrived at {label} (error={dist_xy:.2f} m, alt={-pos[2]:.1f} m).")
            return
    log(tag, f"WARN: Timed out reaching {label}.")


def wait_until_disarmed(conn, tag: str, timeout: float = 60.0) -> None:
    """Wait until vehicle lands and disarms automatically."""
    deadline = time.time() + timeout
    while time.time() < deadline:
        hb = conn.recv_match(type="HEARTBEAT", blocking=True, timeout=1.0)
        if hb and hb.get_srcSystem() == conn.target_system:
            if not (hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
                log(tag, "Touchdown confirmed — motors DISARMED.")
                return
    log(tag, "WARN: Vehicle still armed at timeout.")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Rotor Rebels Parent-Child Swarm Mission")
    parser.add_argument(
        "--parent-url",
        default="tcp:127.0.0.1:5760",
        help="MAVLink connection string for Parent (instance 0, sysid 1)",
    )
    parser.add_argument(
        "--child-url",
        default="tcp:127.0.0.1:5770",
        help="MAVLink connection string for Child (instance 1, sysid 2)",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()

    print("=" * 68)
    print("  ROTOR REBELS :: AUTONOMOUS PARENT-CHILD SWARM MISSION DEMO")
    print("=" * 68)

    # 1. Connect to both drones
    parent = connect_vehicle(args.parent_url, expected_sysid=1, tag="PARENT")
    child = connect_vehicle(args.child_url, expected_sysid=2, tag="CHILD")
    request_data_streams(parent)
    request_data_streams(child)

    # 2. Pre-flight Mission Feasibility checks
    wait_for_preflight_ready(parent, tag="PARENT")
    wait_for_preflight_ready(child, tag="CHILD")

    # 3. Parent takeoff and transit to Deployment Zone
    log("PARENT", "Phase 1: Transit from Launch Pad to Deployment Zone")
    set_mode(parent, "GUIDED", tag="PARENT")
    arm_vehicle(parent, tag="PARENT")
    takeoff_and_wait(parent, PARENT_TAKEOFF_ALT, tag="PARENT")
    fly_to_local_ned(
        parent,
        north_m=DEPLOYMENT_NORTH_M,
        east_m=DEPLOYMENT_EAST_M,
        alt_m=PARENT_TAKEOFF_ALT,
        tag="PARENT",
        label="Deployment Zone",
    )

    # 4. Deployment Window + Child Handover
    log("HANDOVER", f"[DEPLOYMENT WINDOW] Holding Parent at {PARENT_TAKEOFF_ALT:.1f} m for {DEPLOYMENT_HOVER_SEC:.0f}s...")
    t_hold_end = time.time() + DEPLOYMENT_HOVER_SEC
    while time.time() < t_hold_end:
        send_local_ned_target(parent, DEPLOYMENT_NORTH_M, DEPLOYMENT_EAST_M, PARENT_TAKEOFF_ALT)
        time.sleep(0.5)

    log("HANDOVER", "Releasing Child drone (sysid 2) for local search pattern.")
    set_mode(child, "GUIDED", tag="CHILD")
    arm_vehicle(child, tag="CHILD")
    takeoff_and_wait(child, CHILD_TAKEOFF_ALT, tag="CHILD")

    # 5. Switch Parent to RTL while Child completes its search & landing
    log("PARENT", "Phase 2: Handover complete -> initiating autonomous RTL to Launch Pad.")
    set_mode(parent, "RTL", tag="PARENT")

    s = CHILD_SEARCH_HALF_M
    search_waypoints = [
        ("WP1 (NE)", s, s),
        ("WP2 (SE)", -s, s),
        ("WP3 (SW)", -s, -s),
        ("WP4 (NW)", s, -s),
        ("Zone Center", 0.0, 0.0),
    ]
    for label, n_m, e_m in search_waypoints:
        fly_to_local_ned(child, n_m, e_m, CHILD_TAKEOFF_ALT, tag="CHILD", label=label)
        time.sleep(CHILD_WP_HOLD_SEC)

    log("CHILD", "Search pattern complete -> commanding LAND at Deployment Zone.")
    set_mode(child, "LAND", tag="CHILD")

    # Wait for both vehicles to touch down cleanly
    wait_until_disarmed(child, tag="CHILD", timeout=60.0)
    wait_until_disarmed(parent, tag="PARENT", timeout=90.0)

    print("=" * 68)
    log("MISSION", "COMPLETE: Parent returned to Launch Pad & Child finished Deployment Zone task.")
    print("=" * 68)


if __name__ == "__main__":
    main()
