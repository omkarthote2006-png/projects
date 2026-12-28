#!/usr/bin/env python
import sys
import os
import time
import csv

sys.path.append("..")
from scservo_sdk import *  # Uses SC Servo SDK library

# MOVING is omitted by some SCServo SDK package exports/versions.
if "SMS_STS_MOVING" not in globals():
    SMS_STS_MOVING = 66

# ===================== USER CONFIGURATION =====================
DEVICENAME      = 'COM9'                           # Check Device Manager in the lab!
BAUDRATE        = 1000000
TRAJECTORY_CSV  = 'planned_trajectory_3D_figure8.csv'  # Swap to circle or 96 CSV as needed
OUTPUT_LOG_CSV  = 'recorded_encoders.csv'          # Directly feeds phase5_compare_trajectories.m

INIT_SPEED      = 400    # Slow speed when moving to Waypoint 1
INIT_ACC        = 30
TRAJ_SPEED      = 800    # Smooth tracking speed along the trajectory
TRAJ_ACC        = 50
WAYPOINT_DELAY  = 0.12   # Seconds per waypoint (increase to 0.20 if arm lags behind)

# Strict ST3215 Hardware Limits (Slide 12)
LIMITS = {
    1: (0, 2048),
    2: (1536, 3072),
    3: (1024, 3584),
    4: (1254, 2048),
}
# ==============================================================

# 1. Load Waypoints & Run Pre-Flight Safety Check
waypoints = []
with open(TRAJECTORY_CSV, "r", newline="") as f:
    reader = csv.DictReader(f)
    for idx, row in enumerate(reader, start=1):
        cmd = [int(row["enc1"]), int(row["enc2"]), int(row["enc3"]), int(row["enc4"])]
        for j_id, val in enumerate(cmd, start=1):
            lo, hi = LIMITS[j_id]
            if not (lo <= val <= hi):
                raise ValueError(f"SAFETY ABORT: Waypoint {idx}, Joint {j_id} = {val} outside [{lo}, {hi}]")
        waypoints.append(cmd)

print(f"Loaded {len(waypoints)} safe waypoints from {TRAJECTORY_CSV}.")

# 2. Initialize Port & Packet Handlers
portHandler = PortHandler(DEVICENAME)
packetHandler = sms_sts(portHandler)
groupSyncRead = GroupSyncRead(packetHandler, SMS_STS_PRESENT_POSITION_L, 11)

if not portHandler.openPort():
    print(f"Failed to open port {DEVICENAME}. Check COM port in Device Manager.")
    sys.exit(1)

if not portHandler.setBaudRate(BAUDRATE):
    print("Failed to set baudrate.")
    portHandler.closePort()
    sys.exit(1)

print("Port opened and baudrate set.")

def send_positions(enc_list, speed, acc):
    for scs_id in range(1, 5):
        ok = packetHandler.SyncWritePosEx(scs_id, enc_list[scs_id - 1], speed, acc)
        if not ok:
            print(f"[ID:{scs_id:03d}] SyncWrite addparam failed")
    res = packetHandler.groupSyncWrite.txPacket()
    if res != COMM_SUCCESS:
        print(packetHandler.getTxRxResult(res))
    packetHandler.groupSyncWrite.clearParam()

def read_encoders():
    for scs_id in range(1, 5):
        groupSyncRead.addParam(scs_id)
    res = groupSyncRead.txRxPacket()
    if res != COMM_SUCCESS:
        print(packetHandler.getTxRxResult(res))

    positions = [None, None, None, None]
    still_moving = False
    for scs_id in range(1, 5):
        avail, err = groupSyncRead.isAvailable(scs_id, SMS_STS_PRESENT_POSITION_L, 11)
        if avail:
            positions[scs_id - 1] = groupSyncRead.getData(scs_id, SMS_STS_PRESENT_POSITION_L, 2)
            if groupSyncRead.getData(scs_id, SMS_STS_MOVING, 1) == 1:
                still_moving = True
        if err:
            print(packetHandler.getRxPacketError(err))
    groupSyncRead.clearParam()
    return positions, still_moving

# 3. Execute Trajectory & Log Actual Encoders
recorded_rows = []
try:
    input("Press ENTER to move slowly to Waypoint 1 (keep hands clear)...")
    send_positions(waypoints[0], INIT_SPEED, INIT_ACC)
    time.sleep(0.05)

    # Wait for arm to finish reaching Waypoint 1 (max 5s timeout)
    t_start = time.perf_counter()
    while time.perf_counter() - t_start < 5.0:
        _, moving = read_encoders()
        if not moving:
            break
        time.sleep(0.05)

    input("Arm is at Waypoint 1. Start your video recording, then press ENTER to trace the trajectory...")

    for idx, cmd in enumerate(waypoints, start=1):
        send_positions(cmd, TRAJ_SPEED, TRAJ_ACC)
        time.sleep(WAYPOINT_DELAY)
        actual_pos, _ = read_encoders()

        # Fallback to previous reading if a single packet dropped
        for j in range(4):
            if actual_pos[j] is None:
                actual_pos[j] = recorded_rows[-1][j] if recorded_rows else cmd[j]

        recorded_rows.append(actual_pos)
        print(f"WP {idx:03d}/{len(waypoints)} | Cmd: {cmd} | Actual: {actual_pos}")

    # 4. Save recorded_encoders.csv for Phase 5 MATLAB Comparison
    with open(OUTPUT_LOG_CSV, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["enc1", "enc2", "enc3", "enc4"])
        writer.writerows(recorded_rows)
    print(f"\nDone! Saved {len(recorded_rows)} encoder samples to {OUTPUT_LOG_CSV}.")

except KeyboardInterrupt:
    print("\nStopped by user.")
finally:
    portHandler.closePort()
    print("Port closed.")