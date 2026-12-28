#!/usr/bin/env python
import sys
import time

sys.path.append("..")
from scservo_sdk import *  # Uses SC Servo SDK library

# ===================== CONFIGURATION =====================
DEVICENAME = 'COM9'      # Update to match Device Manager
BAUDRATE   = 1000000
TEST_SPEED = 350         # Slow, safe speed for connection test
TEST_ACC   = 30

# Strict ST3215 Hardware Limits (degrees)
LIMITS_DEG = {
    1: (0, 180),
    2: (135, 270),
    3: (90, 315),
    4: (110, 180),
}

# Safe Point-to-Point Test Poses in Servo Degrees: [Joint1, Joint2, Joint3, Joint4]
TEST_POSES_DEG = [
    ("Pose 1: Neutral Upright",        [90,  180, 180, 180]),
    ("Pose 2: Gentle Lean Forward",    [90,  160, 150, 180]),
    ("Pose 3: Base Left + Slight Bend",[60,  165, 160, 180]),
    ("Pose 4: Base Right + Slight Bend",[120, 165, 160, 180]),
    ("Pose 5: Return to Neutral",      [90,  180, 180, 180]),
]
# =========================================================

def deg_to_enc(deg):
    return int(round(deg * 4096 / 360))

def check_limits(pose_deg):
    for j_id, deg in enumerate(pose_deg, start=1):
        lo, hi = LIMITS_DEG[j_id]
        if not (lo <= deg <= hi):
            raise ValueError(f"SAFETY ABORT: Joint {j_id} ({deg} deg) outside [{lo}, {hi}]")

# 1. Open Port & Set Baudrate
portHandler = PortHandler(DEVICENAME)
packetHandler = sms_sts(portHandler)
groupSyncRead = GroupSyncRead(packetHandler, SMS_STS_PRESENT_POSITION_L, 11)

if not portHandler.openPort():
    print(f"Failed to open {DEVICENAME}. Check your COM port.")
    sys.exit(1)
if not portHandler.setBaudRate(BAUDRATE):
    print("Failed to set baudrate.")
    portHandler.closePort()
    sys.exit(1)

print(f"Connected on {DEVICENAME} at {BAUDRATE} baud.")

def read_positions():
    for scs_id in range(1, 5):
        groupSyncRead.addParam(scs_id)
    groupSyncRead.txRxPacket()

    pos_enc = [None] * 4
    still_moving = False
    for scs_id in range(1, 5):
        avail, err = groupSyncRead.isAvailable(scs_id, SMS_STS_PRESENT_POSITION_L, 11)
        if avail:
            pos_enc[scs_id - 1] = groupSyncRead.getData(scs_id, SMS_STS_PRESENT_POSITION_L, 2)
            if groupSyncRead.getData(scs_id, SMS_STS_MOVING, 1) == 1:
                still_moving = True
        if err:
            print(f"[ID:{scs_id}] Error:", packetHandler.getRxPacketError(err))
    groupSyncRead.clearParam()
    return pos_enc, still_moving

def move_to_pose(pose_deg):
    check_limits(pose_deg)
    enc_cmds = [deg_to_enc(d) for d in pose_deg]
    for scs_id in range(1, 5):
        packetHandler.SyncWritePosEx(scs_id, enc_cmds[scs_id - 1], TEST_SPEED, TEST_ACC)
    res = packetHandler.groupSyncWrite.txPacket()
    if res != COMM_SUCCESS:
        print("TxRx Error:", packetHandler.getTxRxResult(res))
    packetHandler.groupSyncWrite.clearParam()
    return enc_cmds

#