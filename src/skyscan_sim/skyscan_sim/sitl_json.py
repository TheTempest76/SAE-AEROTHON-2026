"""MuJoCo as the physics backend of ArduPilot SITL ("JSON" model).

    arducopter --model JSON:127.0.0.1 ...

Protocol (libraries/SITL/SIM_JSON.cpp): every physics frame SITL sends a binary UDP packet
to port 9002 with the servo outputs; the physics side steps 1/frame_rate seconds and answers
with one JSON line holding time, IMU, position, attitude and velocity. SITL waits for the
answer (lock-step), so the simulation can never drift from the autopilot.

Frames: ArduPilot wants NED world / FRD body; the sim is ENU world / FLU body.
"""
import json
import math
import socket
import struct

import numpy as np

MAGIC_16 = 18458
MAGIC_32 = 29569
FMT_16 = "<HHI16H"
FMT_32 = "<HHI32H"

T_ENU_NED = np.array([[0.0, 1, 0], [1, 0, 0], [0, 0, -1]])  # swaps E/N, flips z (its own inverse)
F_FLU_FRD = np.diag([1.0, -1, -1])                        # its own inverse


class ServoPacket:
    __slots__ = ("frame_rate", "frame_count", "pwm")

    def __init__(self, frame_rate, frame_count, pwm):
        self.frame_rate, self.frame_count, self.pwm = frame_rate, frame_count, pwm


class ArduPilotJSON:
    def __init__(self, port=9002, bind="0.0.0.0"):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((bind, port))
        self.sock.settimeout(0.05)
        self.addr = None
        self.last_frame = -1
        self.connected = False
        self._last_reply = None

    def recv(self):
        """Next new servo packet, or None on timeout / duplicate."""
        try:
            data, addr = self.sock.recvfrom(256)
        except socket.timeout:
            return None
        if len(data) == struct.calcsize(FMT_16):
            magic, rate, count, *pwm = struct.unpack(FMT_16, data)
            if magic != MAGIC_16:
                return None
        elif len(data) == struct.calcsize(FMT_32):
            magic, rate, count, *pwm = struct.unpack(FMT_32, data)
            if magic != MAGIC_32:
                return None
        else:
            return None
        self.addr = addr
        if count < self.last_frame:  # SITL restarted
            self.last_frame = -1
        if count == self.last_frame:  # SITL resent (lost reply): answer again, do not step
            if self._last_reply is not None:
                self.sock.sendto(self._last_reply, addr)
            return None
        self.last_frame = count
        self.connected = True
        return ServoPacket(rate, count, pwm)

    def send(self, fdm):
        if self.addr is not None:
            self._last_reply = (json.dumps(fdm, separators=(",", ":")) + "\n").encode("ascii")
            self.sock.sendto(self._last_reply, self.addr)

    @staticmethod
    def fdm_from_state(t, pos_enu, vel_enu, R_enu_flu, gyro_flu, accel_flu, rng=None):
        """Build the JSON reply from sim state (ENU/FLU) -> ArduPilot (NED/FRD)."""
        R = T_ENU_NED @ R_enu_flu @ F_FLU_FRD  # body FRD -> world NED
        roll = math.atan2(R[2, 1], R[2, 2])
        pitch = -math.asin(max(-1.0, min(1.0, R[2, 0])))
        yaw = math.atan2(R[1, 0], R[0, 0])
        fdm = {
            "timestamp": t,
            "imu": {"gyro": list(F_FLU_FRD @ gyro_flu), "accel_body": list(F_FLU_FRD @ accel_flu)},
            "position": list(T_ENU_NED @ pos_enu),
            "attitude": [roll, pitch, yaw],
            "velocity": list(T_ENU_NED @ vel_enu),
        }
        if rng is not None and rng >= 0:
            fdm["rng_1"] = float(rng)
        return fdm
