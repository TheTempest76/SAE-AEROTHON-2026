"""Stand-in for the Cube Orange+ / ArduPilot GUIDED mode.

This runs inside the simulator so that mission code on the Jetson only ever sends the
same kind of high-level setpoints it will send to ArduPilot through MAVROS
(position or velocity + yaw). On the real drone ArduPilot does this job.

Cascade (same structure as ArduPilot's AC_PosControl / AC_AttitudeControl):
    position P -> velocity PID -> acceleration -> thrust vector + yaw
    -> geometric attitude PD (SO(3)) -> body torques -> motor mixer
"""
import math

import numpy as np

G = 9.81


def _vee(m):
    return np.array([m[2, 1], m[0, 2], m[1, 0]])


def wrap_pi(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def yaw_from_R(R):
    return math.atan2(R[1, 0], R[0, 0])


class Mode:
    DISARMED = "DISARMED"
    IDLE = "IDLE"            # armed, motors at idle, waiting for a setpoint
    POSITION = "POSITION"    # GUIDED position setpoint
    VELOCITY = "VELOCITY"    # GUIDED velocity setpoint
    LAND = "LAND"


class FlightController:
    def __init__(self, mass, inertia, allocation, max_thrust, idle_thrust, params):
        self.mass = mass
        self.J = np.array(inertia)
        self.A_inv = np.linalg.inv(allocation)
        self.max_thrust = max_thrust
        self.idle_thrust = idle_thrust
        self.p = params
        self.reset()

    def reset(self):
        self.mode = Mode.DISARMED
        self.pos_sp = np.zeros(3)
        self.vel_sp_cmd = np.zeros(3)
        self.yaw_sp = 0.0          # slewed yaw actually used by the attitude loop
        self.yaw_target = 0.0      # commanded yaw
        self.yaw_rate_cmd = None
        self.last_vel_cmd_t = -1e9
        self.vel_int = np.zeros(3)
        self.land_xy = np.zeros(2)
        self.landed_t = 0.0
        self.motors = np.zeros(4)

    # ------------------------------------------------------------- commands
    def arm(self, state):
        if self.mode == Mode.DISARMED:
            self.mode = Mode.IDLE
            self.pos_sp = state["pos"].copy()
            self.yaw_sp = self.yaw_target = yaw_from_R(state["R"])
            self.vel_int[:] = 0
        return True

    def disarm(self):
        self.mode = Mode.DISARMED
        return True

    def set_position(self, pos, yaw=None):
        if self.mode in (Mode.DISARMED, Mode.LAND):  # like ArduPilot: GUIDED targets are ignored in LAND
            return False
        self.mode = Mode.POSITION
        self.pos_sp = np.array(pos, float)
        if yaw is not None:
            self.yaw_target = yaw
        return True

    def set_velocity(self, vel, yaw_rate=None, t=0.0):
        if self.mode in (Mode.DISARMED, Mode.LAND):
            return False
        if self.mode != Mode.VELOCITY:
            self.pos_sp = None
        self.mode = Mode.VELOCITY
        self.vel_sp_cmd = np.array(vel, float)
        self.yaw_rate_cmd = yaw_rate
        self.last_vel_cmd_t = t
        return True

    def land(self, state):
        if self.mode in (Mode.DISARMED,):
            return False
        self.mode = Mode.LAND
        self.land_xy = state["pos"][:2].copy()
        self.landed_t = 0.0
        return True

    # ------------------------------------------------------------- control
    def update(self, dt, t, state):
        """state: pos, vel (world ENU), R (body->world), omega (body), agl (m), on_ground (bool)."""
        p = self.p
        if self.mode == Mode.DISARMED:
            self.motors[:] = 0
            return self.motors
        if self.mode == Mode.IDLE:
            self.motors[:] = self.idle_thrust
            return self.motors

        pos, vel, R = state["pos"], state["vel"], state["R"]

        # ---- outer loop: velocity setpoint
        if self.mode == Mode.POSITION:
            v_sp = np.array(p["pos_kp"]) * (self.pos_sp - pos)
        elif self.mode == Mode.VELOCITY:
            if t - self.last_vel_cmd_t > p["setpoint_timeout"]:
                # stale command -> brake and hold (like ArduPilot's GUIDED timeout)
                if self.pos_sp is None:
                    self.pos_sp = pos.copy()
                v_sp = np.array(p["pos_kp"]) * (self.pos_sp - pos)
            else:
                self.pos_sp = None
                v_sp = self.vel_sp_cmd.copy()
            if self.yaw_rate_cmd is not None:
                self.yaw_target = wrap_pi(self.yaw_target + self.yaw_rate_cmd * dt)
        else:  # LAND
            v_sp = np.zeros(3)
            v_sp[:2] = np.array(p["pos_kp"][:2]) * (self.land_xy - pos[:2])
            v_sp[2] = -(p["land_speed_final"] if state["agl"] < 1.0 else p["land_speed"])

        # limits
        vxy = np.linalg.norm(v_sp[:2])
        if vxy > p["max_vel_xy"]:
            v_sp[:2] *= p["max_vel_xy"] / vxy
        v_sp[2] = np.clip(v_sp[2], -p["max_vel_down"], p["max_vel_up"])

        # ---- velocity PID -> acceleration
        ev = v_sp - vel
        if not state["on_ground"]:
            self.vel_int += ev * dt
            self.vel_int = np.clip(self.vel_int, -3.0, 3.0)
        a_sp = np.array(p["vel_kp"]) * ev + np.array(p["vel_ki"]) * self.vel_int
        axy = np.linalg.norm(a_sp[:2])
        if axy > p["max_acc_xy"]:
            a_sp[:2] *= p["max_acc_xy"] / axy

        # ---- yaw slew limit (ArduPilot ATC_SLEW_YAW): big yaw steps turn smoothly, shortest way
        max_dyaw = math.radians(p["yaw_rate_max_deg"]) * dt
        self.yaw_sp = wrap_pi(self.yaw_sp + np.clip(wrap_pi(self.yaw_target - self.yaw_sp), -max_dyaw, max_dyaw))

        # ---- thrust vector with tilt limit
        F = self.mass * (a_sp + np.array([0, 0, G]))
        F[2] = max(F[2], 0.15 * self.mass * G)
        max_h = F[2] * math.tan(math.radians(p["max_tilt_deg"]))
        fh = np.linalg.norm(F[:2])
        if fh > max_h:
            F[:2] *= max_h / fh

        b3 = F / np.linalg.norm(F)
        b1c = np.array([math.cos(self.yaw_sp), math.sin(self.yaw_sp), 0.0])
        b2 = np.cross(b3, b1c)
        b2 /= np.linalg.norm(b2)
        b1 = np.cross(b2, b3)
        Rd = np.column_stack([b1, b2, b3])
        thrust = float(F @ R[:, 2])

        # ---- attitude (Lee et al. geometric controller)
        eR = 0.5 * _vee(Rd.T @ R - R.T @ Rd)
        w = state["omega"]
        alpha = -np.array(p["att_kp"]) * eR - np.array(p["att_kd"]) * w
        tau = self.J @ alpha + np.cross(w, self.J @ w)

        # ---- LAND: disarm after touchdown
        if self.mode == Mode.LAND and state["on_ground"] and abs(vel[2]) < 0.15:
            self.landed_t += dt
            if self.landed_t > 1.0:
                self.mode = Mode.DISARMED
                self.motors[:] = 0
                return self.motors

        self.motors = self._mix(thrust, tau)
        return self.motors

    def _mix(self, thrust, tau):
        f = self.A_inv @ np.array([thrust, tau[0], tau[1], tau[2]])
        if f.min() < 0 or f.max() > self.max_thrust:
            # give up yaw authority first, like ArduPilot's motor mixer
            f = self.A_inv @ np.array([thrust, tau[0], tau[1], 0.2 * tau[2]])
        return np.clip(f, 0.0, self.max_thrust)
