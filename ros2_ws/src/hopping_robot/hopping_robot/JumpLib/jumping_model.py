import math

import numpy as np
from scipy.spatial.transform import Rotation

from hopping_robot.JumpLib.takeoff_solver import slerp


class InPlaneJumpingModel:
    def __init__(self, k1, k2):
        # Linear model: theta_v = k2 theta_l, independent of the landing speed
        self._k1 = k1
        self._k2 = k2

        # theta_l -> from - landing velocity to landing attitude
        # theta_v -> from - landing velocity to takeoff velocity
        self.theta_l = 0.0
        self.theta_v = 0.0
        self.p_dot_ld = 2.0
        self.p_dot_tk = 2.0

    def input_theta_l(self, theta_l, p_dot_ld):
        self.p_dot_ld = p_dot_ld
        self.p_dot_tk = self.p_dot_ld

        self.theta_l = theta_l
        self.theta_v = self._k2 * self.theta_l

    def input_theta_v(self, theta_v, p_dot_ld):
        self.theta_v = theta_v
        self.input_theta_l(self.theta_v / self._k2, p_dot_ld)


class JumpingModel3D:
    def __init__(self, model):
        self.model = model
        self.tol = 0.0001

    def fcn1(self, v_landing, v_takeoff_dir):
        p_dot_ld = np.linalg.norm(v_landing)

        # Find the rotation axis between landing and takeoff
        v_surface = np.cross(- v_landing, v_takeoff_dir)
        v_surface_norm = np.linalg.norm(v_surface)

        if v_surface_norm < self.tol:
            v_surface = np.array([1, 0, 0])
        else:
            v_surface = v_surface / v_surface_norm
        theta_v = math.atan2(v_surface_norm, np.dot(- v_landing, v_takeoff_dir))

        self.model.input_theta_v(theta_v, p_dot_ld)
        r = Rotation.from_rotvec(self.model.theta_l * v_surface)

        landing_attitude_z_b = r.apply(-v_landing) / np.linalg.norm(p_dot_ld)
        v_takeoff = v_takeoff_dir * self.model.p_dot_tk

        return landing_attitude_z_b, v_takeoff


# The stage-1 tilt guard the tests compare against (hopcopter keeps only its roll/pitch)
class LinearJumpingController:
    def __init__(self, high_ballistic_enable = True, model=None, g=9.81, velocity_gain = 0.85, normal_gain = 0.9):
        if model is None:
            self.model_2d = InPlaneJumpingModel(1.5, 2)
        else:
            self.model_2d = model
        self.JM3D = JumpingModel3D(self.model_2d)

        self.landing_velocity = np.array([0, 0, -2])
        self.takeoff_velocity = np.array([0, 0, 2])
        self.roll = 0.0
        self.pitch = 0.0

    def landing_tilt(self, takeoff_dir):
        """Landing tilt [rad] the stance model needs to turn this fall into takeoff_dir."""
        landing_attitude_z_b, _ = self.JM3D.fcn1(self.landing_velocity, takeoff_dir)
        return math.acos(max(-1.0, min(1.0, landing_attitude_z_b[2])))

    def limit_landing_tilt(self, tilt_max):
        """Braking tilt guard. If the planned takeoff needs a landing tilt above tilt_max [rad],
        rotate it toward continuing the arrival (the fall mirrored about the vertical, which
        needs the least tilt) until the tilt fits; the next hop brakes the rest. Returns the tilt
        the planned takeoff needed."""
        tilt_planned = self.landing_tilt(self.takeoff_velocity)
        if tilt_planned <= tilt_max:
            return tilt_planned
        v = self.landing_velocity
        u_continue = np.array([v[0], v[1], -v[2]]) / np.linalg.norm(v)
        u_plan = self.takeoff_velocity
        # bisect on how far to rotate; the tilt shrinks toward u_continue
        lo, hi = 0.0, 1.0
        for _ in range(20):
            mid = 0.5 * (lo + hi)
            if self.landing_tilt(slerp(u_plan, u_continue, mid)) > tilt_max:
                lo = mid
            else:
                hi = mid
        self.takeoff_velocity = slerp(u_plan, u_continue, hi)
        return tilt_planned


class LandingStateEstimator:
    def __init__(self, ):
        self.previous_landing_x = 0.0
        self.previous_landing_y = 0.0
        self.previous_landing_time = 0.0
        self.landing_x = 0.0
        self.landing_y = 0.0

    def update_landing_location(self, x, y, Abs_time):
        self.previous_landing_x = x
        self.previous_landing_y = y
        self.previous_landing_time = Abs_time

    def estimation_now(self, x_dot, y_dot, falling_time, x, y, t):
        """The landing (x, y) of a fall from (x, y) at (x_dot, y_dot) lasting falling_time."""
        self.landing_x = x + x_dot * falling_time
        self.landing_y = y + y_dot * falling_time
