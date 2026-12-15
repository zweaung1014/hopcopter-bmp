"""The classical hop controller's apex decision and hop cycle, without ROS (docs/RL_hopping.md, S2).

hopcopter (the ROS node) and hopsim (rl/hopsim, the MuJoCo training simulator) run this same code:

- `ElevationMap`: hopcopter's cached copy of /elevation_map, its ground lookups and the dilated
  field of the clearance re-check.
- `HopController`: the decision at each steering apex. It predicts the touchdown, decides the
  waypoint (WaypointTracker), solves the takeoff (HopModel), re-checks clearance, and applies the
  braking tilt guard. It returns the landing attitude to command.
- `HopCycle`: the 100 Hz tick of the jumping controller (hopcopter.RPYT_commands without its ROS
  and logging): the phase detector, the push, the commands in each phase, the zero-thrust tick
  at the apex, warm-up, and the yaw gate. hopsim runs it. hopcopter keeps its own tick loop and
  calls HopController at the apex. The parity test (test/test_hop_controller_replay.py) runs the
  pre-refactor hopcopter methods against HopController on the same inputs.

Plain numpy."""

import math
from collections import deque

import numpy as np

from .heading import face_heading, tilt_rp, yaw_rate_cmd
from .jumping_model import LandingStateEstimator
from .jumping_tools import JumpingStateTrackerOnboard
from .push_controller import PushController, push_accel
from .takeoff_solver import (HopModel, clearance_apex, composed_terrain, dilate, tilt_of, unit)
from .touchdown import march_touchdown
from .waypoint_tracker import WaypointTracker


class ElevationMap:
    """A 2.5D map in grid_map's layout (column-major, index 0 at the max-x/max-y corner, stored
    circularly from the start indices), as hopcopter receives it on /elevation_map."""

    def __init__(self, data, nrows, ncols, res, cx, cy, outer_start=0, inner_start=0, bound=None,
                 dilate_radius=0.18, lidar_steep_noise=0.02):
        self.data = np.asarray(data, dtype=np.float64)
        self.nrows, self.ncols, self.res = nrows, ncols, res
        self.cx, self.cy = cx, cy
        self.outer_start, self.inner_start = outer_start, inner_start
        self.lidar = bound is not None
        self.bound = None if bound is None else np.asarray(bound, dtype=np.float64)
        finite = self.data[np.isfinite(self.data)]
        self.floor = float(finite.min()) if finite.size else None
        # grid[ix, iy] with x and y increasing: grid_map's row ru = nrows - 1 - ix, col
        # cu = ncols - 1 - iy, both stored circularly from the start indices
        rb = (np.arange(nrows) + inner_start) % nrows
        cb = (np.arange(ncols) + outer_start) % ncols
        grid = self.data.reshape(ncols, nrows)[np.ix_(cb, rb)].T[::-1, ::-1]
        if self.lidar:
            # The planner's composed field: measured height, else the upper bound, else an
            # obstacle (NaN, which dilate() makes infinitely tall)
            b = self.bound.reshape(ncols, nrows)[np.ix_(cb, rb)].T[::-1, ::-1]
            grid = composed_terrain(grid, b)
        self.grid = grid
        noise = lidar_steep_noise if self.lidar else 0.0
        self.field = dilate(grid, res, dilate_radius, steep_noise=noise)
        self.origin = (cx - 0.5 * nrows * res, cy - 0.5 * ncols * res)

    @classmethod
    def from_grid(cls, grid, origin, res, **kw):
        """From grid[ix, iy] (x, y increasing) whose cell (0, 0) has its lower corner at origin."""
        grid = np.asarray(grid, dtype=np.float64)
        nrows, ncols = grid.shape
        data = grid[::-1, ::-1].T.reshape(-1)          # data[cu * nrows + ru]
        cx = origin[0] + 0.5 * nrows * res
        cy = origin[1] + 0.5 * ncols * res
        return cls(data, nrows, ncols, res, cx, cy, **kw)

    def ground_at(self, x, y, fallback, unseen=None):
        """Nearest-cell ground at world (x, y) (hopcopter._ground_elevation_at): fallback (the last
        foot contact's ground) off the map or on an obstacle; on a LiDAR map a NaN cell is unseen
        and returns `unseen` if given."""
        res = self.res
        if res <= 0.0:
            return fallback
        nrows, ncols = self.nrows, self.ncols
        ru = int(round(0.5 * (nrows - 1) - (x - self.cx) / res))
        cu = int(round(0.5 * (ncols - 1) - (y - self.cy) / res))
        if ru < 0 or ru >= nrows or cu < 0 or cu >= ncols:
            return fallback
        rb = (ru + self.inner_start) % nrows
        cb = (cu + self.outer_start) % ncols
        z = self.data[cb * nrows + rb]
        if not math.isfinite(z):
            return unseen if (self.lidar and unseen is not None) else fallback
        return float(z)


class HopController:
    """The steering-apex decision of the classical controller (hopcopter's _predict_touchdown,
    _lookahead_axis, _solve_hop and _decide_and_steer). Constants are hopcopter's."""

    def __init__(self, leg_length=0.366, g_flight=9.55, desired_rel_z=0.8, face_waypoint=True):
        self.leg_length = leg_length
        self.hop_model = HopModel(leg=leg_length, g_up=g_flight, g_down=g_flight)
        self.tracker = WaypointTracker(reach=0.8, max_retries=2)
        self.LSE = LandingStateEstimator()
        self.landing_tilt_max = math.radians(20.0)
        self.desired_rel_z = desired_rel_z
        self.bottom_clearance = 0.2
        self.side_clearance = 0.03
        self.robot_radius = 0.15
        self.lidar_steep_noise = 0.02
        self.apex_clear_margin = 0.01
        self.clearance_active_tol = 0.05
        self.clearance_start_exempt = 0.15 + 0.03 + 0.1 * math.sqrt(2.0) / 2.0
        self.apex_raise_max = 0.5
        self.pump_apex_max = 1.5
        self.face_waypoint = face_waypoint
        self.face_min_dist = 0.5
        self.current_ground_z = 0.0
        self.emap = None
        self._decision = None
        self._touchdown_since_decision = True
        self._last_td = None

    # ---- the map ----

    def set_map(self, emap):
        """Cache a map. One with no finite cell takes the last foot contact's ground as its floor."""
        if emap.floor is None:
            emap.floor = self.current_ground_z
        self.emap = emap

    def map_from_grid(self, grid, origin, res, bound=None):
        self.set_map(ElevationMap.from_grid(grid, origin, res, bound=bound,
                                            dilate_radius=self.robot_radius + self.side_clearance,
                                            lidar_steep_noise=self.lidar_steep_noise))

    @property
    def emap_floor(self):
        """The lowest ground on the map: the touchdown march ends there."""
        return 0.0 if self.emap is None else self.emap.floor

    def ground_at(self, x, y, unseen=None):
        if self.emap is None:
            return self.current_ground_z
        return self.emap.ground_at(x, y, self.current_ground_z, unseen)

    def is_unseen(self, x, y):
        return self.emap is not None and self.emap.lidar and math.isnan(self.ground_at(x, y, unseen=math.nan))

    # ---- the apex decision ----

    def predict_touchdown(self, pos_xy, z, v, axis, abs_time):
        """The current fall's touchdown, from the CoM at (pos_xy, z) moving at world velocity v,
        with the body z axis at touchdown `axis`, marched over the map (JumpLib/touchdown.py).
        Returns the CoM touchdown (x, y), the fall height and time, the arrival velocity and the
        ground height there."""
        g_fall = self.hop_model.fall_g(tilt_of(axis))
        floor = min(self.emap_floor, self.current_ground_z)
        td = march_touchdown((pos_xy[0], pos_xy[1], z), v, axis, self.leg_length, g_fall,
                             lambda x, y: self.ground_at(x, y, unseen=floor), floor)
        self._last_td = td
        self.LSE.estimation_now(v[0], v[1], td.t, pos_xy[0], pos_xy[1], abs_time)
        w = max(-v[2], 0.0)
        # A touchdown on unseen ground (a miss; the planner never lands there) takes off from
        # the last foot contact's height, not the floor the march fell through to
        ground = self.current_ground_z if self.is_unseen(*td.foot) else td.ground
        return td.com, td.h, td.t, np.array([v[0], v[1], -(w + g_fall * td.t)]), ground

    def lookahead_axis(self, j, v_land):
        """The body z axis expected at the touchdown on waypoint j: the stance that turns the
        arrival v_land into the takeoff toward waypoint j + 1 (straight up at the last), under the
        tilt guard."""
        m = self.hop_model
        path = self.tracker.path
        if j + 1 < len(path):
            (x0, y0, _), (x1, y1, h1) = path[j], path[j + 1]
            dz = self.ground_at(x1, y1) - self.ground_at(x0, y0)
            t = math.sqrt(2.0 * h1 / m.g_up) + math.sqrt(2.0 * max(h1 - dz, 0.01) / m.g_down)
            v_leg = math.sqrt(m.eta) * float(np.linalg.norm(v_land))
            c = min(math.hypot(x1 - x0, y1 - y0) / t / v_leg, math.cos(m.alpha_min))
            d_out = unit(math.atan2(y1 - y0, x1 - x0), math.acos(c))
        else:
            d_out = np.array([0.0, 0.0, 1.0])
        d_out, _ = m.limit_tilt(v_land, d_out, self.landing_tilt_max)
        return m.stance(v_land, d_out)[0]

    def clearance_need(self, foot, target, ground_p, dz):
        """The least apex at which the hop from foot to target passes the planner's clearance test
        on this map (-inf when nothing constrains it)."""
        if self.emap is None:
            return -math.inf
        return clearance_apex(self.emap.field, self.emap.origin, self.emap.res, foot, target,
                              ground_p, ground_p + dz, self.bottom_clearance,
                              active_tol=self.clearance_active_tol, terrain=self.emap.grid,
                              start_exempt=self.clearance_start_exempt)

    def solve_hop(self, d, foot, v_in, ground_p):
        """The next takeoff for decision d, from a foot touchdown at foot arriving at v_in
        (hopcopter._solve_hop). Returns a dict for the command and the log."""
        m = self.hop_model
        up = np.array([0.0, 0.0, 1.0])
        if d.mode in ('track', 'retry'):
            x, y, h = self.tracker.path[d.land]
            target, j = np.array([x, y]), d.land
        else:
            target, h, j = np.array([d.aim_x, d.aim_y]), self.desired_rel_z, None
        dz = self.ground_at(*target) - ground_p
        z_next = up
        f = m.solve(foot, v_in, target, h, dz, z_next)
        if f.mode != 'pump' and j is not None:
            z_next = self.lookahead_axis(j, f.v_land)
            f = m.solve(foot, v_in, target, h, dz, z_next)
        raised = 0.0
        if f.mode != 'pump' and j is not None and self.emap is not None:
            need = self.clearance_need(foot, target, ground_p, dz)
            if need > f.apex:
                raised = need + self.apex_clear_margin - h
                if raised > self.apex_raise_max:
                    f.mode, f.v_h_need = 'blocked', None
                else:
                    f = m.solve(foot, v_in, target, h + raised, dz, z_next)
        solve = f.mode
        if f.mode in ('pump', 'blocked'):
            # Hop in place, high enough that the leg can fly the hop from the next landing
            h_in = m.pump_height(f.v_h_need) + 0.05 if f.v_h_need else h
            h = min(max(h_in, self.desired_rel_z), self.pump_apex_max)
            raised, target, dz, z_next = 0.0, foot, 0.0, up
            f = m.solve(foot, v_in, target, h, dz, z_next)
        if f.d_out is None:
            # Not even a hop in place can be flown from this arrival: it has almost no speed (an
            # apex detected near the ground; the push is below hover). Land level. Before the
            # refactor this raised TypeError in limit_tilt and stopped hopcopter's control timer.
            return {'f': f, 'f_cmd': f, 'd_cmd': up, 'z_land': up, 'theta_v': 0.0, 'tilt_needed': 0.0,
                    'apex': h + raised, 'raised': raised, 'solve': 'stall', 'ground': ground_p,
                    'target': target, 'dz': dz, 'z_next': up}
        d_cmd, tilt_needed = m.limit_tilt(v_in, f.d_out, self.landing_tilt_max)
        f_cmd = f if tilt_needed <= self.landing_tilt_max else m.forward(foot, v_in, d_cmd, h + raised, dz, z_next)
        z_land, _, theta_v = m.stance(v_in, d_cmd)
        return {'f': f, 'f_cmd': f_cmd if f_cmd is not None else f, 'd_cmd': d_cmd,
                'z_land': z_land, 'theta_v': theta_v, 'tilt_needed': tilt_needed, 'apex': h + raised,
                'raised': raised, 'solve': solve, 'ground': ground_p, 'target': target, 'dz': dz,
                'z_next': z_next}

    def decide_and_steer(self, pos_xy, z_apex, v, abs_time):
        """At a steering apex: decide what the next hop aims at from where this flight will land,
        solve its takeoff, and commit the decision (hopcopter._decide_and_steer without the
        logging and the commands). Returns (decision, hop, prev_decision); hop['z_land'] is the
        landing attitude to command."""
        land_before = self.tracker.land
        decided = self._touchdown_since_decision or self._decision is None
        z_land = np.array([0.0, 0.0, 1.0])
        for _ in range(2):
            com, fall_h, fall_t, v_in, ground_p = self.predict_touchdown(pos_xy, z_apex, v, z_land, abs_time)
            foot = com - self.leg_length * z_land[:2]
            d = self.tracker.decide(*foot) if decided else self._decision
            hop = self.solve_hop(d, foot, v_in, ground_p)
            z_land = hop['z_land']
        prev = self._decision
        if decided:
            self.tracker.apply(d)
            self._decision = d
            self._touchdown_since_decision = False
        hop.update({'decided': decided, 'land_before': land_before, 'foot': foot, 'fall_h': fall_h,
                    'fall_t': fall_t, 'v_in': v_in, 'td_kind': self._last_td.kind})
        return d, hop, prev


class HopCycle:
    """The jumping controller's 100 Hz tick (hopcopter.RPYT_commands' jumping branch), for hopsim.

    Feed it the latest sensor values each tick (step()). It returns the legacy commander's
    (roll deg, pitch deg, yaw rate deg/s CCW, thrust PWM). velocity_source 'diff' is today's
    controller: the phase detector differentiates z over two ticks and the push over consecutive
    odometry stamps. 'odom' takes the vertical speed from the odometry's twist (the shared
    estimator: classical+ on the `hardware` branch's name). An optional `policy(cycle, d, hop)`
    called at each steering apex may change the hop (the RL residual); it returns the hop.
    """

    def __init__(self, ctrl=None, velocity_source='diff', yaw_gate='push', desired_yaw=0.0,
                 warmup_touchdowns=2, policy=None):
        self.ctrl = ctrl or HopController()
        self.velocity_source = velocity_source
        self.policy = policy
        self.G = 9.6
        self.g_flight = 9.55
        self.thrust_push = 30000
        self.hop_mass = 0.3609
        self.JSTO = JumpingStateTrackerOnboard(acc_z_up_limit=2.0, z_dot_limit=0.2, controller_engage_time_auto=True,
                                               controller_engage_time=0.16, powered_climbing_end_timer=0.0,
                                               powered_failing_begin_timer=0.15)
        self.push = PushController(push_accel(self.thrust_push, self.hop_mass), z_lo=self.ctrl.leg_length,
                                   g_coast=self.g_flight, t_lead=0.026, t_max=0.4, v_min=1.0)
        self.yaw_gate = yaw_gate
        self.yaw_kp, self.yaw_rate_max = 90.0, 60.0
        self.yaw_level_tilt = math.radians(3.0)
        self.yaw_brake_accel = 200.0
        self.desired_yaw = desired_yaw
        self.warmup_touchdowns = warmup_touchdowns
        self.min_fall_time = 0.15
        self.steering_enabled = False
        self.ready_to_drop = True
        self.hop_number = 0
        self.desired_z = self.ctrl.desired_rel_z
        self._z_land_cmd = np.array([0.0, 0.0, 1.0])
        self._reset_attitude_pid = False
        self._apex_abs_time = -math.inf
        self._arc_max_z = None
        self._diff_z = deque([(0.0, 0.0)] * 2, maxlen=2)   # Differentiator(diff_steps=2)
        self._diff_rate = 0.0
        self._odom_prev = None
        self.dvel_z = 0.0
        self.push_on = False
        self.events = []            # ('apex', dict) and ('touchdown', dict), drained by the caller
        self.apex_event = None      # the apex being decided, for the policy hook

    def _diff_step(self, z, t):
        t0, z0 = self._diff_z[0]
        dt = t - t0
        if dt != 0:
            self._diff_rate = (z - z0) / dt
            self._diff_z.append((t, z))
        return self._diff_rate

    def odom(self, stamp, pos, quat, twist_body):
        """One odometry message: the controller's state estimate (pose, body-frame twist)."""
        self.pos = np.asarray(pos, dtype=float)
        self.quat = np.asarray(quat, dtype=float)         # (x, y, z, w)
        self.twist = np.asarray(twist_body, dtype=float)
        if self.velocity_source == 'odom':
            self.dvel_z = float(self.world_velocity()[2])
        elif self._odom_prev is not None:
            dt = stamp - self._odom_prev[0]
            if dt > 0.0:
                self.dvel_z = (self.pos[2] - self._odom_prev[1]) / dt
        self._odom_prev = (stamp, self.pos[2])
        self.odom_stamp = stamp

    def imu(self, acc_z, stamp):
        """One IMU sample (1 kHz): the body z specific force [m/s^2]."""
        self.az = acc_z / self.G
        self.push.imu(acc_z, stamp)

    def rotation(self):
        x, y, z, w = self.quat
        return np.array([
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])

    def world_velocity(self):
        return self.rotation() @ self.twist

    def heading(self):
        x, y, z, w = self.quat
        return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))

    def _yaw_rate_cap(self, state, push_active):
        if self.yaw_gate == 'always' or push_active:
            return self.yaw_rate_max
        if state == 3 and self.yaw_gate == 'climb':
            t_apex = max(0.0, self.dvel_z) / self.g_flight
            return min(self.yaw_rate_max, self.yaw_brake_accel * t_apex)
        if state == 1 and tilt_of(self._z_land_cmd) < self.yaw_level_tilt:
            return self.yaw_rate_max
        return 0.0

    def step(self, abs_time, z_filtered):
        """One 100 Hz tick at controller time abs_time [s]; z_filtered is hopcopter's Z_f (the
        IIR-filtered pose z), taken at the apex. Returns (roll, pitch, yaw_rate, thrust)."""
        c = self.ctrl
        yaw = self.heading()
        z_dot = self.dvel_z if self.velocity_source == 'odom' else self._diff_step(self.pos[2], abs_time)
        J = self.JSTO
        J.step(self.az, z_dot)
        cos_tilt = 1.0 - 2.0 * (self.quat[0] ** 2 + self.quat[1] ** 2)
        self.push_on = self.push.step(self.odom_stamp, J.jumping_state, self.pos[2], self.dvel_z,
                                      cos_tilt, self.desired_z)
        if self._arc_max_z is None or self.pos[2] > self._arc_max_z:
            self._arc_max_z = self.pos[2]
        if self.ready_to_drop:
            J.init()
            if J.jumping_state_old == 1 and J.jumping_state == 2:
                self.ready_to_drop = False
        if J.jumping_state == 2 and J.jumping_state_old in (1, 3):
            if abs_time - self._apex_abs_time >= self.min_fall_time:
                c._touchdown_since_decision = True
        if J.jumping_state_old == 1 and J.jumping_state == 2:          # landing
            foot = self.pos - c.leg_length * self.rotation()[:, 2]
            c.current_ground_z = float(foot[2])
            self.hop_number += 1
            self.events.append(('touchdown', {'t': abs_time, 'foot': foot, 'hop_number': self.hop_number}))
            self._arc_max_z = self.pos[2]
        if J.jumping_state_old == 3 and J.jumping_state == 1:          # apex
            if not self.steering_enabled and self.hop_number >= self.warmup_touchdowns:
                self.steering_enabled = True
            self._apex_abs_time = abs_time
            self._reset_attitude_pid = True
            climb = self.push.pop_climb()
            climb_apex = self._arc_max_z - self.push.z_lo
            v_world = self.world_velocity()
            ev = {'t': abs_time, 'climb': climb, 'climb_apex': climb_apex, 'pos': self.pos.copy(),
                  'z_f': z_filtered, 'v': v_world, 'steered': self.steering_enabled}
            if self.steering_enabled:
                d, hop, prev = c.decide_and_steer(self.pos[:2], z_filtered, v_world, abs_time)
                if self.policy is not None:
                    self.apex_event = ev            # the hook reads z_f and the climb from it
                    hop = self.policy(self, d, hop)
                target_apex, ground = hop['apex'], hop['ground']
                self._z_land_cmd = hop['z_land']
                if c.face_waypoint:
                    self.desired_yaw = face_heading(d.mode, hop['foot'], (d.aim_x, d.aim_y),
                                                    self.desired_yaw, c.face_min_dist)
                ev.update({'decision': d, 'hop': hop})
            else:
                _, fall_h, fall_t, v_in, ground = c.predict_touchdown(
                    self.pos[:2], z_filtered, v_world, np.array([0.0, 0.0, 1.0]), abs_time)
                self._z_land_cmd = np.array([0.0, 0.0, 1.0])
                target_apex = c.desired_rel_z
                ev.update({'decision': None, 'hop': None, 'fall_t': fall_t, 'v_in': v_in})
            self.desired_z = target_apex + ground
            ev.update({'target_apex': target_apex, 'ground': ground})
            self.events.append(('apex', ev))
        push_active = False
        state = J.jumping_state
        if state == 1:
            roll, pitch = tilt_rp(self._z_land_cmd, yaw)
            thrust = 1000
            if self._reset_attitude_pid:
                thrust = 0
                self._reset_attitude_pid = False
        elif state == 3 and self.push_on:
            roll, pitch, thrust = 0.0, 0.0, self.thrust_push
            push_active = True
        else:
            roll, pitch, thrust = 0.0, 0.0, 1000
        if self.ready_to_drop:
            roll, pitch, thrust = 0.0, 0.0, 1000
            push_active = False
        cap = self._yaw_rate_cap(state, push_active)
        yaw_rate = yaw_rate_cmd(self.desired_yaw, yaw, self.yaw_kp, cap)
        self.push_active = push_active
        return roll, pitch, yaw_rate, thrust
