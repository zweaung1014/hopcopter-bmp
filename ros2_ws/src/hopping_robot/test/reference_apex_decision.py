"""hopcopter's apex decision as it was before JumpLib/hop_controller.py (git b0476e2e), verbatim.

The methods below are copied unchanged from hopcopter.py, so test_hop_controller_replay.py can run
them on a stand-in for the node and check that HopController decides exactly the same. Do not edit
them: they are the reference."""
# flake8: noqa
import math

import numpy as np
from scipy.spatial.transform import Rotation

from hopping_robot.JumpLib.heading import face_heading, tilt_rp
from hopping_robot.JumpLib.takeoff_solver import clearance_apex, tilt_of, unit
from hopping_robot.JumpLib.touchdown import march_touchdown


class ReferenceApex:
    def _ground_elevation_at(self, x, y, unseen=None):
        """Nearest-cell ground elevation at world (x, y) from the 2.5D map.

        Returns the last foot contact's ground when there is no map, the query falls
        outside it, or the cell is an obstacle (NaN on the wire). On a LiDAR map a NaN cell is
        unseen, and `unseen`, if given, is returned for it instead (the touchdown march passes
        the floor, so a fall over unseen ground goes on through it)."""
        if self._emap_data is None or self._emap_res <= 0.0:
            return self.current_ground_z
        res = self._emap_res
        nrows, ncols = self._emap_nrows, self._emap_ncols
        # grid_map index convention: index 0 sits at the max-x/max-y corner, so
        # increasing row/col index moves toward decreasing world x/y.
        ru = int(round(0.5 * (nrows - 1) - (x - self._emap_cx) / res))
        cu = int(round(0.5 * (ncols - 1) - (y - self._emap_cy) / res))
        if ru < 0 or ru >= nrows or cu < 0 or cu >= ncols:
            return self.current_ground_z
        rb = (ru + self._emap_inner_start) % nrows
        cb = (cu + self._emap_outer_start) % ncols
        z = self._emap_data[cb * nrows + rb]
        if not math.isfinite(z):
            return unseen if (self._emap_lidar and unseen is not None) else self.current_ground_z
        return float(z)

    def _is_unseen(self, x, y):
        """A LiDAR map's cell at (x, y) has no measured height."""
        return self._emap_lidar and math.isnan(self._ground_elevation_at(x, y, unseen=math.nan))

    def _world_velocity(self):
        """The odom twist rotated into the world frame (stage 0: it is body frame)."""
        R = Rotation.from_quat([self.ori_x, self.ori_y, self.ori_z, self.ori_w])
        return R.apply([self.vel_x, self.vel_y, self.vel_z])

    def _predict_touchdown(self, z, v, axis, abs_time):
        """The current fall's touchdown, from the CoM at height z moving at world velocity v, with
        the body z axis at touchdown `axis` (the foot lands off the CoM along it, and the fall's g'
        depends on its tilt). The fall is marched over the cached map to where the foot first meets
        the ground (JumpLib/touchdown.py), so a pad between the apex and a gap's floor is not
        missed. Returns the CoM touchdown (x, y), the fall height and time, the arrival velocity
        and the ground height there."""
        g_fall = self.hop_model.fall_g(tilt_of(axis))
        floor = min(self._emap_floor, self.current_ground_z)
        td = march_touchdown((self.pos_x, self.pos_y, z), v, axis, self.leg_length, g_fall,
                             lambda x, y: self._ground_elevation_at(x, y, unseen=floor), floor)
        self._last_td = td
        self.LSE.estimation_now(v[0], v[1], td.t, self.pos_x, self.pos_y, abs_time)
        w = max(-v[2], 0.0)
        # A touchdown on unseen ground (a miss; the planner never lands there) takes off from
        # the last foot contact's height, not the floor the march fell through to
        ground = self.current_ground_z if self._is_unseen(*td.foot) else td.ground
        return td.com, td.h, td.t, np.array([v[0], v[1], -(w + g_fall * td.t)]), ground

    def _lookahead_axis(self, j, v_land):
        """The body z axis expected at the touchdown on waypoint j, which sets where the foot lands
        relative to the CoM: the stance that turns the arrival v_land into the takeoff toward
        waypoint j + 1 (straight up at the last waypoint, which stops), under the tilt guard. That
        takeoff is estimated as a ballistic hop; its corrections move the axis by under a degree."""
        m = self.hop_model
        path = self.tracker.path
        if j + 1 < len(path):
            (x0, y0, _), (x1, y1, h1) = path[j], path[j + 1]
            dz = self._ground_elevation_at(x1, y1) - self._ground_elevation_at(x0, y0)
            t = math.sqrt(2.0 * h1 / m.g_up) + math.sqrt(2.0 * max(h1 - dz, 0.01) / m.g_down)
            v_leg = math.sqrt(m.eta) * float(np.linalg.norm(v_land))
            c = min(math.hypot(x1 - x0, y1 - y0) / t / v_leg, math.cos(m.alpha_min))
            d_out = unit(math.atan2(y1 - y0, x1 - x0), math.acos(c))
        else:
            d_out = np.array([0.0, 0.0, 1.0])
        d_out, _ = m.limit_tilt(v_land, d_out, self.landing_tilt_max)
        return m.stance(v_land, d_out)[0]

    def _solve_hop(self, d, foot, v_in, ground_p):
        """The next takeoff for decision d, from a foot touchdown at foot arriving at v_in.

        track/retry hops go to their waypoint at its target apex, re-checked for clearance from
        where the robot actually lands; goal/hold/idle hop in place at desired_rel_z. A hop the
        leg cannot fly, or one whose apex cannot clear the terrain, hops in place instead (the
        tracker then retries it, and holds after max_retries). The commanded takeoff then passes
        the braking tilt guard. Returns a dict for the command and the log."""
        m = self.hop_model
        up = np.array([0.0, 0.0, 1.0])
        if d.mode in ('track', 'retry'):
            x, y, h = self.tracker.path[d.land]
            target, j = np.array([x, y]), d.land
        else:
            target, h, j = np.array([d.aim_x, d.aim_y]), self.desired_rel_z, None
        dz = self._ground_elevation_at(*target) - ground_p
        # The foot lands off the CoM along the next landing attitude, which depends on the arrival
        # there: solve, look ahead, solve again
        z_next = up
        f = m.solve(foot, v_in, target, h, dz, z_next)
        if f.mode != 'pump' and j is not None:
            z_next = self._lookahead_axis(j, f.v_land)
            f = m.solve(foot, v_in, target, h, dz, z_next)
        raised = 0.0
        if f.mode != 'pump' and j is not None and self._emap_field is not None:
            need = clearance_apex(self._emap_field, self._emap_origin, self._emap_res, foot, target,
                                  ground_p, ground_p + dz, self.bottom_clearance,
                                  active_tol=self.clearance_active_tol, terrain=self._emap_grid,
                                  start_exempt=self.clearance_start_exempt)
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
        d_cmd, tilt_needed = m.limit_tilt(v_in, f.d_out, self.landing_tilt_max)
        f_cmd = f if tilt_needed <= self.landing_tilt_max else m.forward(foot, v_in, d_cmd, h + raised, dz, z_next)
        z_land, _, theta_v = m.stance(v_in, d_cmd)
        return {'f': f, 'f_cmd': f_cmd if f_cmd is not None else f, 'd_cmd': d_cmd,
                'z_land': z_land, 'theta_v': theta_v, 'tilt_needed': tilt_needed, 'apex': h + raised,
                'raised': raised, 'solve': solve, 'ground': ground_p}

    def _decide_and_steer(self, z_apex, v, yaw, abs_time):
        """At a steering apex: decide what the next hop aims at from where this flight will land,
        solve its takeoff, and command the landing attitude that launches it. The touchdown
        depends on the landing attitude (the foot lands off the CoM along it, and the fall's g'
        depends on its tilt), so decide and solve twice. Returns the decision and the log."""
        land_before = self.tracker.land
        decided = self._touchdown_since_decision or self._decision is None
        z_land = np.array([0.0, 0.0, 1.0])
        for _ in range(2):
            com, fall_h, fall_t, v_in, ground_p = self._predict_touchdown(z_apex, v, z_land, abs_time)
            foot = com - self.leg_length * z_land[:2]
            d = self.tracker.decide(*foot) if decided else self._decision
            hop = self._solve_hop(d, foot, v_in, ground_p)
            z_land = hop['z_land']
        if self._last_td.kind == 'edge':
            self.get_logger().warn(
                f"Apex: the foot is predicted to meet a surface from its side at "
                f"({foot[0]:.2f}, {foot[1]:.2f}), ground {ground_p:.2f}")
        if decided:
            prev = self._decision
            self.tracker.apply(d)
            self._decision = d
            self._touchdown_since_decision = False
            if prev is None or (prev.mode, prev.land) != (d.mode, d.land):
                msg = (f"Apex: landing at ({foot[0]:.2f}, {foot[1]:.2f}), {d.mode} -> aim at "
                       f"({d.aim_x:.2f}, {d.aim_y:.2f})"
                       + ("" if d.land is None else f", waypoint {d.land}")
                       + ("" if d.apex is None else f", apex {d.apex:.3f}")
                       + (f" ({d.reason})" if d.reason else ""))
                if d.mode in ('retry', 'hold'):
                    self.get_logger().warn(msg)
                else:
                    self.get_logger().info(msg)
        if hop['solve'] in ('pump', 'blocked', 'capped') or hop['raised'] > 0.0:
            self.get_logger().warn(
                f"Hop to ({d.aim_x:.2f}, {d.aim_y:.2f}): {hop['solve']}"
                + (f", apex raised {hop['raised']:.2f} for clearance" if hop['raised'] > 0.0 else "")
                + (f", hopping in place to {hop['apex']:.2f}" if hop['solve'] in ('pump', 'blocked') else ""))
        # Command the landing attitude that turns the arrival into the commanded leg takeoff. It is
        # kept as the world-frame axis and turned into roll and pitch every tick (tilt_rp, at the
        # current heading); the angles at this apex's heading are logged.
        self._z_land_cmd = hop['z_land']
        self.LJC.roll, self.LJC.pitch = tilt_rp(hop['z_land'], yaw)
        # Face the target of a hop that moves (not one in place, nor a small correction)
        if self.face_waypoint:
            self.desired_yaw = face_heading(d.mode, foot, (d.aim_x, d.aim_y), self.desired_yaw,
                                            self.face_min_dist)
        self.desired_x, self.desired_y = d.aim_x, d.aim_y
        hop.update({'decided': decided, 'land_before': land_before, 'foot': foot, 'fall_h': fall_h,
                    'fall_t': fall_t, 'v_in': v_in})
        self._publish_decision(d, hop, foot, ground_p)
        return d, hop
