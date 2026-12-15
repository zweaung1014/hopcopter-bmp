"""One hopcopter episode in hopsim: the robot (sim.py), a state path (noise.py), and the classical
hop cycle (JumpLib/hop_controller.py), optionally with an RL policy at the apex.

Controllers (docs/RL_hopping.md, section 8):
  C0  classical as today: the phase detector and push differentiate the pose (velocity_source
      'diff'), on the raw pose stream
  C1  classical+: the shared estimator ('est' path) and its velocity (velocity_source 'odom')
  C2  C1 with its guards tuned for noise (landing tilt cap, apex margin; tuned at N1)
  R1  C1 plus the RL residual at the apex;  R2  C1 with the full RL action

Everything scored here comes from the simulator's truth, never from the controller's estimate."""

import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, os.path.join(REPO, 'ros2_ws', 'src', 'hopping_robot'))

from hopping_robot.JumpLib.heading import tilt_rp  # noqa: E402
from hopping_robot.JumpLib.hop_controller import HopController, HopCycle  # noqa: E402
from hopping_robot.JumpLib.takeoff_solver import tilt_of  # noqa: E402
from hopping_robot.RisLib.IIR2Filter import IIR2Filter  # noqa: E402

from . import terrain  # noqa: E402
from .noise import make_path  # noqa: E402
from .sim import HopSim, randomize as sim_randomize  # noqa: E402

PATHS_DIR = os.path.join(REPO, 'rl', 'paths')
GOAL_TOL = 0.25     # a course succeeds on two consecutive goal hops landing within this of the goal [m]
ATT_HEADER = ['timestamp', 'jumping_state', 'hop_number', 'des_roll_deg', 'des_pitch_deg', 'des_yaw_deg',
              'act_roll_deg', 'act_pitch_deg', 'act_yaw_deg', 'odom_stamp', 'pos_x', 'pos_y', 'pos_z',
              'diff_vx', 'diff_vy', 'diff_vz', 'odom_vx', 'odom_vy', 'odom_vz', 'imu_stamp', 'imu_az',
              'thrust_cmd', 'push', 'motor_m1', 'motor_m2', 'motor_m3', 'motor_m4', 'motor_fw_ms',
              'cf_pose_stamp', 'cf_x', 'cf_y', 'cf_z', 'cf_roll_deg', 'cf_pitch_deg', 'cf_yaw_deg',
              'yaw_rate_cmd']

CONTROLLERS = {
    'C0': dict(state='raw', velocity_source='diff'),
    'C1': dict(state='est', velocity_source='odom'),
    'C2': dict(state='est', velocity_source='odom', tuned=True),
    'R1': dict(state='est', velocity_source='odom', rl='residual'),
    'R2': dict(state='est', velocity_source='odom', rl='full'),
}
# C2's noise-tuned guards (set by rl/tune_c2.py at N1; see experiment_results/experiment_1)
C2_TUNING = {'landing_tilt_max_deg': 20.0, 'apex_margin': 0.0}
C2_FILE = os.path.join(REPO, 'rl', 'c2_tuning.json')
if os.path.exists(C2_FILE):
    with open(C2_FILE) as _f:
        C2_TUNING.update({k: v for k, v in json.load(_f).items() if k in C2_TUNING})


def load_path(name):
    with open(os.path.join(PATHS_DIR, f'{name}.json')) as f:
        return json.load(f)


class Episode:
    """Runs one episode. `course` is a dict: scenario, waypoints [(x, y, apex)] or None (hop in
    place), start (x, y), and duration [s] for in-place courses."""

    def __init__(self, course, controller='C1', level='N0', seed=0, params=None, policy=None,
                 max_hops=40, noise_scale=1.0, att_csv=None, randomize=1.0, c2=None):
        self.course = course
        self.controller = controller
        self.level = level
        self.rng = np.random.default_rng(seed)
        cfg = CONTROLLERS[controller]
        scen = course['scenario']
        self.scenario = scen
        phys = sim_randomize(self.rng, randomize) if randomize > 0 else {}
        phys.update(params or {})
        self.phys = phys
        self.sim = HopSim(scen, phys)
        sx, sy = course.get('start', (0.0, 0.0))
        # Start jitter: +-3 cm, +-5 deg of heading, the drop height +-5 cm
        jx, jy = (self.rng.uniform(-0.03, 0.03, 2) * randomize) if randomize > 0 else (0.0, 0.0)
        yaw0 = math.radians(self.rng.uniform(-5.0, 5.0) * randomize) if randomize > 0 else 0.0
        z0 = terrain.start_ground(scen) + 1.34 + (self.rng.uniform(-0.05, 0.05) * randomize if randomize > 0 else 0.0)
        self.sim.reset(x=sx + jx, y=sy + jy, z=z0, yaw=yaw0)
        self.ctrl = HopController()
        g, origin = terrain.grid(scen)
        self.grid, self.origin = g, origin
        self.ctrl.map_from_grid(g, origin, 0.1)
        self.ctrl.current_ground_z = terrain.start_ground(scen)
        tuning = dict(C2_TUNING, **(c2 or {}))
        if cfg.get('tuned'):
            self.ctrl.landing_tilt_max = math.radians(tuning['landing_tilt_max_deg'])
        self.apex_margin = tuning['apex_margin'] if cfg.get('tuned') else 0.0
        self.waypoints = course.get('waypoints')
        if self.waypoints:
            wps = [(x, y, h + self.apex_margin) for x, y, h in self.waypoints]
            self.ctrl.tracker.set_path(wps)
        self.cycle = HopCycle(self.ctrl, velocity_source=cfg['velocity_source'])
        # policy: None (classical), 'external' (the RL env drives step_tick/finish_tick), or a
        # callable obs -> action (an exported policy, evaluated in-process through ApexResidual)
        from hopping_robot.JumpLib.rl_policy import ApexResidual
        self.external = policy == 'external'
        self._ext_pending = None
        self._held_cmd = None
        if self.external:
            self.residual = ApexResidual(None, self.ctrl)
            self.cycle.policy = self._external_hook
        elif policy is not None:
            self.residual = ApexResidual(policy, self.ctrl)
            self.cycle.policy = self.residual
        else:
            self.residual = None
        self.policy = policy
        self.path = make_path(cfg['state'], level, self.rng, noise_scale)
        self.zfilt = IIR2Filter(4, [10], 'lowpass', design='cheby2', rs=5, fs=100.0)
        self.sim.on_imu = self._on_imu
        self.sim.on_odom = self._on_odom
        self.max_hops = max_hops
        self.duration = course.get('duration', 60.0)
        self.have_odom = False
        # truth bookkeeping
        self.hops = []           # one dict per real touchdown
        self.apexes = []         # one dict per controller apex (decisions)
        self.true_apexes = []    # truth apex heights per climb
        self._foot_was = False
        self._launched = None    # the decision that launched the flight in the air
        self._pending = None     # the decision of the latest apex (launches the next flight)
        self._climb_ground = terrain.start_ground(scen)
        self._climb_target = None
        self._max_z = -math.inf
        self._prev_vz = 0.0
        self.outcome = None
        self.goal_hops = 0
        self.steer_hops = 0
        self.push_time = 0.0
        self.t_ctrl = 0.0
        self.att_csv = None
        if att_csv:
            import csv
            self._att_f = open(att_csv, 'w', newline='')
            self.att_csv = csv.writer(self._att_f)
            self.att_csv.writerow(ATT_HEADER)
        self._imu_az = 9.80665
        self._imu_t = 0.0

    # ---- sensor plumbing ----

    def _on_imu(self, t, acc, gyro):
        sim = self.sim
        self.path.truth(t, sim.pos, sim.rotation(), sim.vel_world)
        self.path.imu(t, acc, gyro)
        self.cycle.imu(float(acc[2]), t)
        self._imu_az, self._imu_t = float(acc[2]), t

    def _on_odom(self, t, pos, quat, twist):
        o = self.path.odom(t, pos, quat, twist)
        if o is not None:
            self.cycle.odom(*o)
            self.have_odom = True

    # ---- the loop ----

    def run(self):
        while self.outcome is None:
            self.step_tick()
        self.close()
        return self.summary()

    def step_tick(self):
        """One 10 ms tick. With an external policy (the RL env) a tick that reaches a steering
        apex stops before the command goes out and returns True; finish_tick(action) then applies
        the residual and completes it, exactly as the in-process hook would within the tick."""
        cmd = self.compute_tick()
        if cmd is None:
            return False
        if self.external and self._ext_pending is not None:
            self._held_cmd = cmd
            return True
        self.send_tick(cmd)
        return False

    def finish_tick(self, action=None, scale=1.0):
        d, hop, ev = self._ext_pending
        self._ext_pending = None
        cyc = self.cycle
        new = self.residual.after(d, hop, np.zeros(3) if action is None else action, scale)
        cyc._z_land_cmd = new['z_land']
        cyc.desired_z = new['apex'] + new['ground']
        ev['hop'] = new
        ev['target_apex'] = new['apex']
        roll, pitch, yaw_rate, thrust = self._held_cmd
        roll, pitch = tilt_rp(new['z_land'], cyc.heading())
        self.send_tick((roll, pitch, yaw_rate, thrust))
        return new

    def _external_hook(self, cycle, d, hop):
        self.residual.before(cycle, d, hop)
        self._ext_pending = (d, hop, cycle.apex_event)
        return hop

    def compute_tick(self):
        sim, cyc = self.sim, self.cycle
        if not self.have_odom:
            sim.command(0.0, 0.0, 0.0, 1000)
            sim.tick()
            self.t_ctrl += 0.01
            self.cycle.az = 1.0
            self._truth_events()
            return None
        zf = self.zfilt.filter(cyc.pos[2])
        return cyc.step(self.t_ctrl, zf)

    def send_tick(self, cmd):
        sim, cyc = self.sim, self.cycle
        roll, pitch, yaw_rate, thrust = cmd
        if cyc.push_active:
            self.push_time += 0.01
        sim.command(roll, pitch, yaw_rate, thrust)
        if self.att_csv is not None:
            self._log_tick(roll, pitch, yaw_rate, thrust)
        sim.tick()
        self.t_ctrl += 0.01
        for kind, ev in cyc.events:
            if kind == 'apex':
                self._on_apex(ev)
        cyc.events.clear()
        self._truth_events()
        self._check_end()

    def _log_tick(self, roll, pitch, yaw_rate, thrust):
        """One row of hopcopter's per-tick attitude CSV (calibrate_hops.py reads it). The pose
        columns are what the controller used; the act_* and cf_* attitude is the truth."""
        from .sim import quat_wxyz_to_rpy
        cyc, sim = self.cycle, self.sim
        r, p, y = np.degrees(quat_wxyz_to_rpy(sim.quat_wxyz))
        f = lambda v, n=4: f'{v:.{n}f}'  # noqa: E731
        dv = cyc.dvel_z
        self.att_csv.writerow([
            f(self.t_ctrl, 6), cyc.JSTO.jumping_state, cyc.hop_number,
            f(roll), f(pitch), f(math.degrees(cyc.desired_yaw)), f(r), f(-p), f(y),
            f(cyc.odom_stamp, 6), f(cyc.pos[0], 6), f(cyc.pos[1], 6), f(cyc.pos[2], 6),
            f(0.0, 5), f(0.0, 5), f(dv, 5),
            f(cyc.twist[0], 5), f(cyc.twist[1], 5), f(cyc.twist[2], 5),
            f(self._imu_t, 6), f(self._imu_az), f'{thrust:.0f}', int(cyc.push_active),
            *[f'{m:.0f}' for m in sim.pwm], int(sim.t * 1000),
            f(sim.t, 6), f(sim.pos[0], 6), f(sim.pos[1], 6), f(sim.pos[2], 6), f(r), f(-p), f(y),
            f'{-yaw_rate:.2f}'])

    def close(self):
        if self.att_csv is not None:
            self._att_f.close()
            self.att_csv = None

    def _on_apex(self, ev):
        d, hop = ev.get('decision'), ev.get('hop')
        rec = {'t': ev['t'], 'steered': ev['steered'], 'target_apex': ev['target_apex'],
               'ground': ev['ground'], 'mode': None if d is None else d.mode,
               'aim': None if d is None else (d.aim_x, d.aim_y),
               'land_idx': None if d is None else d.land,
               'z_land': self.cycle._z_land_cmd.copy(), 'solve': None if hop is None else hop['solve'],
               'shielded': bool(hop.get('shielded', False)) if hop else False,
               'true_pos': self.sim.pos, 'true_vel': self.sim.vel_world}
        self.apexes.append(rec)
        self._pending = rec
        if d is not None and d.mode == 'hold':
            self.outcome = self.outcome or 'hold'

    def _truth_events(self):
        sim = self.sim
        vz = sim.vel_world[2]
        z = sim.pos[2]
        if not sim.foot_contact:
            self._max_z = max(self._max_z, z)
        if self._prev_vz > 0.0 >= vz and not sim.foot_contact and self._climb_target is not None:
            self.true_apexes.append({'t': sim.t, 'height': self._max_z - 0.366 - self._climb_ground,
                                     'target': self._climb_target,
                                     'omega': float(np.degrees(np.linalg.norm(sim.omega_body)))})
            self._climb_target = None
        self._prev_vz = vz
        if sim.foot_contact and not self._foot_was:
            self._touchdown()
        self._foot_was = sim.foot_contact

    def _touchdown(self):
        sim = self.sim
        foot = sim.foot_pos()
        R = sim.rotation()
        ground = terrain.world_z(self.scenario, foot[0], foot[1])
        launched = self._launched
        rec = {'t': sim.t, 'foot': foot[:2].copy(), 'foot_z': float(foot[2]), 'ground': ground,
               'tilt': math.degrees(tilt_of(R[:, 2])),
               'omega': float(np.degrees(np.linalg.norm(sim.omega_body))),
               'att_err': math.degrees(math.acos(max(-1.0, min(1.0, float(R[:, 2] @ self.cycle._z_land_cmd))))),
               'aim': None, 'err': None, 'mode': None, 'steered': False}
        if launched is not None and launched['aim'] is not None and launched['steered']:
            rec.update(aim=launched['aim'], mode=launched['mode'], steered=True,
                       err=float(np.hypot(*(foot[:2] - np.asarray(launched['aim'])))))
            self.steer_hops += 1
            # Into a pit: onto ground 0.3 m below both the takeoff's and the aimed waypoint's
            g_aim = terrain.world_z(self.scenario, *launched['aim'])
            if ground < min(g_aim, self._climb_ground) - 0.3:
                self.outcome = self.outcome or 'gap'
            if launched['mode'] == 'goal' and rec['err'] <= GOAL_TOL:
                self.goal_hops += 1
            elif launched['mode'] == 'goal':
                self.goal_hops = 0
        self.hops.append(rec)
        # The climb starting now was sized at the latest apex
        self._launched = self._pending
        self._pending = None
        self._climb_ground = ground
        self._climb_target = None if self._launched is None else self._launched['target_apex']
        self._max_z = sim.pos[2]

    def _check_end(self):
        sim = self.sim
        if sim.body_contact or sim.tilt() > math.radians(60.0):
            self.outcome = 'tumble'
        elif self.waypoints and self.goal_hops >= 2:
            self.outcome = 'goal'
        elif self.waypoints and self.steer_hops >= self.max_hops:
            self.outcome = 'timeout'
        elif not self.waypoints and sim.t >= self.duration:
            self.outcome = 'done'
        elif sim.t > 120.0:
            self.outcome = 'timeout'

    # ---- results ----

    def summary(self):
        steered = [h for h in self.hops if h['steered']]
        moving = [h for h in steered if h['mode'] in ('track', 'retry')]
        tds = self.hops[2:]                     # after the drop and the first bounce
        aps = [a for a in self.true_apexes if a['target'] is not None]
        out = {
            'controller': self.controller, 'level': self.level, 'scenario': self.scenario,
            'course': self.course.get('name'), 'outcome': self.outcome,
            'success': self.outcome in ('goal', 'done'),
            'sim_time': self.sim.t, 'hops': len(self.hops), 'steered_hops': len(steered),
            'retries': sum(1 for a in self.apexes if a['mode'] == 'retry'),
            'shielded': sum(1 for a in self.apexes if a['shielded']),
            'land_err': [h['err'] for h in moving],
            'land_err_all': [h['err'] for h in steered],
            'td_tilt': [h['tilt'] for h in tds],
            'td_omega': [h['omega'] for h in tds],
            'td_att_err': [h['att_err'] for h in tds],
            'apex_err': [a['height'] - a['target'] for a in aps],
            'apex_h': [a['height'] for a in aps],
            'apex_omega': [a['omega'] for a in aps],
            'peak_tilt': math.degrees(self.sim.max_tilt),
            'push_time': self.push_time,
        }
        if not self.waypoints:
            sx, sy = self.course.get('start', (0.0, 0.0))
            feet = np.array([h['foot'] for h in tds]) if tds else np.zeros((0, 2))
            out['drift_rms'] = float(np.sqrt(np.mean(np.sum((feet - [sx, sy]) ** 2, axis=1)))) if len(feet) else None
        return out


def courses():
    """The evaluation courses (docs/RL_hopping.md, section 8, as amended)."""
    cs = [{'name': 'in_place', 'scenario': 'flat', 'waypoints': None, 'duration': 30.0}]
    for n in ('flat_out', 'flat_back', 'low_wall_out', 'low_wall_back', 'stairs', 'lilypads'):
        p = load_path(n)
        cs.append({'name': n, 'scenario': p['scenario'], 'start': p['start'][:2],
                   'waypoints': [tuple(w) for w in p['waypoints']]})
    cs.append({'name': 'zigzag', 'scenario': 'flat', 'start': (0.0, 0.0), 'waypoints': zigzag()})
    return cs


def zigzag():
    """A flat zigzag of 1.3 m hops with turns of 60, 90 and 120 deg (apex 0.75 m)."""
    pts = [(0.05, 0.05, 0.8)]
    heading = 0.0
    x, y = 0.05, 0.05
    for turn in (0.0, 60.0, -90.0, 120.0, -60.0):
        heading += math.radians(turn)
        x += 1.3 * math.cos(heading)
        y += 1.3 * math.sin(heading)
        pts.append((round(x, 3), round(y, 3), 0.75))
    return pts
