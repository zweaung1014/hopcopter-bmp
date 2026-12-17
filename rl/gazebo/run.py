#!/usr/bin/env python3
"""Gazebo evaluation runner (docs/RL_hopping.md, S5): the classical controllers and the RL residual
flown in Gazebo, headless, one episode after another, scored from Gazebo's truth.

Each episode starts the whole simulation from scratch, as the README's terminals do, but headless:
Gazebo's server (no GUI) on the course's world, the robot spawned and its SITL firmware, the cflib
server, the IMU/odometry bridge, the known elevation map, the planner, hopcopter (and, at a noise
level, odom_noise between Gazebo's odometry and hopcopter). It presses Play itself, waits for the
warm-up, sends the course's goal once hopcopter steers, and stops everything at the episode's end.
Everything runs on its own Gazebo partition and ROS domain, so it cannot cross a session of yours.

Controllers (as hopsim's, rl/hopsim/runner.py):
  C0  classical as today: velocity_source diff; at a noise level, the raw noisy pose
  C1  classical+: velocity_source odom, on odom_noise's estimator (Gazebo's truth at N0)
  C2  C1 with the noise-tuned guards of rl/c2_tuning.json (landing tilt cap, apex margin)
  R1  C1 plus the RL residual (controller_mode rl, --policy)

Episode ends (as hopsim's): goal (2 touchdowns in a row of goal hops within 0.25 m of the aim);
tumble (tilt over 60 deg); gap (a landing 0.3 m below both the
takeoff and the aimed ground); hold (the tracker gave up); stall (no touchdown for 5 s); timeout
(40 steered hops, or 120 s after the goal); in_place: 'done' after 20 s of steered hops.

Truth: touchdowns from the base IMU's specific force (the leg's preloaded spring makes every
stance a spike), the body rate from its gyro there, the pose from Gazebo's odometry (at most 5 ms
before), the foot 0.3715 m
down the body axis; apexes where the true vertical speed turns, against the target the last
decision set; terrain heights from rl/hopsim/terrain.py (the elevation map's scenarios).

Writes, in --out: episodes.csv, touchdowns.csv, apexes.csv (appended, so a matrix can resume),
and the process logs of each episode under rl/runs/gazebo/<run_id>/.

Run it in a terminal sourced for ROS and the workspace (/opt/ros/humble, ros2_ws/install):

    python3 rl/gazebo/run.py --courses flat_out low_wall_out --controllers C0 C1 C2 R1 \\
        --levels N0 N1 --seeds 3 --out experiment_results/experiment_2_gazebo/data
"""

import argparse
import csv
import json
import math
import os
import re
import signal
import subprocess
import sys
import threading
import time

import numpy as np

REPO = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
sys.path.insert(0, REPO)
from rl.hopsim import terrain  # noqa: E402

GZ_DIR = os.path.join(REPO, 'crazyflie-firmware', 'tools', 'crazyflie-simulation', 'simulator_files', 'gazebo')
BUILD = os.path.join(REPO, 'crazyflie-firmware', 'sitl_make', 'build')
WS = os.path.join(REPO, 'ros2_ws')
LOG_ROOT = os.path.join(REPO, 'rl', 'runs', 'gazebo')
DEFAULT_POLICY = os.path.join(REPO, 'experiment_results', 'experiment_1', 'training', 'policy.npz')

GZ_PARTITION = 'hopcopter_eval'
ROS_DOMAIN = '37'

FOOT_OFFSET = 0.3715      # foot tip below the base, leg extended (hopsim's model)
LEG_LENGTH = 0.366        # CoM height at touchdown; apex heights are above it (hopcopter, hopsim)
GOAL_TOL = 0.25
GAP_DROP = 0.3
MAX_STEER_HOPS = 40
GOAL_TIMEOUT = 120.0
STALL_S = 5.0
IN_PLACE_S = 20.0
SPAWN_Z = 1.34128

COURSES = {
    'in_place': dict(scenario='flat', world='crazysim_flat', goal=None),
    'flat_out': dict(scenario='flat', world='crazysim_flat', goal=(4.0, 0.0)),
    'low_wall_out': dict(scenario='low_wall', world='crazysim_low_wall', goal=(4.0, 0.0)),
    'stairs': dict(scenario='stairs', world='crazysim_stairs', goal=(4.0, -2.0)),
    'lilypads': dict(scenario='lilypads', world='crazysim_lilypads', goal=(11.75, 0.0), z=3.4),
}

with open(os.path.join(REPO, 'rl', 'c2_tuning.json')) as _f:
    _C2 = json.load(_f)
CONTROLLERS = {
    'C0': dict(velocity_source='diff', path='raw'),
    'C1': dict(velocity_source='odom', path='est'),
    'C2': dict(velocity_source='odom', path='est', landing_tilt_max_deg=float(_C2['landing_tilt_max_deg']),
               apex_margin=float(_C2['apex_margin'])),
    'R1': dict(velocity_source='odom', path='est', controller_mode='rl'),
}

EPISODE_COLS = ['run_id', 'course', 'controller', 'level', 'seed', 'outcome', 'success', 'reason',
                'wall_s', 'sim_s', 'hops', 'steered_hops', 'retries', 'plans', 'goal_sent',
                'land_p50', 'land_p95', 'land_max', 'td_tilt_p95', 'td_omega_p95', 'apex_rms',
                'peak_tilt', 'drift_rms', 'est_pos_rms', 'est_vel_rms', 'rtf', 'apex_csv', 'att_csv', 'log_dir']
TD_COLS = ['run_id', 'course', 'controller', 'level', 'seed', 't', 'hop', 'foot_x', 'foot_y',
           'foot_z', 'ground', 'tilt', 'omega', 'steered', 'mode', 'land_index', 'aim_x', 'aim_y',
           'err']
APEX_COLS = ['run_id', 'course', 'controller', 'level', 'seed', 't', 'height', 'target', 'err',
             'omega']


def quat_to_mat(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


# ----------------------------------------------------------------------------------------------
#  Truth monitor
# ----------------------------------------------------------------------------------------------

class Monitor:
    """Scores the episode from Gazebo's truth (/cf_0/odom, /cf_0/imu) and hopcopter's decisions
    (/hopcopter/apex_decision). All callbacks run on one executor thread; the runner reads the
    state under the lock."""

    def __init__(self, node, scenario, est_topic=None):
        from geometry_msgs.msg import PoseStamped
        from hopcopter_msgs.msg import ApexDecision
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import Imu
        from visualization_msgs.msg import Marker
        self.node = node
        self.scenario = scenario
        self.lock = threading.Lock()
        self.goal_pub = node.create_publisher(PoseStamped, '/goal_pose', 10)
        node.create_subscription(Odometry, '/cf_0/odom', self.on_odom, 50)
        node.create_subscription(Imu, '/cf_0/imu', self.on_imu, 200)
        node.create_subscription(ApexDecision, '/hopcopter/apex_decision', self.on_decision, 20)
        node.create_subscription(Marker, '/ballistic_trajectory', self.on_marker, 10)
        # The controller's state at a noise level against the truth at the same stamp
        self.truth_by_ms = {}
        self.est_err = []             # (position error [m], velocity error [m/s])
        if est_topic:
            node.create_subscription(Odometry, est_topic, self.on_est, 50)
        self.odom = None              # (t, pos, R, omega_body, v_world)
        self.n_odom = 0
        self.first_odom_wall = None
        self.first_odom_t = None
        self.contact = False
        self._flight_since = None
        self._calm_since = None
        self.touchdowns = []
        self.apexes = []
        self.decisions = []
        self.plans = 0
        self.pending = None           # the latest decision (sizes the climb after the next touchdown)
        self.launched = None          # the decision that sized the flight now in the air
        self.climb_ground = None
        self.climb_target = None
        self.max_z = -math.inf
        self.prev_vz = 0.0
        self.goal_hops = 0
        self.steer_hops = 0
        self.outcome = None
        self.reason = ''
        self.peak_tilt = 0.0
        self.last_td_wall = None
        self.first_steer_wall = None
        self.goal = None

    # --- callbacks ---
    def on_marker(self, msg):
        if msg.action == 0 and msg.id == 400 and len(msg.points) > 1:
            with self.lock:
                self.plans += 1

    def on_decision(self, msg):
        with self.lock:
            d = {'t': msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, 'mode': msg.mode,
                 'land_index': msg.land_index, 'retries': msg.retries,
                 'aim': (msg.aim.x, msg.aim.y), 'apex': msg.aim.z}
            self.decisions.append(d)
            self.pending = d
            if self.first_steer_wall is None:
                self.first_steer_wall = time.time()
            if msg.mode == 'hold' and self.outcome is None:
                self.outcome, self.reason = 'hold', f'tracker held at waypoint {msg.land_index}'

    def on_odom(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if not (q.x or q.y or q.z or q.w):
            return
        R = quat_to_mat(q.x, q.y, q.z, q.w)
        v = msg.twist.twist.linear
        w = msg.twist.twist.angular
        pos = np.array([p.x, p.y, p.z])
        vw = R @ np.array([v.x, v.y, v.z])          # Gazebo's odometry twist is body frame
        with self.lock:
            self.odom = (t, pos, R, np.array([w.x, w.y, w.z]), vw)
            self.n_odom += 1
            k = int(round(t * 1000))
            self.truth_by_ms[k] = (pos, vw)
            self.truth_by_ms.pop(k - 2000, None)
            if self.first_odom_wall is None:
                self.first_odom_wall, self.first_odom_t = time.time(), t
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, R[2, 2]))))
            if self.climb_target is not None or self.steer_hops > 0:
                self.peak_tilt = max(self.peak_tilt, tilt)
            if self.outcome is None and self.n_odom > 400:
                if tilt > 60.0:
                    self.outcome, self.reason = 'tumble', f'tilt {tilt:.0f} deg at ({pos[0]:.2f}, {pos[1]:.2f})'
            if not self.contact:
                self.max_z = max(self.max_z, pos[2])
                if self.prev_vz > 0.0 >= vw[2] and self.climb_target is not None:
                    h = self.max_z - LEG_LENGTH - self.climb_ground
                    self.apexes.append({'t': t, 'height': h, 'target': self.climb_target,
                                        'err': h - self.climb_target,
                                        'omega': float(np.degrees(np.linalg.norm(w_arr(w))))})
                    self.climb_target = None
            self.prev_vz = vw[2]

    def on_est(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p, q, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist.linear
        with self.lock:
            tr = self.truth_by_ms.get(int(round(t * 1000)))
            if tr is None or not (q.x or q.y or q.z or q.w):
                return
            vw = quat_to_mat(q.x, q.y, q.z, q.w) @ np.array([v.x, v.y, v.z])
            self.est_err.append((float(np.linalg.norm(np.array([p.x, p.y, p.z]) - tr[0])),
                                 float(np.linalg.norm(vw - tr[1]))))

    def on_imu(self, msg):
        a = msg.linear_acceleration
        f = math.sqrt(a.x * a.x + a.y * a.y + a.z * a.z)
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        with self.lock:
            if self.contact:
                if f < 15.0:
                    if self._calm_since is None:
                        self._calm_since = t
                    elif t - self._calm_since >= 0.03:
                        self.contact = False
                        self._flight_since = t
                        self.max_z = -math.inf if self.odom is None else self.odom[1][2]
                else:
                    self._calm_since = None
            else:
                if f > 25.0 and (self._flight_since is None or t - self._flight_since >= 0.05):
                    self.contact = True
                    self._calm_since = None
                    g = msg.angular_velocity
                    self._touchdown(t, math.degrees(math.sqrt(g.x * g.x + g.y * g.y + g.z * g.z)))

    # --- events ---
    def _ground(self, x, y):
        try:
            return float(terrain.world_z(self.scenario, x, y))
        except Exception:
            return math.nan

    def _touchdown(self, t, omega):
        if self.odom is None:
            return
        _, pos, R, _, _ = self.odom
        foot = pos + R @ np.array([0.0, 0.0, -FOOT_OFFSET])
        ground = self._ground(foot[0], foot[1])
        rec = {'t': t, 'hop': len(self.touchdowns), 'foot': foot, 'ground': ground,
               'tilt': math.degrees(math.acos(max(-1.0, min(1.0, R[2, 2])))),
               'omega': omega, 'steered': False, 'mode': '',
               'land_index': '', 'aim': None, 'err': None}
        L = self.launched
        if L is not None:
            err = float(math.hypot(foot[0] - L['aim'][0], foot[1] - L['aim'][1]))
            rec.update(steered=True, mode=L['mode'], land_index=L['land_index'], aim=L['aim'], err=err)
            self.steer_hops += 1
            g_aim = self._ground(*L['aim'])
            if (self.outcome is None and math.isfinite(ground) and self.climb_ground is not None
                    and ground < min(g_aim if math.isfinite(g_aim) else ground, self.climb_ground) - GAP_DROP):
                self.outcome, self.reason = 'gap', f'landed at ground {ground:.2f} from {self.climb_ground:.2f}'
            if L['mode'] == 'goal':
                self.goal_hops = self.goal_hops + 1 if err <= GOAL_TOL else 0
        self.touchdowns.append(rec)
        self.last_td_wall = time.time()
        self.launched = self.pending
        self.pending = None
        self.climb_ground = ground if math.isfinite(ground) else foot[2]
        self.climb_target = None if self.launched is None else self.launched['apex']
        self.max_z = pos[2]

    def send_goal(self, x, y):
        from geometry_msgs.msg import PoseStamped
        m = PoseStamped()
        m.header.frame_id = 'world'
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.pose.position.x, m.pose.position.y = float(x), float(y)
        m.pose.orientation.w = 1.0
        self.goal_pub.publish(m)
        self.goal = (x, y)


def w_arr(w):
    return np.array([w.x, w.y, w.z])


# ----------------------------------------------------------------------------------------------
#  Processes
# ----------------------------------------------------------------------------------------------

class Procs:
    def __init__(self, log_dir, env):
        self.log_dir = log_dir
        self.env = env
        self.items = []               # (name, Popen, file)

    def start(self, name, cmd, cwd=None, extra_env=None):
        f = open(os.path.join(self.log_dir, f'{name}.log'), 'w')
        env = dict(self.env, **(extra_env or {}))
        p = subprocess.Popen(cmd, cwd=cwd, env=env, stdout=f, stderr=subprocess.STDOUT,
                             start_new_session=True)
        self.items.append((name, p, f))
        return p

    def get(self, name):
        for n, p, _ in self.items:
            if n == name:
                return p
        return None

    def _signal(self, p, sig):
        try:
            os.killpg(p.pid, sig)
        except ProcessLookupError:
            pass

    def stop(self, first=('hopcopter',)):
        """SIGINT hopcopter first (it closes its CSVs), then everything; SIGKILL what remains."""
        for name in first:
            p = self.get(name)
            if p is not None and p.poll() is None:
                self._signal(p, signal.SIGINT)
                try:
                    p.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    pass
        for _, p, _ in reversed(self.items):
            if p.poll() is None:
                self._signal(p, signal.SIGINT)
        deadline = time.time() + 8
        for _, p, _ in self.items:
            try:
                p.wait(timeout=max(0.1, deadline - time.time()))
            except subprocess.TimeoutExpired:
                pass
        for _, p, _ in self.items:
            self._signal(p, signal.SIGKILL)   # the whole group, stragglers included
            try:
                p.wait(timeout=3)
            except subprocess.TimeoutExpired:
                pass
        for _, _, f in self.items:
            f.close()


def gz_env():
    env = os.environ.copy()
    plug = os.path.join(BUILD, 'build_crazysim_gz')
    env['GZ_SIM_SYSTEM_PLUGIN_PATH'] = env.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '') + ':' + plug
    env['GZ_SIM_RESOURCE_PATH'] = (env.get('GZ_SIM_RESOURCE_PATH', '') + ':' + os.path.join(GZ_DIR, 'models')
                                   + ':' + os.path.join(GZ_DIR, 'worlds'))
    env['LD_LIBRARY_PATH'] = env.get('LD_LIBRARY_PATH', '') + ':' + plug
    env['GZ_PARTITION'] = GZ_PARTITION
    env['ROS_DOMAIN_ID'] = ROS_DOMAIN
    env['PYTHONUNBUFFERED'] = '1'
    env['CF2_SIM_MODEL'] = 'gz_crazyflie'
    return env


def gz_call(env, args, timeout=30):
    return subprocess.run(['gz', 'service'] + args, env=env, capture_output=True, text=True, timeout=timeout)


def wait_for_log(path, pattern, timeout):
    rx = re.compile(pattern)
    t_end = time.time() + timeout
    while time.time() < t_end:
        try:
            with open(path) as f:
                m = rx.search(f.read())
            if m:
                return m
        except FileNotFoundError:
            pass
        time.sleep(0.2)
    return None


def wait_udp_ports(ports, timeout):
    t_end = time.time() + timeout
    while time.time() < t_end:
        out = subprocess.run(['ss', '-uln'], capture_output=True, text=True).stdout
        if all(re.search(rf':{p}\b', out) for p in ports):
            return True
        time.sleep(0.25)
    return False


def leftovers():
    """Simulation processes still alive (the runner's own are all stopped by then)."""
    out = subprocess.run(['pgrep', '-af', r'gz sim|cf2 19950|crazyflie_server|parameter_bridge|'
                          r'ballistic_planner_node|elevation_map_publisher|hopping_robot/hopcopter|'
                          r'hopping_robot/odom_noise'], capture_output=True, text=True).stdout
    return [ln for ln in out.splitlines() if 'pgrep' not in ln]


# ----------------------------------------------------------------------------------------------
#  One episode
# ----------------------------------------------------------------------------------------------

def run_episode(ex, course, controller, level, seed, policy, run_id, args):
    import rclpy
    node = rclpy.create_node('gazebo_eval_' + re.sub(r'\W', '_', run_id))
    ex.add_node(node)
    C = COURSES[course]
    K = CONTROLLERS[controller]
    log_dir = os.path.join(LOG_ROOT, run_id)
    os.makedirs(log_dir, exist_ok=True)
    env = gz_env()
    procs = Procs(log_dir, env)
    world = C['world']
    t_wall0 = time.time()
    mon = None
    try:
        # 1. Gazebo's server, paused, and the robot (sitl_singleagent.sh without the GUI)
        procs.start('gz', ['gz', 'sim', '-s', '-v', '3', os.path.join(GZ_DIR, 'worlds', world + '.sdf')])
        if not _jinja(env, log_dir):
            raise RuntimeError('jinja_gen.py failed (see jinja.log)')
        req = ('sdf_filename: "/tmp/crazyflie_eval_0.sdf", pose: {position: {x: 0, y: 0, z: '
               f'{C.get("z", SPAWN_Z)}' + '}}, name: "crazyflie_0", allow_renaming: 0')
        t_up = time.time() + 60
        while True:   # the server takes a few seconds to come up (gz's --timeout is in ms)
            r = gz_call(env, ['-s', f'/world/{world}/create', '--reqtype', 'gz.msgs.EntityFactory',
                              '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', req], timeout=30)
            if 'data: true' in r.stdout or time.time() > t_up or procs.get('gz').poll() is not None:
                break
            time.sleep(1.0)
        if 'data: true' not in r.stdout:
            raise RuntimeError(f'spawn failed: {(r.stdout + r.stderr)[-300:]}')
        # The plugin binds its UDP ports when the model loads, ~2 s after the spawn returns; the
        # firmware and cflib must not knock before that, nor cflib before the firmware's handshake
        if not wait_udp_ports(('19850', '19950'), 30):
            raise RuntimeError('the plugin never bound its UDP ports')
        work = os.path.join(BUILD, '0')
        os.makedirs(work, exist_ok=True)
        procs.start('cf2', [os.path.join(BUILD, 'cf2'), '19950'], cwd=work)
        time.sleep(2.0)   # the handshake (gz's log is block-buffered, so it cannot be watched)

        # 2. The ROS side (README terminals 2-7), on the runner's domain
        procs.start('cflib', ['ros2', 'launch', 'crazyflie', 'launch.py', 'backend:=cflib', 'gui:=False'])
        if wait_for_log(os.path.join(log_dir, 'cflib.log'), r'fully connected', 20) is None:
            raise RuntimeError('cflib did not connect (see cflib.log)')
        procs.start('bridge', ['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
                               '/cf_0/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
                               '/cf_0/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry'])
        procs.start('map', ['ros2', 'run', 'elevation_map_publisher', 'elevation_map_publisher_node',
                            '--ros-args', '-p', f'scenario:={C["scenario"]}'])
        procs.start('planner', ['ros2', 'run', 'ballistic_motion_planner', 'ballistic_planner_node',
                                '--ros-args', '-p', 'output.render_png:=false'])
        odom_topic = '/cf_0/odom'
        if level != 'N0':
            odom_topic = '/cf_0/odom_noisy'
            procs.start('odom_noise', ['ros2', 'run', 'hopping_robot', 'odom_noise', '--ros-args',
                                       '-p', f'level:={level}', '-p', f'path:={K["path"]}',
                                       '-p', f'seed:={seed}', '-p', f'topics.out:={odom_topic}'])
        hp = ['-p', f'velocity_source:={K["velocity_source"]}', '-p', f'topics.odom:={odom_topic}']
        if 'landing_tilt_max_deg' in K:
            hp += ['-p', f'landing_tilt_max_deg:={K["landing_tilt_max_deg"]}',
                   '-p', f'apex_margin:={K["apex_margin"]}']
        if K.get('controller_mode') == 'rl':
            hp += ['-p', 'controller_mode:=rl', '-p', f'rl_policy_path:={policy}']
        procs.start('hopcopter', ['ros2', 'run', 'hopping_robot', 'hopcopter', '--ros-args'] + hp)

        # 3. The truth monitor
        mon = Monitor(node, C['scenario'], None if level == 'N0' else odom_topic)
        hlog = os.path.join(log_dir, 'hopcopter.log')
        m = wait_for_log(hlog, r'Apex-decision CSV: (\S+)', 40)
        if m is None:
            raise RuntimeError('hopcopter did not start (see hopcopter.log)')
        apex_csv = m.group(1)
        ma = re.search(r'Attitude-tracking CSV: (\S+)', open(hlog).read())
        att_csv = ma.group(1) if ma else ''
        time.sleep(args.settle)

        # 4. Play
        r = gz_call(env, ['-s', f'/world/{world}/control', '--reqtype', 'gz.msgs.WorldControl',
                          '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', 'pause: false'])
        if 'data: true' not in r.stdout:
            raise RuntimeError(f'unpause failed: {r.stdout + r.stderr}')
        t_play = time.time()

        # 5. The episode
        goal_sent = None
        while True:
            time.sleep(0.05)
            now = time.time()
            with mon.lock:
                outcome = mon.outcome
                steering = mon.first_steer_wall is not None
                last_td = mon.last_td_wall
                n_td = len(mon.touchdowns)
            if outcome is not None:
                break
            if procs.get('hopcopter').poll() is not None:
                mon.outcome, mon.reason = 'error', 'hopcopter exited'
                break
            if now - t_play > 25 and not steering:
                mon.outcome, mon.reason = 'error', f'never steered ({n_td} touchdowns)'
                break
            if last_td is not None and now - last_td > STALL_S:
                mon.outcome, mon.reason = 'stall', f'no touchdown for {STALL_S:.0f} s'
                break
            if last_td is None and now - t_play > 15:
                mon.outcome, mon.reason = 'stall', 'never touched down'
                break
            if C['goal'] is None:
                if steering and now - mon.first_steer_wall >= IN_PLACE_S:
                    mon.outcome = 'done'
                    break
                continue
            if goal_sent is None and steering:
                # one apex of hopping in place first, so the plan starts from a steady hop
                with mon.lock:
                    n_dec = len(mon.decisions)
                if n_dec >= 2:
                    mon.send_goal(*C['goal'])
                    goal_sent = now
            elif goal_sent is not None:
                with mon.lock:
                    if mon.goal_hops >= 2:
                        mon.outcome = 'goal'
                    elif mon.steer_hops >= MAX_STEER_HOPS:
                        mon.outcome, mon.reason = 'timeout', f'{MAX_STEER_HOPS} steered hops'
                    elif now - goal_sent > GOAL_TIMEOUT:
                        mon.outcome, mon.reason = 'timeout', f'{GOAL_TIMEOUT:.0f} s'
                    elif now - goal_sent > 10.0 and mon.plans == 0:
                        mon.outcome, mon.reason = 'error', 'no plan'
                if mon.outcome is not None:
                    break
        t_end = time.time()
        with mon.lock:
            sim_s = 0.0 if mon.odom is None or mon.first_odom_t is None else mon.odom[0] - mon.first_odom_t
            wall_s = t_end - (mon.first_odom_wall or t_end)
            rtf = sim_s / wall_s if wall_s > 1 else math.nan
            return summarize(mon, course, controller, level, seed, run_id, t_end - t_wall0, sim_s, rtf,
                             goal_sent is not None, apex_csv, att_csv, log_dir)
    except Exception as e:  # noqa: BLE001
        res = {c: '' for c in EPISODE_COLS}
        res.update(run_id=run_id, course=course, controller=controller, level=level, seed=seed,
                   outcome='error', success=0, reason=str(e)[:200], log_dir=log_dir,
                   wall_s=f'{time.time() - t_wall0:.1f}')
        return res, [], []
    finally:
        procs.stop()
        ex.remove_node(node)
        node.destroy_node()
        left = leftovers()
        if left:
            print('  leftover processes after stop:\n   ' + '\n   '.join(left), flush=True)


def _jinja(env, log_dir):
    cmd = ['python3', os.path.join(GZ_DIR, 'launch', 'jinja_gen.py'),
           os.path.join(GZ_DIR, 'models', 'crazyflie', 'model.sdf.jinja'), GZ_DIR,
           '--cffirm_udp_port', '19950', '--cflib_udp_port', '19850', '--cf_id', '0', '--cf_name', 'cf',
           '--output-file', '/tmp/crazyflie_eval_0.sdf']
    r = subprocess.run(cmd, env=env, capture_output=True, text=True)
    with open(os.path.join(log_dir, 'jinja.log'), 'w') as f:
        f.write(r.stdout + r.stderr)
    return r.returncode == 0


def pct(a, q):
    return float(np.percentile(a, q)) if len(a) else math.nan


def summarize(mon, course, controller, level, seed, run_id, wall_total, sim_s, rtf, goal_sent,
              apex_csv, att_csv, log_dir):
    tds = mon.touchdowns
    moving = [h['err'] for h in tds if h['steered'] and h['mode'] in ('track', 'retry')]
    after = tds[2:]
    aps = mon.apexes
    out = {
        'run_id': run_id, 'course': course, 'controller': controller, 'level': level, 'seed': seed,
        'outcome': mon.outcome, 'success': int(mon.outcome in ('goal', 'done')), 'reason': mon.reason,
        'wall_s': f'{wall_total:.1f}', 'sim_s': f'{sim_s:.1f}', 'hops': len(tds),
        'steered_hops': mon.steer_hops,
        'retries': sum(1 for d in mon.decisions if d['mode'] == 'retry'),
        'plans': mon.plans, 'goal_sent': int(goal_sent),
        'land_p50': pct(moving, 50), 'land_p95': pct(moving, 95),
        'land_max': max(moving) if moving else math.nan,
        'td_tilt_p95': pct([h['tilt'] for h in after], 95),
        'td_omega_p95': pct([h['omega'] for h in after], 95),
        'apex_rms': float(np.sqrt(np.mean([a['err'] ** 2 for a in aps]))) if aps else math.nan,
        'peak_tilt': mon.peak_tilt, 'drift_rms': math.nan, 'rtf': rtf,
        'est_pos_rms': float(np.sqrt(np.mean([e[0] ** 2 for e in mon.est_err]))) if mon.est_err else math.nan,
        'est_vel_rms': float(np.sqrt(np.mean([e[1] ** 2 for e in mon.est_err]))) if mon.est_err else math.nan,
        'apex_csv': apex_csv, 'att_csv': att_csv, 'log_dir': log_dir,
    }
    if course == 'in_place':
        feet = np.array([h['foot'][:2] for h in after if h['steered']])
        if len(feet):
            out['drift_rms'] = float(np.sqrt(np.mean(np.sum(feet ** 2, axis=1))))
    base = {'run_id': run_id, 'course': course, 'controller': controller, 'level': level, 'seed': seed}
    td_rows = []
    for h in tds:
        td_rows.append(dict(base, t=f"{h['t']:.3f}", hop=h['hop'], foot_x=f"{h['foot'][0]:.4f}",
                            foot_y=f"{h['foot'][1]:.4f}", foot_z=f"{h['foot'][2]:.4f}",
                            ground=f"{h['ground']:.3f}", tilt=f"{h['tilt']:.2f}", omega=f"{h['omega']:.1f}",
                            steered=int(h['steered']), mode=h['mode'], land_index=h['land_index'],
                            aim_x='' if h['aim'] is None else f"{h['aim'][0]:.3f}",
                            aim_y='' if h['aim'] is None else f"{h['aim'][1]:.3f}",
                            err='' if h['err'] is None else f"{h['err']:.4f}"))
    ap_rows = [dict(base, t=f"{a['t']:.3f}", height=f"{a['height']:.4f}", target=f"{a['target']:.4f}",
                    err=f"{a['err']:.4f}", omega=f"{a['omega']:.1f}") for a in aps]
    return out, td_rows, ap_rows


def append_rows(path, cols, rows):
    new = not os.path.exists(path)
    with open(path, 'a', newline='') as f:
        w = csv.DictWriter(f, fieldnames=cols)
        if new:
            w.writeheader()
        for r in rows:
            w.writerow({k: (f'{v:.4f}' if isinstance(v, float) else v) for k, v in r.items()})


def done_runs(path):
    if not os.path.exists(path):
        return set()
    with open(path) as f:
        return {(r['course'], r['controller'], r['level'], r['seed']) for r in csv.DictReader(f)
                if r['outcome'] != 'error'}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--courses', nargs='+', default=['flat_out', 'low_wall_out'], choices=sorted(COURSES))
    ap.add_argument('--controllers', nargs='+', default=['C0', 'C1', 'C2', 'R1'], choices=sorted(CONTROLLERS))
    ap.add_argument('--levels', nargs='+', default=['N0'])
    ap.add_argument('--seeds', type=int, default=1, help='episodes per cell (seeds 0..n-1)')
    ap.add_argument('--seed0', type=int, default=0)
    ap.add_argument('--policy', default=DEFAULT_POLICY)
    ap.add_argument('--out', required=True)
    ap.add_argument('--settle', type=float, default=6.0, help='seconds between hopcopter up and Play')
    ap.add_argument('--retries', type=int, default=1, help='re-runs of an episode that errored')
    args = ap.parse_args()

    os.environ['ROS_DOMAIN_ID'] = ROS_DOMAIN
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    left = leftovers()
    if left:
        sys.exit('Simulation processes are already running; stop them first:\n  ' + '\n  '.join(left))
    os.makedirs(args.out, exist_ok=True)
    ep_path = os.path.join(args.out, 'episodes.csv')
    done = done_runs(ep_path)
    rclpy.init()
    ex = SingleThreadedExecutor()
    keepalive = rclpy.create_node('gazebo_eval')
    ex.add_node(keepalive)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    # Interleave the controllers inside each (course, level, seed), so slow drift in the machine's
    # load touches them all alike
    jobs = [(c, k, lv, s) for s in range(args.seed0, args.seed0 + args.seeds) for lv in args.levels
            for c in args.courses for k in args.controllers]
    try:
        for i, (course, ctl, level, seed) in enumerate(jobs):
            if (course, ctl, level, str(seed)) in done:
                continue
            for attempt in range(args.retries + 1):
                run_id = f'{time.strftime("%Y%m%d-%H%M%S")}_{course}_{ctl}_{level}_s{seed}'
                print(f'[{i + 1}/{len(jobs)}] {course} {ctl} {level} seed {seed} ...', flush=True)
                ep, tds, aps = run_episode(ex, course, ctl, level, seed, args.policy, run_id, args)
                print(f'    -> {ep["outcome"]} {ep.get("reason", "")} hops {ep.get("hops", "")} '
                      f'land p50 {ep.get("land_p50", "")} rtf {ep.get("rtf", "")} ({ep["wall_s"]} s)', flush=True)
                if ep['outcome'] != 'error' or attempt == args.retries:
                    append_rows(ep_path, EPISODE_COLS, [ep])
                    append_rows(os.path.join(args.out, 'touchdowns.csv'), TD_COLS, tds)
                    append_rows(os.path.join(args.out, 'apexes.csv'), APEX_COLS, aps)
                    break
                time.sleep(2)
    finally:
        ex.shutdown()
        th.join(timeout=5)
        keepalive.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
