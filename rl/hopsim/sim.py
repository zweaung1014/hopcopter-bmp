"""hopsim: the Gazebo hopcopter in MuJoCo (docs/RL_hopping.md, S2).

Every number is from models/crazyflie/model.sdf.jinja (body, LiDAR and props as one rigid body;
the leg a preloaded prismatic spring; the 4 mm foot tip 0.3715 m below the base), CrazySim's
motor model and the firmware's attitude path (firmware.py). Physics at 1 ms as in the worlds.

HopSim.tick(cmd) advances one 10 ms control tick: each millisecond the motors, the firmware every
2 ms, one mj_step, the 1 kHz IMU; the odometry every 5 ms. Sensor readings go to the callbacks
on_imu(t, acc_body, gyro_body) and on_odom(t, pos, quat_xyzw, twist_body).

Contact parameters (foot, leg stop) are the calibration knobs: see calibrate.py."""

import math
from collections import deque

import mujoco
import numpy as np

from . import terrain
from .firmware import MOMENT_K, MOTOR_SPIN, MOTOR_XY, Firmware, Motors

LEG_TIP = 0.3715            # foot tip below the base origin, leg extended [m]
FOOT_R = 0.005


def default_params():
    """Nominal physics; domain randomization scales these (rl/envs)."""
    return {
        'mass_scale': 1.0,
        'leg_k': 1355.0, 'leg_preload_ref': -0.030, 'leg_damping': 0.03,
        'motor_k_scale': 1.0, 'motor_tau_scale': 1.0,
        'gain_scale': 1.0,
        'latency': 0.004,                     # command to firmware [s]
        'friction': 0.9,
        # contact: calibrated against Gazebo's in-place eta (calibrate.py)
        'foot_solref': (0.002, 1.0), 'foot_solimp': (0.95, 0.99, 0.001),
        'limit_solref': (0.002, 0.5), 'limit_solimp': (0.95, 0.99, 0.001),
        'limit_lo': 0.0,
    }


def randomize(rng, strength=1.0):
    """Per-episode physics, around the Gazebo-calibrated nominal (docs/RL_hopping.md, section 6).
    strength 0 is nominal; 1 the evaluation and training spread."""
    k = strength

    def u(a):
        return 1.0 + k * rng.uniform(-a, a)
    return {
        'mass_scale': u(0.03),
        'leg_k': 1355.0 * u(0.05),
        'motor_k_scale': u(0.03),
        'motor_tau_scale': u(0.15),
        'gain_scale': u(0.05),
        'latency': 0.004 + k * rng.uniform(-0.002, 0.004),
        'friction': 0.9 + k * rng.uniform(-0.3, 0.1),
        # eta 0.75-0.79 (Gazebo's in-place 0.74-0.79)
        'limit_solref': (0.002, 0.5 * u(0.2)),     # below ~0.35 the leg stop rebounds
    }


def build_xml(scenario, p):
    s = p['mass_scale']
    terr = '\n    '.join(terrain.geoms(scenario))
    fs, fi = p['foot_solref'], p['foot_solimp']
    ls, li = p['limit_solref'], p['limit_solimp']
    props = '\n'.join(
        f'''      <body pos="{x} {y} -0.0183"><inertial pos="0 0 0" mass="{0.76e-3 * s}" diaginertia="1.4632e-7 1.4632e-7 2.9065e-7"/>
        <site name="m{i + 1}" pos="0 0 0"/></body>'''
        for i, (x, y) in enumerate(MOTOR_XY))
    return f'''<mujoco model="hopcopter">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="0.001" gravity="0 0 -9.80665" integrator="implicitfast">
    <flag warmstart="enable"/>
  </option>
  <default>
    <default class="terrain"><geom contype="1" conaffinity="3" friction="{p['friction']} 0.005 0.0001"
      solref="{fs[0]} {fs[1]}" solimp="{fi[0]} {fi[1]} {fi[2]}" rgba="0.5 0.5 0.5 1"/></default>
    <default class="body"><geom contype="2" conaffinity="0" rgba="0.2 0.2 0.8 1"/></default>
  </default>
  <worldbody>
    <geom name="ground" type="plane" size="60 60 0.1" class="terrain"/>
    {terr}
    <body name="base" pos="0 0 1.5">
      <freejoint name="root"/>
      <inertial pos="0 0 0" mass="{80.09e-3 * s}" fullinertia="6.580066e-4 6.6489975e-4 1.8024598e-4 0 0 8.9406e-7"/>
      <site name="imu" pos="0 0 0"/>
      <geom name="arms1" class="body" type="capsule" fromto="-0.083 -0.083 -0.01 0.083 0.083 -0.01" size="0.008" mass="0"/>
      <geom name="arms2" class="body" type="capsule" fromto="-0.083 0.083 -0.01 0.083 -0.083 -0.01" size="0.008" mass="0"/>
      <geom name="tube" class="body" type="box" pos="0 0 -0.115" size="0.023 0.012 0.114" mass="0"/>
      <body name="lidar" pos="0 0 0">
        <inertial pos="0 0 0" mass="{265e-3 * s}" fullinertia="0.00021199639 0.00021327227 0.00019852281 0.00000118838 0.00000046117 0.00000003129"/>
        <geom name="lidar" class="body" type="cylinder" pos="0 0 0.063" size="0.06 0.063" mass="0"/>
      </body>
{props}
      <body name="leg" pos="0 0 -0.144">
        <inertial pos="0 0 0" mass="{12.77e-3 * s}" fullinertia="6.875793e-5 6.673207e-5 2.39827e-6 0 -1.42e-9 -3e-10"/>
        <joint name="leg" type="slide" axis="0 0 1" range="{p['limit_lo']} 0.2" stiffness="{p['leg_k']}"
          springref="{p['leg_preload_ref']}" damping="{p['leg_damping']}"
          solreflimit="{ls[0]} {ls[1]}" solimplimit="{li[0]} {li[1]} {li[2]}"/>
        <geom name="foot" type="sphere" pos="0 0 {-(LEG_TIP - 0.144) + FOOT_R}" size="{FOOT_R}"
          contype="2" conaffinity="0" rgba="0.9 0.2 0.2 1" mass="0"/>
      </body>
    </body>
  </worldbody>
  <actuator>
{chr(10).join(f'    <general site="m{i + 1}" gear="0 0 1 0 0 {-MOTOR_SPIN[i] * MOMENT_K}" ctrlrange="0 5"/>' for i in range(4))}
  </actuator>
  <sensor>
    <accelerometer name="acc" site="imu"/>
    <gyro name="gyro" site="imu"/>
  </sensor>
</mujoco>'''


def quat_wxyz_to_rpy(q):
    """Intrinsic ZYX (roll, pitch, yaw) [rad] of a (w, x, y, z) quaternion."""
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


class HopSim:
    """One robot in one scenario. reset() drops it from (x, y, z)."""

    def __init__(self, scenario='flat', params=None):
        self.scenario = scenario
        self.p = dict(default_params(), **(params or {}))
        self.model = mujoco.MjModel.from_xml_string(build_xml(scenario, self.p))
        self.data = mujoco.MjData(self.model)
        m = self.model
        self.body_base = m.body('base').id
        self.jnt_leg = m.joint('leg').qposadr[0]
        self.geom_foot = m.geom('foot').id
        self.body_geoms = {m.geom(n).id for n in ('arms1', 'arms2', 'tube', 'lidar')}
        self.on_imu = None
        self.on_odom = None
        self.att_noise = None        # callable(t) -> (dr, dp, dy) [deg] for the firmware's estimate
        self.reset()

    def reset(self, x=0.0, y=0.0, z=None, yaw=0.0):
        mujoco.mj_resetData(self.model, self.data)
        if z is None:
            z = terrain.start_ground(self.scenario) + 1.34
        self.data.qpos[0:3] = (x, y, z)
        self.data.qpos[3:7] = (math.cos(yaw / 2), 0, 0, math.sin(yaw / 2))
        mujoco.mj_forward(self.model, self.data)
        self.fw = Firmware(self.p['gain_scale'])
        self.fw.yaw_desired = math.degrees(yaw)
        self.motors = Motors(self.p['motor_k_scale'], self.p['motor_tau_scale'])
        self.cmd_queue = deque()
        self.pwm = np.zeros(4)
        self.t = 0.0
        self.ms = 0
        self.body_contact = False
        self.foot_contact = False
        self.max_tilt = 0.0

    # ---- state ----

    @property
    def pos(self):
        return self.data.qpos[0:3].copy()

    @property
    def quat_wxyz(self):
        return self.data.qpos[3:7].copy()

    def quat_xyzw(self):
        w, x, y, z = self.data.qpos[3:7]
        return np.array([x, y, z, w])

    def rotation(self):
        R = np.empty(9)
        mujoco.mju_quat2Mat(R, self.data.qpos[3:7])
        return R.reshape(3, 3)

    @property
    def vel_world(self):
        return self.data.qvel[0:3].copy()

    @property
    def omega_body(self):
        return self.data.qvel[3:6].copy()

    def foot_pos(self):
        return self.data.geom_xpos[self.geom_foot] - np.array([0, 0, FOOT_R])

    def tilt(self):
        return math.acos(max(-1.0, min(1.0, self.rotation()[2, 2])))

    def leg_q(self):
        return float(self.data.qpos[self.jnt_leg])

    # ---- stepping ----

    def command(self, roll, pitch, yaw_rate, thrust):
        """A legacy RPYT command; the firmware sees it after the latency."""
        self.cmd_queue.append((self.t + self.p['latency'], (roll, pitch, yaw_rate, thrust)))

    def tick(self, n_ms=10):
        d, m = self.data, self.model
        for _ in range(n_ms):
            while self.cmd_queue and self.cmd_queue[0][0] <= self.t + 1e-9:
                self.fw.command(*self.cmd_queue.popleft()[1])
            if self.ms % 2 == 0:
                rpy = np.degrees(quat_wxyz_to_rpy(d.qpos[3:7]))
                if self.att_noise is not None:
                    rpy = rpy + self.att_noise(self.t)
                self.pwm = self.fw.step(rpy, np.degrees(d.sensordata[3:6]))
            d.ctrl[:] = self.motors.step(self.pwm, 0.001)
            mujoco.mj_step(m, d)
            self.ms += 1
            self.t = self.ms * 0.001
            self._contacts()
            if self.on_imu is not None:
                self.on_imu(self.t, d.sensordata[0:3].copy(), d.sensordata[3:6].copy())
            if self.ms % 5 == 0 and self.on_odom is not None:
                R = self.rotation()
                self.on_odom(self.t, d.qpos[0:3].copy(), self.quat_xyzw(), R.T @ d.qvel[0:3])
        tilt = self.tilt()
        if tilt > self.max_tilt:
            self.max_tilt = tilt

    def _contacts(self):
        d = self.data
        self.foot_contact = False
        for i in range(d.ncon):
            c = d.contact[i]
            g = (c.geom1, c.geom2)
            if self.geom_foot in g:
                self.foot_contact = True
            elif self.body_geoms.intersection(g):
                self.body_contact = True
