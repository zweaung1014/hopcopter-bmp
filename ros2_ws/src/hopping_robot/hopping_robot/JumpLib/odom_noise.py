"""Odometry noise and the controller's state paths (docs/RL_hopping.md, section 5).

Shared by hopsim (rl/hopsim/noise.py re-exports it) and Gazebo (the odom_noise node), so both
simulators degrade the state the same way.

A pose sensor (FAST-LIO-like at N1) samples the true pose at its rate, adds white noise, a
random-walk drift, an attitude error and (N3) outliers, and delivers each pose after its latency.
Two state paths turn it into the odometry hopcopter reads (pose + body-frame twist at 200 Hz):

- RawPath ('raw'): each pose as it arrives; the twist is the difference of the last two poses
  (FAST-LIO publishes no velocity: this is the honest stand-in for today's controller on it).
- EstimatorPath ('est'): a Kalman filter per axis fusing the IMU (averaged to 200 Hz, as
  lidar_sim_adapter does, with a per-episode bias and scale error) with the delayed poses; it
  replays the IMU since the pose's stamp. This stands in for the `hardware` branch's ESKF
  (hopcopter_state), which is C++ and not run here.

N0 is truth at 200 Hz with the true twist (today's sim). The N1 numbers are the CHANGELOG's
FAST-LIO measurements in the sim (position RMSE 1.3-3.1 cm, attitude under 1 deg, 10 Hz, 20-50 ms
late); they have not been refit (stage S0 needs Gazebo with FAST-LIO in the loop)."""

import math
from collections import deque

import numpy as np

G = 9.80665

LEVELS = {
    # rate [Hz], white sigma horizontal / vertical [m], drift [m/sqrt(s)] h / v, latency range [s],
    # attitude sigma [deg] (OU, tau 0.5 s), outlier probability per second, IMU noise [m/s^2],
    # IMU bias sigma [m/s^2], IMU scale sigma
    'N0v': dict(rate=100.0, sig_h=0.001, sig_v=0.001, drift_h=0.0, drift_v=0.0, lat=(0.005, 0.005),
                att=0.1, outlier_rate=0.0, imu=0.02, imu_bias=0.02, imu_scale=0.002),
    'N1': dict(rate=10.0, sig_h=0.015, sig_v=0.010, drift_h=0.005, drift_v=0.003, lat=(0.020, 0.050),
               att=0.5, outlier_rate=0.0, imu=0.05, imu_bias=0.05, imu_scale=0.01),
}
LEVELS['N2'] = dict(LEVELS['N1'], sig_h=0.030, sig_v=0.020, drift_h=0.010, drift_v=0.006, att=1.0,
                    imu=0.1, imu_bias=0.1, imu_scale=0.02)
# 4x N1, and an outlier (a 0.1-1 m jump, recovering over 0.3 s) once in ~30 hops (0.9 s each)
LEVELS['N3'] = dict(LEVELS['N1'], sig_h=0.060, sig_v=0.040, drift_h=0.020, drift_v=0.012, att=2.0,
                    imu=0.2, imu_bias=0.2, imu_scale=0.04, outlier_rate=1.0 / 27.0)
LEVEL_ORDER = ['N0v', 'N0', 'N1', 'N2', 'N3']


def small_rot(v):
    """Rotation matrix of the small rotation vector v [rad]."""
    th = float(np.linalg.norm(v))
    if th < 1e-12:
        return np.eye(3)
    k = v / th
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K


def mat_to_quat_xyzw(R):
    t = R[0, 0] + R[1, 1] + R[2, 2]
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        w, x, y, z = 0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w, x, y, z = (R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w, x, y, z = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w, x, y, z = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s
    q = np.array([x, y, z, w])
    return q / np.linalg.norm(q)


def quat_xyzw_to_mat(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class AttitudeError:
    """A slowly varying small-angle attitude error: OU per axis, sigma [deg], tau 0.5 s."""

    def __init__(self, sigma_deg, rng, tau=0.5):
        self.s = math.radians(sigma_deg)
        self.tau = tau
        self.rng = rng
        self.e = rng.normal(0, self.s, 3) if self.s > 0 else np.zeros(3)
        self.t = 0.0

    def at(self, t):
        if self.s <= 0:
            return np.zeros(3)
        dt = t - self.t
        if dt > 0:
            a = math.exp(-dt / self.tau)
            self.e = a * self.e + math.sqrt(1 - a * a) * self.rng.normal(0, self.s, 3)
            self.t = t
        return self.e


class PoseSensor:
    """Samples the true pose at its rate; delivers noisy poses after the latency."""

    def __init__(self, level, rng, scale=1.0):
        c = dict(LEVELS[level])
        self.c = c
        self.rng = rng
        self.k = scale
        self.period = 1.0 / c['rate']
        self.next_t = rng.uniform(0, self.period)
        self.drift = np.zeros(3)
        self.drift_t = 0.0
        self.att = AttitudeError(c['att'] * scale, rng)
        self.queue = deque()
        self.outlier = None             # (start time, offset)

    def sample(self, t, pos, R):
        """Call every ms with the truth; returns the poses delivered at t: [(stamp, pos, R)]."""
        c, k = self.c, self.k
        if t >= self.next_t:
            self.next_t += self.period
            dt = t - self.drift_t
            self.drift_t = t
            self.drift += self.rng.normal(0, 1, 3) * np.array([c['drift_h'], c['drift_h'], c['drift_v']]) * k * math.sqrt(max(dt, 0.0))
            if c['outlier_rate'] > 0 and self.outlier is None and self.rng.random() < c['outlier_rate'] * self.period:
                d = self.rng.normal(0, 1, 3)
                self.outlier = (t, d / np.linalg.norm(d) * self.rng.uniform(0.1, 1.0))
            off = np.zeros(3)
            if self.outlier is not None:
                age = t - self.outlier[0]
                if age > 0.3:
                    self.outlier = None
                else:
                    off = self.outlier[1] * (1.0 - age / 0.3)
            noise = self.rng.normal(0, 1, 3) * np.array([c['sig_h'], c['sig_h'], c['sig_v']]) * k
            p = pos + self.drift + noise + off
            Rm = R @ small_rot(self.att.at(t))
            lat = self.rng.uniform(*c['lat'])
            self.queue.append((t + lat, t, p, Rm))
        out = []
        while self.queue and self.queue[0][0] <= t + 1e-9:
            _, stamp, p, Rm = self.queue.popleft()
            out.append((stamp, p, Rm))
        return out


class TruthPath:
    """N0: Gazebo's odometry, truth at 200 Hz with the true body-frame twist."""

    name = 'truth'

    def __init__(self, *a, **k):
        pass

    def imu(self, t, acc_body, gyro):
        pass

    def truth(self, t, pos, R, vel):
        pass

    def odom(self, t, pos, quat, twist):
        return (t, pos, quat, twist)


class RawPath:
    """Each noisy pose as it arrives (no estimator); the twist differentiates the last two."""

    name = 'raw'

    def __init__(self, level, rng, scale=1.0):
        self.sensor = PoseSensor(level, rng, scale)
        self.last = None
        self.prev = None
        self.out = None

    def imu(self, t, acc_body, gyro):
        pass

    def truth(self, t, pos, R, vel):
        for stamp, p, Rm in self.sensor.sample(t, pos, R):
            self.prev, self.last = self.last, (stamp, p, Rm)
            v = np.zeros(3)
            if self.prev is not None and stamp > self.prev[0]:
                v = (p - self.prev[1]) / (stamp - self.prev[0])
            self.out = (stamp, p, mat_to_quat_xyzw(Rm), Rm.T @ v)

    def odom(self, t, pos, quat, twist):
        """At the 200 Hz odometry tick: the latest delivered pose (None before the first)."""
        return self.out


class EstimatorPath:
    """A constant-acceleration Kalman filter per axis driven by the IMU (world-frame specific force
    plus g, at 200 Hz) and corrected by the delayed poses, replaying the IMU since each pose's
    stamp. Its attitude is the truth within the sensor's attitude error."""

    name = 'est'

    def __init__(self, level, rng, scale=1.0):
        c = LEVELS[level]
        self.sensor = PoseSensor(level, rng, scale)
        self.rng = rng
        self.imu_sigma = c['imu'] * scale
        self.bias = rng.normal(0, c['imu_bias'] * scale, 3)
        self.scale = 1.0 + rng.normal(0, c['imu_scale'] * scale, 3)
        self.r_pos = np.array([c['sig_h'], c['sig_h'], c['sig_v']]) * scale
        self.q_acc = 0.5 + 2.0 * self.imu_sigma            # [m/s^2] process noise
        self.x = None                                       # [pos(3), vel(3)]
        self.P = None
        self.t = None
        self.R_est = None
        self._fq = {}
        self._R = None
        self.hist = deque()                                 # (t, acc_world, dt) since the oldest pending pose
        self._acc_sum = np.zeros(3)
        self._n = 0

    def _FQ(self, dt):
        key = round(dt, 6)
        fq = self._fq.get(key)
        if fq is None:
            F = np.eye(6)
            F[0:3, 3:6] = np.eye(3) * dt
            Q = np.zeros((6, 6))
            q = self.q_acc ** 2
            Q[0:3, 0:3] = np.eye(3) * q * dt ** 4 / 4
            Q[0:3, 3:6] = Q[3:6, 0:3] = np.eye(3) * q * dt ** 3 / 2
            Q[3:6, 3:6] = np.eye(3) * q * dt ** 2
            fq = self._fq[key] = (F, Q)
        return fq

    def _predict(self, x, P, a, dt):
        x = x.copy()
        x[0:3] += x[3:6] * dt + 0.5 * a * dt * dt
        x[3:6] += a * dt
        F, Q = self._FQ(dt)
        return x, F @ P @ F.T + Q

    def imu(self, t, acc_body, gyro):
        a = acc_body * self.scale + self.bias + self.rng.normal(0, self.imu_sigma, 3)
        self._acc_sum += a
        self._n += 1
        if self._n == 5 and self._R is not None:
            # The ESKF's attitude: within the pose sensor's attitude error of the truth (FAST-LIO's
            # attitude is under 1 deg in the sim); the IMU is rotated to the world frame with it
            self.R_est = self._R @ small_rot(self.sensor.att.at(t))
        if self._n == 5 and self.x is not None and self.R_est is not None:
            acc_w = self.R_est @ (self._acc_sum / 5) - np.array([0, 0, G])
            dt = t - self.t
            self.x, self.P = self._predict(self.x, self.P, acc_w, dt)
            self.hist.append((t, acc_w, dt, self.x.copy(), self.P.copy()))
            self.t = t
            while len(self.hist) > 200:
                self.hist.popleft()
        if self._n == 5:
            self._acc_sum[:] = 0
            self._n = 0

    def truth(self, t, pos, R, vel):
        self._R = R
        for stamp, p, Rm in self.sensor.sample(t, pos, R):
            if self.x is None:
                self.x = np.concatenate([p, np.zeros(3)])
                self.P = np.diag([1e-4] * 3 + [1.0] * 3)
                self.t = t
                continue
            # Roll back to the state at the pose's stamp, correct it, replay the IMU since then
            idx = None
            for i in range(len(self.hist) - 1, -1, -1):
                if self.hist[i][0] <= stamp:
                    idx = i
                    break
            if idx is None:
                x, P = self.x, self.P
                replay = []
            else:
                x, P = self.hist[idx][3].copy(), self.hist[idx][4].copy()
                replay = list(self.hist)[idx + 1:]
            H = np.zeros((3, 6))
            H[:, 0:3] = np.eye(3)
            Rn = np.diag(self.r_pos ** 2 + 1e-6)
            y = p - x[0:3]
            S = H @ P @ H.T + Rn
            K = P @ H.T @ np.linalg.inv(S)
            x = x + K @ y
            P = (np.eye(6) - K @ H) @ P
            newh = deque(list(self.hist)[:idx + 1] if idx is not None else [])
            for (ti, ai, dti, _, _) in replay:
                x, P = self._predict(x, P, ai, dti)
                newh.append((ti, ai, dti, x.copy(), P.copy()))
            self.hist = newh
            self.x, self.P = x, P

    def odom(self, t, pos, quat, twist):
        if self.x is None or self.R_est is None:
            return None
        return (t, self.x[0:3].copy(), mat_to_quat_xyzw(self.R_est), self.R_est.T @ self.x[3:6])


def make_path(kind, level, rng, scale=1.0):
    if level == 'N0':
        return TruthPath()
    return {'raw': RawPath, 'est': EstimatorPath}[kind](level, rng, scale)
