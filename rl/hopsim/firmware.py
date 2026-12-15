"""The parts of the Crazyflie firmware that act while hopcopter hops, ported to Python, and
CrazySim's motor model.

- The legacy RPYT commander (crtp_commander_rpyt.c): absolute roll/pitch [deg], a yaw rate
  [deg/s], raw thrust; a thrust under MIN_THRUST (1000) is 0.
- controller_pid.c with attitude_pid_controller.c and pid.c: the attitude PID (6, 3, 0) and the
  rate PID (250, 500, 2.5) at 500 Hz, the yaw PIDs, the integration limits, the int16 output
  saturation, the yaw setpoint integrated from the rate, and the reset of every PID when the
  thrust is 0 (hopcopter's apex tick relies on it). The platform_defaults_sitl.h values.
- power_distribution_quadrotor.c (legacy quad-X mixer, the cap at UINT16_MAX, idle thrust 0).
- CrazySim: PWM2OMEGA (zero below PWM 1000), MulticopterMotorModel's first-order rotor speed
  (12.5 ms up, 25 ms down), thrust 28e-8 w^2, moment constant 0.005964552.

Conventions here are standard right-handed ZYX Euler angles and body rates. The firmware's pitch
is inverted (legacy), and so are its pitch rate and mixer pitch column; the two inversions cancel,
so the same gains act on the same physics. hopcopter's commands (heading.tilt_rp) are standard ZYX.
The state estimate is the true attitude plus optional noise: the firmware's Kalman filter is not
ported (in SITL it is fed Gazebo's pose)."""

import numpy as np

MIN_THRUST = 1000
UINT16_MAX = 65535
MOTOR_K = 28e-8
MOMENT_K = 0.005964552
MAX_OMEGA = 3052.0
# m1..m4 positions (x, y) in the body frame, and spin: +1 ccw (reaction torque -z), -1 cw
MOTOR_XY = np.array([[0.07425, -0.07425], [-0.07425, -0.07425], [-0.07425, 0.07425], [0.07425, 0.07425]])
MOTOR_SPIN = np.array([1.0, -1.0, 1.0, -1.0])


def pwm2omega(pwm):
    pwm = np.asarray(pwm, dtype=float)
    return np.where(pwm < 1000, 0.0, 0.04076521 * pwm + 380.8359)


def sat_int16(x):
    return max(-32767.0, min(32767.0, x))


class Pid:
    """pid.c: P on the error, D on the measurement (no filter: the SITL defaults disable it), I
    clamped to i_limit, optional output limit."""

    def __init__(self, kp, ki, kd, dt, i_limit=0.0, output_limit=0.0):
        self.kp, self.ki, self.kd, self.dt = kp, ki, kd, dt
        self.i_limit, self.output_limit = i_limit, output_limit
        self.reset(0.0)

    def reset(self, measured):
        self.integ = 0.0
        self.error = 0.0
        self.prev_measured = measured

    def update(self, desired, measured, error=None):
        self.error = desired - measured if error is None else error
        out = self.kp * self.error
        out += self.kd * (-(measured - self.prev_measured) / self.dt)
        self.integ += self.error * self.dt
        if self.i_limit:
            self.integ = max(-self.i_limit, min(self.i_limit, self.integ))
        out += self.ki * self.integ
        if self.output_limit:
            out = max(-self.output_limit, min(self.output_limit, out))
        self.prev_measured = measured
        return out


class Firmware:
    """The stabilizer's attitude path at ATTITUDE_RATE (500 Hz). step() takes the attitude
    estimate (ZYX deg) and the gyro (deg/s) and returns the four motor PWMs."""

    def __init__(self, gain_scale=1.0, dt=0.002):
        s = gain_scale
        self.dt = dt
        self.roll = Pid(6.0 * s, 3.0 * s, 0.0, dt, 20.0)
        self.pitch = Pid(6.0 * s, 3.0 * s, 0.0, dt, 20.0)
        self.yaw = Pid(6.0 * s, 1.0 * s, 0.35 * s, dt, 360.0)
        self.roll_rate = Pid(250.0 * s, 500.0 * s, 2.5 * s, dt, 33.3)
        self.pitch_rate = Pid(250.0 * s, 500.0 * s, 2.5 * s, dt, 33.3)
        self.yaw_rate = Pid(120.0 * s, 16.7 * s, 0.0, dt, 166.7)
        self.yaw_desired = 0.0
        self.setpoint = (0.0, 0.0, 0.0, 0)     # roll, pitch [deg], yaw rate [deg/s], thrust

    def command(self, roll, pitch, yaw_rate, thrust):
        """The legacy commander: a thrust under MIN_THRUST is 0."""
        thrust = int(round(thrust))
        thrust = 0 if thrust < MIN_THRUST else min(thrust, 60000)
        self.setpoint = (roll, pitch, yaw_rate, thrust)

    def step(self, rpy_deg, gyro_deg):
        roll_d, pitch_d, yaw_rate_d, thrust = self.setpoint
        r, p, y = rpy_deg
        # Rate-controlled yaw moves the yaw setpoint
        self.yaw_desired = _cap_angle(self.yaw_desired + yaw_rate_d * self.dt)
        rr = self.roll.update(roll_d, r)
        pr = self.pitch.update(pitch_d, p)
        e = _cap_angle(self.yaw_desired - y)
        # D on the measured yaw, kept continuous across the wrap (the repo's firmware fix)
        dy = y - self.yaw.prev_measured
        if dy > 180.0:
            self.yaw.prev_measured += 360.0
        elif dy < -180.0:
            self.yaw.prev_measured -= 360.0
        yr = self.yaw.update(self.yaw_desired, y, error=e)
        ur = sat_int16(self.roll_rate.update(rr, gyro_deg[0]))
        up = sat_int16(self.pitch_rate.update(pr, gyro_deg[1]))
        uy = sat_int16(self.yaw_rate.update(yr, gyro_deg[2]))
        if thrust == 0:
            for pid, m in ((self.roll, r), (self.pitch, p), (self.yaw, y), (self.roll_rate, gyro_deg[0]),
                           (self.pitch_rate, gyro_deg[1]), (self.yaw_rate, gyro_deg[2])):
                pid.reset(m)
            self.yaw_desired = y
            return np.zeros(4)
        # Legacy quad-X mixer (int16 halves, as the firmware), in standard torque signs
        hr, hp = float(int(ur / 2.0)), float(int(up / 2.0))
        m = np.array([thrust - hr - hp - uy,
                      thrust - hr + hp + uy,
                      thrust + hr + hp - uy,
                      thrust + hr - hp + uy])
        top = m.max()
        if top > UINT16_MAX:
            m -= top - UINT16_MAX
        return np.maximum(m, 0.0)


def _cap_angle(a):
    while a > 180.0:
        a -= 360.0
    while a < -180.0:
        a += 360.0
    return a


class Motors:
    """CrazySim's MulticopterMotorModel on PWM2OMEGA: rotor speed with first-order lag."""

    def __init__(self, k_scale=1.0, tau_scale=1.0):
        self.k = MOTOR_K * k_scale
        self.tau_up = 0.0125 * tau_scale
        self.tau_down = 0.025 * tau_scale
        self.omega = np.zeros(4)

    def step(self, pwm, dt):
        ref = np.minimum(pwm2omega(pwm), MAX_OMEGA)
        tau = np.where(ref > self.omega, self.tau_up, self.tau_down)
        self.omega += (ref - self.omega) * (1.0 - np.exp(-dt / tau))
        return self.k * self.omega ** 2
