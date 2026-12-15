"""The RL residual at the steering apex (docs/RL_hopping.md): observation, action, shield, policy.

Pure numpy, shared by training (rl/envs/hop_env.py) and deployment (hopcopter's
`controller_mode: rl`), so the robot sees exactly what the policy was trained on.

At each steering apex the classical decision (HopController.decide_and_steer) has chosen the hop:
its landing attitude z_land (which, through the stance, launches the next hop) and the apex the
next push aims at. The policy adds a residual a in [-1, 1]^3:

  a[0]  tilt the landing axis along the hop direction, up to ACTION_SCALE[0] (6 deg)
  a[1]  tilt it across the hop direction, up to ACTION_SCALE[1] (6 deg)
  a[2]  change the next apex by up to ACTION_SCALE[2] (0.25 m)

The shield then makes the residual safe (fix 2 of the plan review: the classical limit_tilt acts on
the takeoff, so it cannot guard a changed landing axis):
  1. the landing axis' tilt is clamped to the controller's landing_tilt_max (20 deg) directly;
  2. the apex stays within [APEX_MIN, pump_apex_max] and, for a hop to a waypoint, above the
     clearance re-check's least apex on the cached map;
  3. the hop the changed axis actually flies (the stance model inverted, then HopModel.forward)
     must land on finite, seen ground no more than 0.3 m below both the takeoff's and the
     target's, and within LAND_RADIUS of the target; otherwise the residual is halved, up to
     three times, and then dropped (the classical hop).
"""

import math

import numpy as np

from .takeoff_solver import slerp, tilt_of

ACTION_SCALE = (math.radians(6.0), math.radians(6.0), 0.25)
APEX_MIN = 0.4
LAND_RADIUS = 0.5
GAP_DROP = 0.3
SOLVES = ('push', 'leg', 'capped', 'pump', 'blocked', 'stall')
MODES = ('track', 'retry', 'goal', 'idle', 'hold')
PATCH = (-0.3, -0.1, 0.1, 0.3)          # terrain samples around the target, hop frame [m]
OBS_DIM = 42 + len(PATCH) ** 2          # 58


def hop_frame(foot, target, v_in):
    """Unit vectors (along, across) of the hop: from the foot to the target, or along the arrival
    when the hop is (almost) in place."""
    d = np.asarray(target, dtype=float)[:2] - np.asarray(foot, dtype=float)[:2]
    n = float(np.linalg.norm(d))
    if n < 0.05:
        d = np.asarray(v_in, dtype=float)[:2]
        n = float(np.linalg.norm(d))
    u = d / n if n > 1e-6 else np.array([1.0, 0.0])
    return u, np.array([-u[1], u[0]])


def rotate(v, axis, angle):
    """v rotated by angle [rad] about the unit axis (Rodrigues)."""
    v = np.asarray(v, dtype=float)
    k = np.asarray(axis, dtype=float)
    c, s = math.cos(angle), math.sin(angle)
    return v * c + np.cross(k, v) * s + k * float(np.dot(k, v)) * (1.0 - c)


def d_out_from_landing(model, v_in, z_land):
    """The takeoff direction a landing attitude z_land launches (the stance model, fcn1, inverted:
    z_land = slerp(a, d_out, 1 / k2), so d_out lies k2 times as far along the same great circle)."""
    a = -np.asarray(v_in, dtype=float) / np.linalg.norm(v_in)
    th = math.acos(max(-1.0, min(1.0, float(np.dot(a, z_land)))))
    if th < 1e-9:
        return a
    k = np.cross(a, z_land)
    k /= np.linalg.norm(k)
    return rotate(a, k, model.k2_at(v_in) * th)


def clamp_tilt(z, tilt_max):
    """z with its tilt from the vertical clamped to tilt_max, keeping its azimuth."""
    t = tilt_of(z)
    if t <= tilt_max:
        return np.asarray(z, dtype=float)
    return slerp(np.array([0.0, 0.0, 1.0]), z, tilt_max / t)


def _target(ctrl, d, hop):
    if d is not None and d.mode in ('track', 'retry'):
        x, y, h = ctrl.tracker.path[d.land]
        return np.array([x, y]), h
    return np.asarray(hop['target'], dtype=float)[:2], ctrl.desired_rel_z


def observe(ctrl, d, hop, state):
    """The policy's observation at a steering apex: only what the controller itself knows (its
    state estimate, the map, the plan, the classical decision). state: dict with the controller's
    'pos' (3), 'v' (world velocity, 3), 'quat' (x, y, z, w), 'z_f', and the previous apex's
    'prev_err' (2, foot prediction minus the previous aim, world), 'prev_apex_err', 'prev_push'."""
    foot = np.asarray(hop['foot'], dtype=float)[:2]
    v_in = np.asarray(hop['v_in'], dtype=float)
    target, h_plan = _target(ctrl, d, hop)
    u, n = hop_frame(foot, target, v_in)

    def hf(v2):
        return [float(np.dot(v2, u)), float(np.dot(v2, n))]
    ground_p = float(hop['ground'])
    g_t = ctrl.ground_at(*target)
    rel = target - foot
    # the waypoint after the target (the lookahead), relative to the target
    nxt = np.zeros(3)
    if d is not None and d.mode in ('track', 'retry') and d.land + 1 < len(ctrl.tracker.path):
        x2, y2, h2 = ctrl.tracker.path[d.land + 1]
        nxt = np.array(hf(np.array([x2, y2]) - target) + [h2])
    z_land = np.asarray(hop['z_land'], dtype=float)
    x, y, zq, w = state['quat']
    z_body = np.array([2 * (x * zq + y * w), 2 * (y * zq - x * w), 1 - 2 * (x * x + y * y)])
    v = np.asarray(state['v'], dtype=float)
    solve = np.zeros(len(SOLVES))
    if hop.get('solve') in SOLVES:
        solve[SOLVES.index(hop['solve'])] = 1.0
    mode = np.zeros(len(MODES))
    if d is not None and d.mode in MODES:
        mode[MODES.index(d.mode)] = 1.0
    o = [
        *(np.array(hf(v[:2])) / 3.0), v[2] / 3.0,                          # 3  velocity (hop frame)
        (state['z_f'] - ground_p) / 1.5,                                    # 1  height above the landing
        float(hop.get('fall_t', 0.4)) / 0.5,                                # 1  predicted fall time
        *(np.array(hf(rel)) / 2.0), float(np.linalg.norm(rel)) / 2.0,       # 3  target from the foot
        (g_t - ground_p) / 1.0, h_plan / 1.0,                               # 2  climb and planned apex
        *(nxt / np.array([2.0, 2.0, 1.0])),                                 # 3  lookahead waypoint
        *(np.array(hf(v_in[:2])) / 3.0), v_in[2] / 5.0,                     # 3  arrival velocity
        *(np.array(hf(z_land[:2])) * 3.0), (z_land[2] - 0.97) * 10.0,       # 3  classical landing axis
        float(hop['apex']) / 1.0,                                           # 1  classical apex
        math.degrees(float(hop.get('tilt_needed', 0.0))) / 20.0,            # 1  tilt the solve needed
        float(hop.get('theta_v', 0.0)),                                     # 1  redirection [rad]
        *solve, *mode,                                                      # 11
        float(getattr(d, 'retries', 0) or 0) / 2.0,                         # 1
        *(np.array(hf(z_body[:2])) * 3.0),                                  # 2  body tilt now
        *(np.array(hf(np.asarray(state.get('prev_err', (0.0, 0.0)), dtype=float))) / 0.5),  # 2
        float(state.get('prev_apex_err', 0.0)) / 0.2,                       # 1
        float(state.get('prev_push', 0.0)) / 0.2,                           # 1
        1.0 if ctrl.emap is not None and ctrl.emap.lidar else 0.0,          # 1
        float(hop.get('raised', 0.0)) / 0.5,                                # 1
    ]
    for da in PATCH:                                                        # 16 terrain
        for dc in PATCH:
            q = target + da * u + dc * n
            g = ctrl.ground_at(*q, unseen=math.nan)
            o.append(-1.0 if not math.isfinite(g) else max(-1.0, min(1.0, (g - g_t) / 0.5)))
    out = np.asarray(o, dtype=np.float32)
    assert out.shape == (OBS_DIM,), out.shape
    return np.clip(out, -5.0, 5.0)


def apply_residual(ctrl, d, hop, action, scale=1.0):
    """The hop with the residual action applied and shielded. Returns (hop, info); hop is a new
    dict (the classical one is not changed). scale multiplies the action (curriculum)."""
    a = np.clip(np.asarray(action, dtype=float), -1.0, 1.0) * scale
    info = {'shield': 0, 'clamped_tilt': False, 'apex_floor': False, 'action': a.copy()}
    if hop.get('solve') == 'stall' or hop.get('v_in') is None or not np.any(a):
        return hop, info
    m = ctrl.hop_model
    foot = np.asarray(hop['foot'], dtype=float)[:2]
    v_in = np.asarray(hop['v_in'], dtype=float)
    if float(np.linalg.norm(v_in)) < 0.5:
        return hop, info
    target, _ = _target(ctrl, d, hop)
    u, n = hop_frame(foot, target, v_in)
    ground_p = float(hop['ground'])
    hop_target = np.asarray(hop['target'], dtype=float)[:2]
    g_t = ctrl.ground_at(*hop_target)
    dz = float(hop['dz'])
    z_next = np.asarray(hop['z_next'], dtype=float)
    to_waypoint = d is not None and d.mode in ('track', 'retry') and hop.get('solve') not in ('pump', 'blocked')
    floor = APEX_MIN
    if to_waypoint:
        need = ctrl.clearance_need(foot, hop_target, ground_p, dz)
        if math.isfinite(need):
            floor = max(floor, need + ctrl.apex_clear_margin)
    tilt_max = ctrl.landing_tilt_max
    for k in range(4):
        s = 0.5 ** k
        z = np.asarray(hop['z_land'], dtype=float)
        z = rotate(z, np.array([-u[1], u[0], 0.0]), s * a[0] * ACTION_SCALE[0])   # toward +u
        z = rotate(z, np.array([u[0], u[1], 0.0]), s * a[1] * ACTION_SCALE[1])    # toward -n
        z = z / np.linalg.norm(z)
        clamped = tilt_of(z) > tilt_max
        z = clamp_tilt(z, tilt_max)
        h = float(hop['apex']) + s * a[2] * ACTION_SCALE[2]
        h_clamped = min(max(h, APEX_MIN), ctrl.pump_apex_max)
        floored = h_clamped < floor
        h_clamped = max(h_clamped, floor) if floor <= ctrl.pump_apex_max else h_clamped
        d_out = d_out_from_landing(m, v_in, z)
        f = m.forward(foot, v_in, d_out, h_clamped, dz, z_next) if d_out[2] > 0.05 else None
        ok = f is not None
        if ok:
            land = np.asarray(f.land, dtype=float)
            g = ctrl.ground_at(*land, unseen=math.nan)
            ok = (math.isfinite(g) and g >= min(ground_p, g_t) - GAP_DROP
                  and float(np.linalg.norm(land - hop_target)) <= LAND_RADIUS)
        if ok:
            new = dict(hop)
            new.update({'z_land': z, 'apex': h_clamped, 'f_rl': f, 'shielded': k > 0 or clamped or floored,
                        'z_land_classical': np.asarray(hop['z_land'], dtype=float),
                        'apex_classical': float(hop['apex'])})
            info.update(shield=k, clamped_tilt=clamped, apex_floor=floored)
            return new, info
    info['shield'] = 4
    new = dict(hop)
    new['shielded'] = True
    return new, info


class MlpPolicy:
    """The exported SAC actor: tanh(mu(relu MLP(obs))). Weights from rl/export_policy.py (.npz with
    W0, b0, W1, b1, ..., Wmu, bmu)."""

    def __init__(self, path):
        z = np.load(path)
        self.layers = []
        i = 0
        while f'W{i}' in z:
            self.layers.append((z[f'W{i}'], z[f'b{i}']))
            i += 1
        self.mu = (z['Wmu'], z['bmu'])
        self.scale = float(z['action_scale']) if 'action_scale' in z else 1.0

    def __call__(self, obs):
        x = np.asarray(obs, dtype=np.float32)
        for W, b in self.layers:
            x = np.maximum(W @ x + b, 0.0)
        return np.tanh(self.mu[0] @ x + self.mu[1])


class ApexResidual:
    """The deployed hook: HopCycle.policy / hopcopter calls it at each steering apex with the
    classical decision and returns the shielded hop. It keeps the previous apex's feedback."""

    def __init__(self, policy, ctrl):
        self.policy = policy
        self.ctrl = ctrl
        self.prev_aim = None
        self.prev_target_apex = None
        self.state = {'prev_err': np.zeros(2), 'prev_apex_err': 0.0, 'prev_push': 0.0}
        self.last_info = None
        self.last_obs = None

    def feedback(self, foot, climb_apex=None, push_time=None):
        """At each steering apex before observe(): the predicted foot touchdown against the
        previous aim, and the climb just flown against its target apex."""
        if self.prev_aim is not None:
            self.state['prev_err'] = np.asarray(foot, dtype=float)[:2] - self.prev_aim
        if climb_apex is not None and self.prev_target_apex is not None:
            self.state['prev_apex_err'] = climb_apex - self.prev_target_apex
        if push_time is not None:
            self.state['prev_push'] = push_time

    def observation(self, ev, quat, d, hop):
        ev_state = dict(self.state, v=ev['v'], quat=quat, z_f=float(ev['z_f']))
        return observe(self.ctrl, d, hop, ev_state)

    def commit(self, d, hop):
        if d is not None and d.mode in ('track', 'retry', 'goal'):
            self.prev_aim = np.array([d.aim_x, d.aim_y])
        else:
            self.prev_aim = np.asarray(hop['foot'], dtype=float)[:2]
        self.prev_target_apex = float(hop['apex'])

    def prepare(self, ev, quat, d, hop):
        """Feedback and observation at a steering apex. ev: the apex's 'v' (world velocity the
        decision used), 'z_f', 'climb' (PushController.Climb or None) and 'climb_apex'; quat: the
        controller's orientation (x, y, z, w)."""
        climb = ev.get('climb')
        self.feedback(hop['foot'], ev.get('climb_apex'),
                      climb.duration if climb is not None and climb.duration is not None else 0.0)
        obs = self.observation(ev, quat, d, hop)
        self.last_obs = obs
        return obs

    def before(self, cycle, d, hop):
        """prepare() from a HopCycle (hopsim)."""
        return self.prepare(cycle.apex_event, cycle.quat, d, hop)

    def after(self, d, hop, action, scale=1.0):
        """The residual applied and shielded (the second half of __call__)."""
        new, info = apply_residual(self.ctrl, d, hop, action, scale)
        self.last_info = info
        self.commit(d, new)
        return new

    def __call__(self, cycle, d, hop):
        obs = self.before(cycle, d, hop)
        return self.after(d, hop, self.policy(obs))
