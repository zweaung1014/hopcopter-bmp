#!/usr/bin/env python3
"""Aggregate an evaluation (rl/evaluate.py) into tables, the pre-registered test and plots.

    PYTHONPATH= .venv/bin/python rl/report.py experiment_results/experiment_1

Reads <dir>/data/{episodes,touchdowns,apexes}.csv; writes <dir>/tables.md, <dir>/summary.json and
<dir>/figures/*.png. All metrics come from the simulator's truth.
"""
import json
import math
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402

LEVELS = ['N0', 'N0v', 'N1', 'N2', 'N3']           # ordered by how much the state path degrades
CTLS = ['C0', 'C1', 'C2', 'R1']
NAMES = {'C0': 'C0 classical (raw poses)', 'C1': 'C1 classical+ (estimator)',
         'C2': 'C2 classical+, noise-tuned', 'R1': 'R1 RL residual'}
# dataviz reference palette, categorical slots 1-4 (validated: adjacent CVD dE 11.8, normal 23.8;
# contrast below 3:1 for slots 2-4, so lines carry direct labels and marker shapes, and tables
# give every value)
COLORS = {'C0': '#257de0', 'C1': '#f47230', 'C2': '#00b894', 'R1': '#f2a600'}
MARKERS = {'C0': 'o', 'C1': 's', 'C2': '^', 'R1': 'D'}
INK, INK2, GRID, AXIS = '#191919', '#666666', '#e7e7e7', '#c2c2c2'
FAIL = ('tumble', 'gap', 'hold')
N_BOOT = 2000


def wilson(k, n, z=1.96):
    if n == 0:
        return (math.nan, math.nan)
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (c - h, c + h)


def merge_parts(d):
    """Concatenate <d>/data_parts/*/{episodes,touchdowns,apexes}.csv into <d>/data (the classical
    controllers and R1 are evaluated in separate runs on the same seeds)."""
    parts = os.path.join(d, 'data_parts')
    if not os.path.isdir(parts):
        return
    os.makedirs(os.path.join(d, 'data'), exist_ok=True)
    subs = sorted(os.path.join(parts, x) for x in os.listdir(parts) if os.path.isdir(os.path.join(parts, x)))
    for name in ('episodes.csv', 'touchdowns.csv', 'apexes.csv'):
        frames = [pd.read_csv(os.path.join(p, name)) for p in subs if os.path.exists(os.path.join(p, name))]
        pd.concat(frames, ignore_index=True).to_csv(os.path.join(d, 'data', name), index=False)


def load(d):
    ep = pd.read_csv(os.path.join(d, 'data', 'episodes.csv'))
    td = pd.read_csv(os.path.join(d, 'data', 'touchdowns.csv'))
    ap = pd.read_csv(os.path.join(d, 'data', 'apexes.csv'))
    ep['fail'] = ep.outcome.isin(FAIL).astype(int)
    ep['tumble'] = ep.outcome.isin(('tumble', 'gap')).astype(int)
    return ep, td, ap


def metrics(ep, td, ap):
    """One row per (controller, level), pooled over the courses."""
    rows = []
    for (c, lv), e in ep.groupby(['controller', 'level']):
        t = td[(td.controller == c) & (td.level == lv)]
        a = ap[(ap.controller == c) & (ap.level == lv)]
        le = t[t['mode'].isin(['track', 'retry'])].land_err.dropna()
        n, k = len(e), int(e.fail.sum())
        lo, hi = wilson(k, n)
        drift = e[e.course == 'in_place'].drift_rms.dropna()
        rows.append({
            'controller': c, 'level': lv, 'episodes': n,
            'fail_rate': k / n, 'fail_lo': lo, 'fail_hi': hi,
            'tumble_rate': e.tumble.mean(), 'hold_rate': (e.outcome == 'hold').mean(),
            'timeout_rate': (e.outcome == 'timeout').mean(),
            'land_p50': le.median(), 'land_p95': le.quantile(0.95), 'n_land': len(le),
            'td_tilt_p95': t.tilt_deg.quantile(0.95), 'td_omega_p95': t.omega_dps.quantile(0.95),
            'att_err_p95': t.att_err_deg.quantile(0.95),
            'apex_rms': float(np.sqrt(np.mean(a.apex_err ** 2))) if len(a) else math.nan,
            'drift_rms': drift.mean() if len(drift) else math.nan,
            'retries_per_ep': e.retries.mean(), 'shield_rate': e.shield_rate.mean(),
            'hops_to_goal': e[e.outcome == 'goal'].steered_hops.mean(),
        })
    return pd.DataFrame(rows)


def per_course(ep, td):
    rows = []
    for (c, lv, cn), e in ep.groupby(['controller', 'level', 'course']):
        t = td[(td.controller == c) & (td.level == lv) & (td.course == cn)]
        le = t[t['mode'].isin(['track', 'retry'])].land_err.dropna()
        rows.append({'controller': c, 'level': lv, 'course': cn, 'n': len(e), 'fail_rate': e.fail.mean(),
                     'land_p50': le.median() if len(le) else math.nan,
                     'td_tilt_p95': t.tilt_deg.quantile(0.95) if len(t) else math.nan})
    return pd.DataFrame(rows)


def paired_test(ep, td, a, b, level, rng):
    """Paired bootstrap of b against a at one level, pooled over courses, resampling the
    (course, seed) pairs. Returns the failure-rate difference (a - b) and landing p95 ratio
    (b / a) with 95% intervals."""
    ea = ep[(ep.controller == a) & (ep.level == level)].set_index(['course', 'seed'])
    eb = ep[(ep.controller == b) & (ep.level == level)].set_index(['course', 'seed'])
    keys = ea.index.intersection(eb.index)
    fa, fb = ea.loc[keys, 'fail'].to_numpy(), eb.loc[keys, 'fail'].to_numpy()

    def land_lists(ctl):
        t = td[(td.controller == ctl) & (td.level == level) & td['mode'].isin(['track', 'retry'])]
        g = {k: v.land_err.dropna().to_numpy() for k, v in t.groupby(['course', 'seed'])}
        return [g.get(k, np.zeros(0)) for k in keys]
    la, lb = land_lists(a), land_lists(b)
    n = len(keys)
    diff = fa.mean() - fb.mean()

    def p95(ls, idx):
        v = np.concatenate([ls[i] for i in idx] + [np.zeros(0)])
        return float(np.quantile(v, 0.95)) if len(v) else math.nan
    ratio = p95(lb, range(n)) / p95(la, range(n))
    bd, br = [], []
    for _ in range(N_BOOT):
        idx = rng.integers(0, n, n)
        bd.append(fa[idx].mean() - fb[idx].mean())
        br.append(p95(lb, idx) / p95(la, idx))
    return {'level': level, 'a': a, 'b': b, 'pairs': n, 'fail_a': fa.mean(), 'fail_b': fb.mean(),
            'fail_diff': diff, 'fail_diff_lo': float(np.quantile(bd, 0.025)),
            'fail_diff_hi': float(np.quantile(bd, 0.975)),
            'land_p95_a': p95(la, range(n)), 'land_p95_b': p95(lb, range(n)),
            'land_p95_ratio': ratio, 'ratio_lo': float(np.nanquantile(br, 0.025)),
            'ratio_hi': float(np.nanquantile(br, 0.975))}


def criterion(tests):
    """The pre-registered criterion (docs/RL_hopping.md, section 8), R1 against C2."""
    t = {x['level']: x for x in tests if x['a'] == 'C2' and x['b'] == 'R1'}
    out = {}
    for lv in ('N1', 'N2'):
        x = t.get(lv)
        if x is None:
            continue
        c1 = x['fail_diff_lo'] > 0 and x['fail_diff'] >= 0.2 * x['fail_a']
        c2 = x['land_p95_ratio'] <= 0.8 and x['ratio_hi'] < 1.0
        out[lv] = {'failure_rate_lower': bool(c1), 'landing_p95_lower': bool(c2)}
    x = t.get('N0')
    if x is not None:
        out['N0'] = {'failure_within_2pp': bool(-x['fail_diff'] <= 0.02),
                     'landing_p95_within_2cm': bool(x['land_p95_b'] - x['land_p95_a'] <= 0.02)}
    out['pass'] = all(all(v.values()) for v in out.values()) if out else False
    return out


def style(ax, title, ylabel):
    ax.set_title(title, loc='left', fontsize=10, color=INK)
    ax.set_ylabel(ylabel, fontsize=8.5, color=INK2)
    ax.grid(axis='y', color=GRID, linewidth=0.6)
    ax.set_axisbelow(True)
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    for s in ('left', 'bottom'):
        ax.spines[s].set_color(AXIS)
    ax.tick_params(colors=INK2, labelsize=8)


def plot_degradation(m, path, ctls=CTLS, note=''):
    panels = [('fail_rate', 'Episode failure rate (tumble, gap or hold)', 'fraction of episodes', True),
              ('land_p50', 'Landing error, median', 'm', False),
              ('land_p95', 'Landing error, 95th percentile', 'm', False),
              ('td_tilt_p95', 'Touchdown tilt, 95th percentile', 'deg', False),
              ('td_omega_p95', 'Touchdown body rate, 95th percentile', 'deg/s', False),
              ('apex_rms', 'Apex height error, RMS', 'm', False),
              ('drift_rms', 'In-place drift, RMS from the start (20 s)', 'm', False)]
    fig, axes = plt.subplots(4, 2, figsize=(11, 13.5))
    axes = axes.ravel()
    x = np.arange(len(LEVELS))
    for ax, (col, title, yl, is_rate) in zip(axes, panels):
        for c in ctls:
            s = m[m.controller == c].set_index('level').reindex(LEVELS)
            y = s[col].to_numpy(dtype=float)
            ax.plot(x, y, color=COLORS[c], linewidth=2, marker=MARKERS[c], markersize=7,
                    markeredgecolor='white', markeredgewidth=1.2, label=NAMES[c], zorder=3)
            if is_rate:
                ax.fill_between(x, s.fail_lo.to_numpy(float), s.fail_hi.to_numpy(float), color=COLORS[c],
                                alpha=0.10, linewidth=0, zorder=2)
        # direct labels at each line's last point, nudged apart
        ends = []
        for c in ctls:
            s = m[m.controller == c].set_index('level').reindex(LEVELS)[col].to_numpy(dtype=float)
            ok = np.flatnonzero(np.isfinite(s))
            if len(ok):
                ends.append((s[ok[-1]], ok[-1], c))
        ends.sort()
        lo, hi = ax.get_ylim()
        gap = 0.06 * (hi - lo)
        last = -math.inf
        for v, i, c in ends:
            yv = max(v, last + gap)
            ax.annotate(c, (x[i], v), xytext=(x[i] + 0.18, yv), fontsize=8, color=INK, va='center',
                        annotation_clip=False)
            last = yv
        ax.set_xticks(x, LEVELS)
        ax.set_xlim(-0.2, len(LEVELS) - 0.45)
        style(ax, title, yl)
        if is_rate:
            ax.set_ylim(bottom=0)
    ax = axes[-1]
    ax.axis('off')
    handles, labels = axes[0].get_legend_handles_labels()
    ax.legend(handles, labels, loc='center', frameon=False, fontsize=9, title='Controller',
              title_fontsize=9)
    ax.text(0.5, 0.08, 'Noise levels: N0 truth at 200 Hz; N0v Vicon-like; N1 FAST-LIO-like;\n'
            'N2 2x N1; N3 4x N1 + outliers. Bands: 95% Wilson intervals. hopsim, pooled over courses.'
            + note,
            ha='center', fontsize=8, color=INK2, transform=ax.transAxes)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def plot_training(log, path):
    rows = [json.loads(line) for line in open(log) if line.strip()]
    st = np.array([r['steps'] for r in rows]) / 1000
    ret = pd.Series([r['ep_return'] for r in rows]).rolling(5, min_periods=1).mean()
    n = np.array([sum(r['outcomes'].values()) for r in rows], float)
    fail = pd.Series([sum(r['outcomes'].get(k, 0) for k in FAIL) for r in rows]) / n
    fail = fail.rolling(5, min_periods=1).mean()
    total = st[-1]
    fig, axes = plt.subplots(1, 2, figsize=(11, 3.6))
    for ax, y, title, yl in ((axes[0], ret, 'Training return per episode (rolling mean of 5 logs)',
                              'return'),
                             (axes[1], fail, 'Training failures (tumble, gap or hold), rolling mean',
                              'fraction of the last 200 episodes')):
        ax.plot(st, y, color=COLORS['R1'], linewidth=2, zorder=3)
        for frac, txt, ha in ((0.2, '+N1, N2 ', 'right'), (0.3, ' full scale', 'left'), (0.5, ' +N3', 'left')):
            ax.axvline(frac * total, color=AXIS, linewidth=1, linestyle=':', zorder=1)
            ax.text(frac * total, 1.01, txt, transform=ax.get_xaxis_transform(), fontsize=7.5,
                    color=INK2, va='bottom', ha=ha)
        ax.set_xlabel('environment steps (hops), thousands', fontsize=8.5, color=INK2)
        style(ax, title, yl)
        ax.set_title(title, loc='left', fontsize=10, color=INK, pad=16)
    axes[1].set_ylim(bottom=0)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def plot_tests(tests, path):
    t = [x for x in tests if x['a'] == 'C2' and x['b'] == 'R1']
    t = sorted(t, key=lambda x: LEVELS.index(x['level']))
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 3.6))
    y = np.arange(len(t))
    for i, x in enumerate(t):
        a1.plot([x['fail_diff_lo'] * 100, x['fail_diff_hi'] * 100], [i, i], color=COLORS['R1'], linewidth=2)
        a1.plot(x['fail_diff'] * 100, i, 'D', color=COLORS['R1'], markersize=7, markeredgecolor='white')
        a1.annotate(f"{x['fail_diff'] * 100:+.1f}", (x['fail_diff_hi'] * 100, i), xytext=(6, 0),
                    textcoords='offset points', va='center', fontsize=8, color=INK)
        a2.plot([x['ratio_lo'], x['ratio_hi']], [i, i], color=COLORS['R1'], linewidth=2)
        a2.plot(x['land_p95_ratio'], i, 'D', color=COLORS['R1'], markersize=7, markeredgecolor='white')
        a2.annotate(f"{x['land_p95_ratio']:.2f}", (x['ratio_hi'], i), xytext=(6, 0), textcoords='offset points',
                    va='center', fontsize=8, color=INK)
    a1.axvline(0, color=AXIS, linewidth=1)
    a2.axvline(1, color=AXIS, linewidth=1)
    a2.axvline(0.8, color=AXIS, linewidth=1, linestyle=':')
    for ax in (a1, a2):
        ax.set_yticks(y, [x['level'] for x in t])
        ax.invert_yaxis()
    style(a1, 'Failure rate, C2 minus R1 (positive: RL fails less)', 'noise level')
    a1.set_xlabel('percentage points, paired bootstrap 95% CI', fontsize=8.5, color=INK2)
    style(a2, 'Landing p95, R1 / C2 (below 1: RL lands tighter)', '')
    a2.set_xlabel('ratio, paired bootstrap 95% CI (dotted: the 0.8 criterion)', fontsize=8.5, color=INK2)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def fmt(v, nd=3):
    return '–' if v is None or (isinstance(v, float) and not math.isfinite(v)) else f'{v:.{nd}f}'


def tables(m, pc, tests, crit):
    L = []
    L.append('### Pooled over courses, by noise level\n')
    L.append('| Level | Controller | Episodes | Failure rate [95% CI] | Tumble/gap | Hold | Timeout | '
             'Landing p50 / p95 [m] | Touchdown tilt p95 [deg] | Touchdown rate p95 [deg/s] | '
             'Attitude err p95 [deg] | Apex RMS [m] | In-place drift [m] | Retries/ep | Shielded |')
    L.append('|' + '---|' * 15)
    for lv in LEVELS:
        for c in CTLS:
            r = m[(m.controller == c) & (m.level == lv)]
            if not len(r):
                continue
            r = r.iloc[0]
            L.append(f"| {lv} | {c} | {r.episodes} | {r.fail_rate:.3f} [{r.fail_lo:.3f}, {r.fail_hi:.3f}] | "
                     f"{r.tumble_rate:.3f} | {r.hold_rate:.3f} | {r.timeout_rate:.3f} | "
                     f"{fmt(r.land_p50)} / {fmt(r.land_p95)} | {fmt(r.td_tilt_p95, 1)} | {fmt(r.td_omega_p95, 0)} | "
                     f"{fmt(r.att_err_p95, 2)} | {fmt(r.apex_rms)} | {fmt(r.drift_rms)} | "
                     f"{r.retries_per_ep:.2f} | {r.shield_rate:.3f} |")
    L.append('\n### Failure rate by course\n')
    courses = list(dict.fromkeys(pc.course))
    L.append('| Level | Controller | ' + ' | '.join(courses) + ' |')
    L.append('|' + '---|' * (2 + len(courses)))
    for lv in LEVELS:
        for c in CTLS:
            cells = []
            for cn in courses:
                r = pc[(pc.controller == c) & (pc.level == lv) & (pc.course == cn)]
                cells.append(fmt(r.fail_rate.iloc[0], 2) if len(r) else '–')
            L.append(f'| {lv} | {c} | ' + ' | '.join(cells) + ' |')
    L.append('\n### Median landing error by course [m]\n')
    L.append('| Level | Controller | ' + ' | '.join(courses) + ' |')
    L.append('|' + '---|' * (2 + len(courses)))
    for lv in LEVELS:
        for c in CTLS:
            cells = []
            for cn in courses:
                r = pc[(pc.controller == c) & (pc.level == lv) & (pc.course == cn)]
                cells.append(fmt(r.land_p50.iloc[0], 3) if len(r) else '–')
            L.append(f'| {lv} | {c} | ' + ' | '.join(cells) + ' |')
    L.append('\n### Paired comparisons (bootstrap over (course, seed) pairs, 2000 resamples)\n')
    L.append('| Level | A | B | Pairs | Failure A | Failure B | A − B [95% CI] | Landing p95 A / B [m] | '
             'B / A [95% CI] |')
    L.append('|' + '---|' * 9)
    for x in sorted(tests, key=lambda x: (x['a'], LEVELS.index(x['level']))):
        L.append(f"| {x['level']} | {x['a']} | {x['b']} | {x['pairs']} | {x['fail_a']:.3f} | {x['fail_b']:.3f} | "
                 f"{x['fail_diff']:+.3f} [{x['fail_diff_lo']:+.3f}, {x['fail_diff_hi']:+.3f}] | "
                 f"{x['land_p95_a']:.3f} / {x['land_p95_b']:.3f} | "
                 f"{x['land_p95_ratio']:.2f} [{x['ratio_lo']:.2f}, {x['ratio_hi']:.2f}] |")
    L.append('\n### Pre-registered criterion (R1 against C2)\n')
    L.append('```\n' + json.dumps(crit, indent=1) + '\n```')
    return '\n'.join(L)


def main():
    d = sys.argv[1]
    merge_parts(d)
    ep, td, ap = load(d)
    m = metrics(ep, td, ap)
    pc = per_course(ep, td)
    rng = np.random.default_rng(12345)
    tests = []
    for lv in LEVELS:
        for a in ('C2', 'C1'):
            if {a, 'R1'} <= set(ep[ep.level == lv].controller):
                tests.append(paired_test(ep, td, a, 'R1', lv, rng))
    crit = criterion(tests)
    os.makedirs(os.path.join(d, 'figures'), exist_ok=True)
    plot_degradation(m, os.path.join(d, 'figures', 'degradation.png'))
    plot_degradation(m, os.path.join(d, 'figures', 'degradation_estimator.png'), ctls=['C1', 'C2', 'R1'],
                     note='\nC0 left out: its failures from N1 on would dwarf the scales.')
    log = os.path.join(d, 'training', 'train_log.jsonl')
    if os.path.exists(log):
        plot_training(log, os.path.join(d, 'figures', 'training.png'))
    if tests:
        plot_tests(tests, os.path.join(d, 'figures', 'paired_R1_vs_C2.png'))
    with open(os.path.join(d, 'tables.md'), 'w') as f:
        f.write(tables(m, pc, tests, crit) + '\n')
    m.to_csv(os.path.join(d, 'data', 'metrics_by_level.csv'), index=False)
    pc.to_csv(os.path.join(d, 'data', 'metrics_by_course.csv'), index=False)
    with open(os.path.join(d, 'summary.json'), 'w') as f:
        json.dump({'tests': tests, 'criterion': crit}, f, indent=1, default=float)
    print(json.dumps(crit, indent=1))


if __name__ == '__main__':
    main()
