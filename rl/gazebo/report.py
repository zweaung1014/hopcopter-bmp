#!/usr/bin/env python3
"""Tables and figures for the Gazebo evaluation (rl/gazebo/run.py), and the sim-to-sim gap against
hopsim's experiment 1 on the same courses, levels and controllers.

    PYTHONPATH= .venv/bin/python rl/gazebo/report.py experiment_results/experiment_2_gazebo \\
        --hopsim experiment_results/experiment_1/data

Reads <dir>/data/{episodes,touchdowns,apexes}.csv (and each R1 episode's apex_decisions CSV for the
residual's actions and the shield), writes <dir>/tables.md, <dir>/summary.json and
<dir>/figures/*.png. Failure = tumble, gap, hold or stall (as hopsim's, plus stall: no touchdown for
5 s); episodes that ended in a runner error are left out and counted."""

import argparse
import json
import math
import os

import numpy as np
import pandas as pd

LEVELS = ['N0', 'N1', 'N2']
CTLS = ['C0', 'C1', 'C2', 'R1']
COURSES = ['in_place', 'flat_out', 'low_wall_out', 'stairs', 'lilypads']
FAIL = ('tumble', 'gap', 'hold', 'stall')
COLORS = {'C0': '#257de0', 'C1': '#f47230', 'C2': '#00b894', 'R1': '#f2a600'}
MARKERS = {'C0': 'o', 'C1': 's', 'C2': '^', 'R1': 'D'}
INK, INK2, GRID = '#1f1f1f', '#6b6b6b', '#e6e6e6'


def wilson(k, n, z=1.96):
    if n == 0:
        return (math.nan, math.nan)
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (max(0.0, c - h), min(1.0, c + h))


def fmt(v, n=3):
    return '–' if v is None or (isinstance(v, float) and not math.isfinite(v)) else f'{v:.{n}f}'


def load(d):
    ep = pd.read_csv(os.path.join(d, 'data', 'episodes.csv'))
    td = pd.read_csv(os.path.join(d, 'data', 'touchdowns.csv'))
    ap = pd.read_csv(os.path.join(d, 'data', 'apexes.csv'))
    n_err = int((ep.outcome == 'error').sum())
    ep = ep[ep.outcome != 'error'].copy()
    ep['fail'] = ep.outcome.isin(FAIL).astype(int)
    td = td[td.run_id.isin(ep.run_id)]
    ap = ap[ap.run_id.isin(ep.run_id)]
    return ep, td, ap, n_err


def rl_actions(ep):
    """Per R1 episode: steered apexes with an action, mean |a| per component, shield steps."""
    rows = []
    for _, e in ep[ep.controller == 'R1'].iterrows():
        try:
            a = pd.read_csv(e.apex_csv)
        except Exception:  # noqa: BLE001
            continue
        a = a[a.rl_a_along.notna()]
        a = a[a['mode'].isin(['track', 'retry', 'goal'])]
        for _, r in a.iterrows():
            rows.append({'run_id': e.run_id, 'level': e.level, 'course': e.course, 'mode': r['mode'],
                         'a_along': r.rl_a_along, 'a_across': r.rl_a_across, 'a_apex': r.rl_a_apex,
                         'shield': int(r.rl_shield)})
    return pd.DataFrame(rows)


def land_errs(td):
    m = td[(td.steered == 1) & td['mode'].isin(['track', 'retry'])]
    return m


def cell_metrics(ep, td, ap, acts):
    out = []
    le = land_errs(td)
    for lv in LEVELS:
        for c in CTLS:
            e = ep[(ep.level == lv) & (ep.controller == c)]
            if not len(e):
                continue
            ids = set(e.run_id)
            l_ = le[le.run_id.isin(ids)].err.dropna()
            t_ = td[td.run_id.isin(ids) & (td.hop >= 2)]
            a_ = ap[ap.run_id.isin(ids)]
            k, n = int(e.fail.sum()), len(e)
            lo, hi = wilson(k, n)
            r = {'level': lv, 'controller': c, 'n': n, 'fail': k / n, 'fail_lo': lo, 'fail_hi': hi,
                 'tumble': int((e.outcome == 'tumble').sum()), 'gap': int((e.outcome == 'gap').sum()),
                 'hold': int((e.outcome == 'hold').sum()), 'stall': int((e.outcome == 'stall').sum()),
                 'timeout': int((e.outcome == 'timeout').sum()),
                 'land_p50': float(np.percentile(l_, 50)) if len(l_) else math.nan,
                 'land_p95': float(np.percentile(l_, 95)) if len(l_) else math.nan,
                 'n_land': len(l_),
                 'tilt_p95': float(np.percentile(t_.tilt, 95)) if len(t_) else math.nan,
                 'omega_p95': float(np.percentile(t_.omega, 95)) if len(t_) else math.nan,
                 'apex_rms': float(np.sqrt(np.mean(a_.err ** 2))) if len(a_) else math.nan,
                 'drift': float(e[e.course == 'in_place'].drift_rms.mean()),
                 'retries': float(e.retries.mean()),
                 'est_pos': float(e.est_pos_rms.mean()), 'est_vel': float(e.est_vel_rms.mean()),
                 'hops_goal': float(e[e.outcome == 'goal'].steered_hops.mean()),
                 'shielded': math.nan}
            if c == 'R1' and len(acts):
                s = acts[acts.level == lv]
                r['shielded'] = float((s.shield > 0).mean()) if len(s) else math.nan
            out.append(r)
    return pd.DataFrame(out)


def paired(ep, td, lv, a, b, n_boot=2000, seed=0):
    """b against a at level lv over (course, seed) pairs both ran: failure b - a and landing p95
    b / a, paired bootstrap."""
    ea = ep[(ep.level == lv) & (ep.controller == a)].set_index(['course', 'seed'])
    eb = ep[(ep.level == lv) & (ep.controller == b)].set_index(['course', 'seed'])
    keys = sorted(set(ea.index) & set(eb.index))
    if not keys:
        return None
    le = land_errs(td)
    errs = le.groupby('run_id').err.apply(lambda s: s.dropna().values).to_dict()
    fa = np.array([ea.loc[k].fail for k in keys], dtype=float)
    fb = np.array([eb.loc[k].fail for k in keys], dtype=float)
    la = [errs.get(ea.loc[k].run_id, np.zeros(0)) for k in keys]
    lb = [errs.get(eb.loc[k].run_id, np.zeros(0)) for k in keys]

    def p95(lst, idx):
        v = np.concatenate([lst[i] for i in idx]) if len(idx) else np.zeros(0)
        return float(np.percentile(v, 95)) if len(v) else math.nan
    rng = np.random.default_rng(seed)
    n = len(keys)
    d, r = [], []
    for _ in range(n_boot):
        i = rng.integers(0, n, n)
        d.append(fb[i].mean() - fa[i].mean())
        pa, pb = p95(la, i), p95(lb, i)
        r.append(pb / pa if pa and math.isfinite(pa) and math.isfinite(pb) else math.nan)
    allidx = np.arange(n)
    pa, pb = p95(la, allidx), p95(lb, allidx)
    r = np.array(r)
    r = r[np.isfinite(r)]
    return {'level': lv, 'a': a, 'b': b, 'pairs': n, 'fail_a': fa.mean(), 'fail_b': fb.mean(),
            'diff': fb.mean() - fa.mean(), 'diff_lo': float(np.percentile(d, 2.5)),
            'diff_hi': float(np.percentile(d, 97.5)), 'p95_a': pa, 'p95_b': pb,
            'ratio': pb / pa if pa else math.nan,
            'ratio_lo': float(np.percentile(r, 2.5)) if len(r) else math.nan,
            'ratio_hi': float(np.percentile(r, 97.5)) if len(r) else math.nan}


def hopsim_cells(hdir, courses):
    """Experiment 1's hopsim numbers on the courses Gazebo flew."""
    e = pd.read_csv(os.path.join(hdir, 'episodes.csv'))
    t = pd.read_csv(os.path.join(hdir, 'touchdowns.csv'))
    e = e[e.course.isin(courses) & e.level.isin(LEVELS)]
    e['fail'] = e.outcome.isin(('tumble', 'gap', 'hold')).astype(int)
    t = t[t.course.isin(courses) & t.level.isin(LEVELS)]
    out = []
    for (lv, c, co), g in e.groupby(['level', 'controller', 'course']):
        tt = t[(t.level == lv) & (t.controller == c) & (t.course == co)]
        l_ = tt[tt['mode'].isin(['track', 'retry'])].land_err.dropna()
        out.append({'level': lv, 'controller': c, 'course': co, 'n': len(g), 'fail': g.fail.mean(),
                    'land_p50': float(np.median(l_)) if len(l_) else math.nan})
    return pd.DataFrame(out)


def gazebo_course_cells(ep, td):
    le = land_errs(td)
    out = []
    for (lv, c, co), g in ep.groupby(['level', 'controller', 'course']):
        l_ = le[le.run_id.isin(set(g.run_id))].err.dropna()
        out.append({'level': lv, 'controller': c, 'course': co, 'n': len(g), 'fail': g.fail.mean(),
                    'k': int(g.fail.sum()), 'land_p50': float(np.median(l_)) if len(l_) else math.nan,
                    'outcomes': ', '.join(f'{v} {o}' for o, v in g.outcome.value_counts().items())})
    return pd.DataFrame(out)


# ---------------------------------------------------------------------------------------------

def style(ax):
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    for s in ('left', 'bottom'):
        ax.spines[s].set_color(INK2)
    ax.tick_params(colors=INK2, labelsize=9)
    ax.grid(axis='y', color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)


def fig_degradation(cells, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, 2, figsize=(10, 4), dpi=150)
    x = np.arange(len(LEVELS))
    for ax, (col, title, unit) in zip(axes, [('fail', 'Failure rate (tumble, gap, hold, stall)', ''),
                                             ('land_p95', 'Landing error, 95th percentile', ' [m]')]):
        style(ax)
        ends = []
        for c in CTLS:
            s = cells[cells.controller == c].set_index('level').reindex(LEVELS)
            y = s[col].values.astype(float)
            ax.plot(x, y, color=COLORS[c], linewidth=2, marker=MARKERS[c], markersize=7,
                    markeredgecolor='white', markeredgewidth=1.5, label=c, zorder=3)
            if col == 'fail':
                lo, hi = s.fail_lo.values.astype(float), s.fail_hi.values.astype(float)
                ax.vlines(x + (CTLS.index(c) - 1.5) * 0.04, lo, hi, color=COLORS[c], linewidth=1, alpha=0.6)
            fin = np.where(np.isfinite(y))[0]
            if len(fin):
                ends.append([y[fin[-1]], c, x[fin[-1]]])
        # direct labels at the line ends, nudged apart
        ends.sort()
        span = (ax.get_ylim()[1] - ax.get_ylim()[0]) or 1.0
        for i in range(1, len(ends)):
            if ends[i][0] - ends[i - 1][0] < 0.06 * span:
                ends[i][0] = ends[i - 1][0] + 0.06 * span
        for yv, c, xv in ends:
            ax.text(xv + 0.08, yv, c, color=INK, fontsize=9, va='center')
        ax.set_xticks(x, ['N0 (truth)', 'N1 (FAST-LIO-like)', 'N2 (2× N1)'])
        ax.set_xlim(-0.2, len(LEVELS) - 0.6)
        ax.set_title(title + unit, fontsize=10, color=INK, loc='left')
        if col == 'fail':
            ax.set_ylim(0, 1.0)
    axes[0].legend(frameon=False, fontsize=9, loc='upper left', ncol=4)
    fig.suptitle('Gazebo: controllers against odometry noise (5 courses pooled; bars: 95% Wilson CI)',
                 fontsize=10, color=INK, x=0.01, ha='left')
    fig.tight_layout()
    fig.savefig(path, facecolor='white')
    plt.close(fig)


def fig_sim2sim(gz, hs, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    m = gz.merge(hs, on=['level', 'controller', 'course'], suffixes=('_gz', '_hs'))
    fig, axes = plt.subplots(1, 2, figsize=(10, 4.4), dpi=150)
    for ax, (col, title, lim) in zip(axes, [('fail', 'Failure rate per course and level', 1.0),
                                           ('land_p50', 'Median landing error [m]', None)]):
        style(ax)
        ax.grid(axis='x', color=GRID, linewidth=0.8)
        for c in CTLS:
            s = m[m.controller == c]
            ax.scatter(s[f'{col}_hs'], s[f'{col}_gz'], color=COLORS[c], marker=MARKERS[c], s=40,
                       edgecolor='white', linewidth=1.2, label=c, zorder=3)
        top = lim or float(np.nanmax(m[[f'{col}_hs', f'{col}_gz']].values)) * 1.05
        ax.plot([0, top], [0, top], color=INK2, linewidth=1, linestyle='--', zorder=1)
        ax.text(top * 0.98, top * 0.9, 'Gazebo = hopsim', color=INK2, fontsize=8, ha='right')
        ax.set_xlim(-0.02 * top, top)
        ax.set_ylim(-0.02 * top, top)
        ax.set_xlabel('hopsim (experiment 1)', fontsize=9, color=INK2)
        ax.set_ylabel('Gazebo', fontsize=9, color=INK2)
        ax.set_title(title, fontsize=10, color=INK, loc='left')
    axes[0].legend(frameon=False, fontsize=9, loc='upper left')
    fig.suptitle('Sim-to-sim: each point is one (course, level, controller) cell', fontsize=10,
                 color=INK, x=0.01, ha='left')
    fig.tight_layout()
    fig.savefig(path, facecolor='white')
    plt.close(fig)


# ---------------------------------------------------------------------------------------------

def main():
    ap_ = argparse.ArgumentParser()
    ap_.add_argument('dir')
    ap_.add_argument('--hopsim', default='experiment_results/experiment_1/data')
    args = ap_.parse_args()
    ep, td, ap, n_err = load(args.dir)
    acts = rl_actions(ep)
    cells = cell_metrics(ep, td, ap, acts)
    gzc = gazebo_course_cells(ep, td)
    hsc = hopsim_cells(args.hopsim, sorted(ep.course.unique()))
    pairs = [p for lv in LEVELS for a in ('C2', 'C1') for p in [paired(ep, td, lv, a, 'R1')] if p]
    os.makedirs(os.path.join(args.dir, 'figures'), exist_ok=True)
    fig_degradation(cells, os.path.join(args.dir, 'figures', 'degradation_gazebo.png'))
    fig_sim2sim(gzc, hsc, os.path.join(args.dir, 'figures', 'sim_to_sim.png'))

    L = []
    L.append(f'Episodes: {len(ep)} scored, {n_err} runner errors left out.\n')
    L.append('### Pooled over courses, by noise level\n')
    L.append('| Level | Ctl | n | Failure [95% CI] | tumble / gap / hold / stall / timeout | Landing p50 / p95 [m] '
             '(n) | TD tilt p95 [deg] | TD rate p95 [deg/s] | Apex RMS [m] | In-place drift [m] | '
             'Retries/ep | Hops to goal | Est. pos / vel RMS | Shielded |')
    L.append('|' + '---|' * 14)
    for _, r in cells.iterrows():
        L.append(f"| {r.level} | {r.controller} | {r.n} | {r.fail:.2f} [{r.fail_lo:.2f}, {r.fail_hi:.2f}] | "
                 f"{r.tumble} / {r.gap} / {r.hold} / {r.stall} / {r.timeout} | {fmt(r.land_p50)} / "
                 f"{fmt(r.land_p95)} ({r.n_land}) | {fmt(r.tilt_p95, 1)} | {fmt(r.omega_p95, 0)} | "
                 f"{fmt(r.apex_rms)} | {fmt(r.drift)} | {fmt(r.retries, 2)} | {fmt(r.hops_goal, 1)} | "
                 f"{fmt(r.est_pos)} m / {fmt(r.est_vel, 2)} m/s | {fmt(r.shielded, 2)} |")
    L.append('\n### Failures by course (failed / run)\n')
    L.append('| Level | Ctl | ' + ' | '.join(COURSES) + ' |')
    L.append('|' + '---|' * (2 + len(COURSES)))
    for lv in LEVELS:
        for c in CTLS:
            row = [f"{int(g.k.iloc[0])}/{int(g.n.iloc[0])}" if len(g := gzc[(gzc.level == lv) & (gzc.controller == c)
                                                                            & (gzc.course == co)]) else '–'
                   for co in COURSES]
            L.append(f'| {lv} | {c} | ' + ' | '.join(row) + ' |')
    L.append('\n### Median landing error by course [m]\n')
    L.append('| Level | Ctl | ' + ' | '.join(COURSES[1:]) + ' |')
    L.append('|' + '---|' * (1 + len(COURSES)))
    for lv in LEVELS:
        for c in CTLS:
            row = [fmt(g.land_p50.iloc[0]) if len(g := gzc[(gzc.level == lv) & (gzc.controller == c)
                                                          & (gzc.course == co)]) else '–' for co in COURSES[1:]]
            L.append(f'| {lv} | {c} | ' + ' | '.join(row) + ' |')
    L.append('\n### Outcomes by course\n')
    L.append('| Level | Ctl | Course | Outcomes |')
    L.append('|---|---|---|---|')
    for _, r in gzc.sort_values(['level', 'course', 'controller']).iterrows():
        L.append(f'| {r.level} | {r.controller} | {r.course} | {r.outcomes} |')
    L.append('\n### R1 against the classical controllers (paired bootstrap over (course, seed), 2000 resamples)\n')
    L.append('| Level | A | B | Pairs | Failure A / B | B − A [95% CI] | Landing p95 A / B [m] | B / A [95% CI] |')
    L.append('|---|---|---|---|---|---|---|---|')
    for p in pairs:
        L.append(f"| {p['level']} | {p['a']} | {p['b']} | {p['pairs']} | {p['fail_a']:.2f} / {p['fail_b']:.2f} | "
                 f"{p['diff']:+.2f} [{p['diff_lo']:+.2f}, {p['diff_hi']:+.2f}] | {fmt(p['p95_a'])} / "
                 f"{fmt(p['p95_b'])} | {fmt(p['ratio'], 2)} [{fmt(p['ratio_lo'], 2)}, {fmt(p['ratio_hi'], 2)}] |")
    if len(acts):
        L.append('\n### R1\'s residual on steered hops (mean action in [−1, 1]; scale ±6°, ±6°, ±0.25 m)\n')
        L.append('| Level | Steered apexes | a_along | a_across | a_apex | Shielded | Dropped |')
        L.append('|---|---|---|---|---|---|---|')
        for lv in LEVELS:
            s = acts[acts.level == lv]
            if len(s):
                L.append(f'| {lv} | {len(s)} | {s.a_along.mean():+.2f} | {s.a_across.mean():+.2f} | '
                         f'{s.a_apex.mean():+.2f} | {(s.shield > 0).mean():.2f} | {(s.shield == 4).mean():.2f} |')
    L.append('\n### Sim-to-sim: Gazebo against hopsim (experiment 1), same course, level and controller\n')
    L.append('| Level | Ctl | Course | Failure Gazebo (n) | Failure hopsim (n) | Landing p50 Gazebo / hopsim [m] |')
    L.append('|---|---|---|---|---|---|')
    m = gzc.merge(hsc, on=['level', 'controller', 'course'], suffixes=('_gz', '_hs'))
    for _, r in m.sort_values(['level', 'course', 'controller']).iterrows():
        L.append(f'| {r.level} | {r.controller} | {r.course} | {r.fail_gz:.2f} ({r.n_gz}) | {r.fail_hs:.2f} ({r.n_hs}) | '
                 f'{fmt(r.land_p50_gz)} / {fmt(r.land_p50_hs)} |')
    if len(m):
        L.append(f'\nAcross the {len(m)} cells: failure rate correlation {m.fail_gz.corr(m.fail_hs):.2f}, mean '
                 f'Gazebo − hopsim {np.mean(m.fail_gz - m.fail_hs):+.2f}.')
    with open(os.path.join(args.dir, 'tables.md'), 'w') as f:
        f.write('\n'.join(L) + '\n')
    summ = {'n_episodes': len(ep), 'n_errors': n_err, 'cells': cells.to_dict(orient='records'),
            'paired': pairs, 'sim_to_sim': m.to_dict(orient='records')}
    with open(os.path.join(args.dir, 'summary.json'), 'w') as f:
        json.dump(summ, f, indent=1, default=lambda o: None if isinstance(o, float) and not math.isfinite(o) else o)
    print('\n'.join(L))


if __name__ == '__main__':
    main()
