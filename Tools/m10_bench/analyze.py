#!/usr/bin/env python3
"""
Milestone 10 aggregation: held-out Monte Carlo -> tables, paired confidence intervals, plots, manifest.

  python3 Tools/m10_bench/analyze.py <raw_dir> <out_dir>

raw_dir  : output of Tools/m10_bench/run_all.sh (long CSV: scenario,category,seed,candidate,metric,value)
out_dir  : Docs/estimator_benchmark

Statistics: every comparison is PAIRED (same scenario, same seed, identical event stream). For a metric m
and candidates X, Y the per-trial difference d = m_X - m_Y is summarised by its mean and a two-sided
95 % Student-t interval  mean +/- t_{0.975, n-1} s / sqrt(n). Pooled (category) intervals average the
per-trial differences of all scenarios in the category first per seed (so seeds stay the unit of
replication), then apply the same interval. "Better" means a lower value of an error metric.
"""
import glob
import gzip
import hashlib
import json
import os
import subprocess
import sys

import matplotlib
import matplotlib.ticker

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402
from scipy import stats  # noqa: E402

MAIN = ['A_prod', 'B_m9', 'C_lkf4', 'D_eskf15', 'E_eskf16']
ABL = ['B_noGnssH', 'C_noBa', 'C_noBp', 'D_vert', 'E_vert']
COL = {'A_prod': '#4C566A', 'B_m9': '#5E81AC', 'C_lkf4': '#A3BE8C', 'D_eskf15': '#D08770', 'E_eskf16': '#B48EAD',
       'B_noGnssH': '#88C0D0', 'C_noBa': '#8FBCBB', 'C_noBp': '#EBCB8B', 'D_vert': '#BF616A', 'E_vert': '#A0789A'}
LBL = {'A_prod': 'A production UKF', 'B_m9': 'B M9 kinematic', 'C_lkf4': 'C 4-state LKF', 'D_eskf15': 'D 15-state ESKF',
       'E_eskf16': 'E 16-state ESKF'}
_EXTRA = ['#2E3440', '#81A1C1', '#6A8F4E', '#C0703F', '#7D5A79', '#5E9E9C', '#D8A657', '#9C4A52']


class _Fallback(dict):
    # Timing-set variants (e.g. C_lkf4_replay) take the base candidate's colour family, then a spare colour.
    def __missing__(self, c):
        for k in list(self.keys()):
            if c.startswith(k) and isinstance(self[k], str) and self[k].startswith('#'):
                v = _EXTRA[(len(c) + sum(map(ord, c))) % len(_EXTRA)] if c != k else self[k]
                self[c] = v
                return v
        v = _EXTRA[sum(map(ord, c)) % len(_EXTRA)]
        self[c] = v
        return v


COL = _Fallback(COL)
KEY = ['h_rmse', 'h_p99', 'h_max', 'v_max', 'habs_rmse', 'hmsl_rmse', 'v_rmse', 'v_p99', 'v_rmse_turn', 'roll_rmse_deg', 'pitch_rmse_deg',
       'yaw_rmse_deg', 'rot_rmse_deg', 'acc_rmse', 'ba_vert_rmse', 'bp_rmse', 'nees_hv', 'cov_h_2s', 'cov_v_2s',
       'availability', 'degraded_frac', 'numerical_faults', 'att_valid_frac', 'host_us_per_frame']
LOWER_BETTER = {'h_rmse', 'h_p99', 'habs_rmse', 'hmsl_rmse', 'v_rmse', 'v_p99', 'v_rmse_turn', 'roll_rmse_deg',
                'pitch_rmse_deg', 'yaw_rmse_deg', 'rot_rmse_deg', 'acc_rmse', 'ba_vert_rmse', 'bp_rmse',
                'numerical_faults', 'host_us_per_frame', 'degraded_frac'}


def load(raw, name):
    p = os.path.join(raw, f'{name}.csv')
    if not os.path.exists(p):
        return None
    d = pd.read_csv(p, names=['scenario', 'category', 'seed', 'candidate', 'metric', 'value'],
                    dtype={'scenario': 'category', 'category': 'category', 'candidate': 'category', 'metric': 'category',
                           'seed': np.int32, 'value': np.float64}, na_values=['nan', '-nan', 'inf', '-inf'])
    return d


def tci(x):
    x = np.asarray(x, float)
    x = x[np.isfinite(x)]
    n = len(x)
    if n < 2:
        return (np.nan, np.nan, np.nan, n)
    m = x.mean()
    h = stats.t.ppf(0.975, n - 1) * x.std(ddof=1) / np.sqrt(n)
    return (m, m - h, m + h, n)


def summary(d):
    g = d.groupby(['scenario', 'category', 'candidate', 'metric'], observed=True).value
    s = g.agg(n='count', mean='mean', std='std', median='median', p05=lambda v: np.nanpercentile(v, 5),
              p95=lambda v: np.nanpercentile(v, 95), max='max').reset_index()
    return s


def wide(d, metric, cands):
    x = d[d.metric == metric]
    w = x.pivot_table(index=['scenario', 'seed'], columns='candidate', values='value', observed=True)
    return w[[c for c in cands if c in w.columns]]


def paired(d, metrics, pairs):
    rows = []
    for m in metrics:
        w = wide(d, m, sorted(set(d.candidate) - {'_run'}))
        if w.empty:
            continue
        for x, y in pairs:
            if x not in w or y not in w:
                continue
            diff = (w[x] - w[y])
            for sc, dd in diff.groupby(level=0, observed=True):
                mean, lo, hi, n = tci(dd.values)
                better = float(np.mean(dd.values[np.isfinite(dd.values)] < 0)) if n else np.nan
                rows.append(dict(scope='scenario', scenario=sc, metric=m, x=x, y=y, mean_diff=mean, ci95_lo=lo,
                                 ci95_hi=hi, n=n, frac_x_lower=better,
                                 x_mean=float(np.nanmean(w.loc[sc, x])), y_mean=float(np.nanmean(w.loc[sc, y]))))
    return pd.DataFrame(rows)


def pooled(d, metrics, pairs, cats):
    rows = []
    for m in metrics:
        x0 = d[d.metric == m]
        for cat in cats:
            xc = x0[x0.category == cat] if cat != 'all' else x0
            w = xc.pivot_table(index=['scenario', 'seed'], columns='candidate', values='value', observed=True)
            for x, y in pairs:
                if x not in w or y not in w:
                    continue
                per_seed = (w[x] - w[y]).groupby(level=1).mean()
                mean, lo, hi, n = tci(per_seed.values)
                rows.append(dict(scope='pooled', category=cat, metric=m, x=x, y=y, mean_diff=mean, ci95_lo=lo,
                                 ci95_hi=hi, n_seeds=n, x_mean=float(np.nanmean(w[x])), y_mean=float(np.nanmean(w[y]))))
    return pd.DataFrame(rows)


# ------------------------------------------------------------------------------------------------ plots
def style():
    plt.rcParams.update({'figure.dpi': 110, 'savefig.dpi': 150, 'font.size': 9, 'axes.spines.top': False,
                         'axes.spines.right': False, 'axes.grid': True, 'grid.alpha': 0.25, 'legend.frameon': False})


def dotplot(ax, d, metric, cands, scen, log=False):
    w = wide(d, metric, cands)
    y = np.arange(len(scen))
    k = len(cands)
    for j, c in enumerate(cands):
        if c not in w:
            continue
        mu, lo, hi = [], [], []
        for s in scen:
            v = w.loc[s, c].values if s in w.index.get_level_values(0) else np.array([np.nan])
            v = v[np.isfinite(v)]
            if len(v) < 2:
                mu.append(np.nan); lo.append(np.nan); hi.append(np.nan)  # noqa: E702
                continue
            m, a, b, _ = tci(v)
            mu.append(m); lo.append(m - a); hi.append(b - m)  # noqa: E702
        off = (j - (k - 1) / 2) * 0.14
        ax.errorbar(mu, y + off, xerr=[lo, hi], fmt='o', ms=3, color=COL[c], label=LBL.get(c, c), lw=0.8)
    ax.set_yticks(y)
    ax.set_yticklabels(scen)
    ax.invert_yaxis()
    if log:
        ax.set_xscale('log')
        ax.xaxis.set_major_formatter(matplotlib.ticker.FormatStrFormatter('%g'))
        ax.xaxis.set_minor_formatter(matplotlib.ticker.NullFormatter())


def save(fig, out, name):
    p = os.path.join(out, 'plots', name)
    fig.tight_layout()
    fig.savefig(p)
    plt.close(fig)
    return os.path.relpath(p, out)


def plots(out, main, timing, red, bank, noise, bias, perf, arm, raw):
    os.makedirs(os.path.join(out, 'plots'), exist_ok=True)
    style()
    made = []
    scen = sorted(main.scenario.cat.categories.tolist()) if main is not None else []
    scen = [s for s in scen if s.startswith('S')]
    # 1-2 altitude / velocity by scenario
    for i, (m, t, log) in enumerate([('h_rmse', 'Relative altitude RMSE (m), mean and 95% CI', True),
                                     ('v_rmse', 'Vertical velocity RMSE (m/s), mean and 95% CI', True)]):
        fig, ax = plt.subplots(figsize=(7.5, 10))
        dotplot(ax, main, m, MAIN, scen, log)
        ax.set_title(t)
        ax.legend(loc='lower right', fontsize=7)
        made.append(save(fig, out, f'{i + 1:02d}_{m}_by_scenario.png'))
    # 3 paired differences vs A (pooled by category)
    pc = pooled(main, ['h_rmse', 'v_rmse', 'rot_rmse_deg'], [(c, 'A_prod') for c in MAIN[1:]],
                ['nominal', 'sensor', 'outage', 'timing', 'safety', 'all'])
    fig, axs = plt.subplots(1, 3, figsize=(11, 4.2), sharey=True)
    cats = ['nominal', 'sensor', 'outage', 'timing', 'safety', 'all']
    for ax, m in zip(axs, ['h_rmse', 'v_rmse', 'rot_rmse_deg']):
        for j, c in enumerate(MAIN[1:]):
            r = pc[(pc.metric == m) & (pc.x == c)].set_index('category').reindex(cats)
            yy = np.arange(len(cats)) + (j - 1.5) * 0.17
            ax.errorbar(r.mean_diff, yy, xerr=[r.mean_diff - r.ci95_lo, r.ci95_hi - r.mean_diff], fmt='o', ms=3,
                        color=COL[c], label=LBL.get(c, c), lw=0.8)
        ax.axvline(0, color='k', lw=0.6)
        ax.set_title(f'{m}: candidate - A (paired)')
        ax.set_yticks(range(len(cats)))
        ax.set_yticklabels(cats)
    axs[0].invert_yaxis()
    axs[-1].legend(fontsize=7, loc='lower right')
    made.append(save(fig, out, '03_paired_difference_vs_production.png'))
    # 4 attitude
    fig, axs = plt.subplots(1, 2, figsize=(11, 10), sharey=True)
    dotplot(axs[0], main, 'roll_rmse_deg', ['A_prod', 'D_eskf15', 'E_eskf16', 'D_vert'], scen, True)
    axs[0].set_title('Roll RMSE (deg) - A/B/C share the production Madgwick')
    dotplot(axs[1], main, 'yaw_rmse_deg', ['A_prod', 'D_eskf15', 'E_eskf16', 'D_vert'], scen, True)
    axs[1].set_title('Yaw RMSE (deg)')
    axs[1].legend(fontsize=7, loc='lower right')
    made.append(save(fig, out, '04_attitude_by_scenario.png'))
    # 5 bank sweep
    if bank is not None:
        fig, axs = plt.subplots(1, 2, figsize=(10, 4))
        banks = sorted(bank.scenario.cat.categories, key=lambda s: int(s[2:]))
        for c in MAIN:
            for ax, m in zip(axs, ['seg0_roll_rmse_deg', 'seg0_v_rmse']):
                mu, lo, hi = [], [], []
                for b in banks:
                    v = bank[(bank.scenario == b) & (bank.candidate == c) & (bank.metric == m)].value.values
                    mm, a, bb, _ = tci(v)
                    mu.append(mm); lo.append(a); hi.append(bb)  # noqa: E702
                x = [int(b[2:]) for b in banks]
                ax.plot(x, mu, '-o', ms=3, color=COL[c], label=LBL.get(c, c))
                ax.fill_between(x, lo, hi, color=COL[c], alpha=0.15)
        axs[0].set_title('Roll RMSE inside the sustained turn (deg)')
        axs[1].set_title('Vertical-velocity RMSE inside the turn (m/s)')
        for ax in axs:
            ax.set_xlabel('bank angle (deg)')
            ax.set_yscale('log')
        axs[1].legend(fontsize=7)
        made.append(save(fig, out, '05_bank_angle_sweep.png'))
    # 6 noise sensitivity
    if noise is not None:
        fig, axs = plt.subplots(1, 3, figsize=(12, 3.8))
        for ax, base in zip(axs, ['S02', 'S05', 'S10']):
            lv = ['opt', 'nom', 'pes']
            for c in MAIN:
                mu = [np.nanmean(noise[(noise.scenario == f'{base}_{l}') & (noise.candidate == c) &
                                       (noise.metric == 'v_rmse')].value) for l in lv]
                ax.plot(lv, mu, '-o', ms=3, color=COL[c], label=LBL.get(c, c))
            ax.set_title(f'{base}: v RMSE vs noise level (m/s)')
        axs[-1].legend(fontsize=7)
        made.append(save(fig, out, '06_noise_sensitivity.png'))
    # 7 accel bias sweep
    if bias is not None:
        fig, axs = plt.subplots(1, 2, figsize=(10, 4))
        lv = sorted(bias.scenario.cat.categories)
        x = [int(s[2:]) / 100 for s in lv]
        for c in MAIN + ['C_noBa']:
            for ax, m in zip(axs, ['v_rmse', 'h_rmse']):
                mu = [np.nanmean(bias[(bias.scenario == s) & (bias.candidate == c) & (bias.metric == m)].value)
                      for s in lv]
                ax.plot(x, mu, '-o', ms=3, color=COL[c], label=LBL.get(c, c))
        axs[0].set_title('v RMSE vs injected accelerometer bias')
        axs[1].set_title('relative h RMSE vs injected accelerometer bias')
        for ax in axs:
            ax.set_xlabel('bias scale b (bias = (0.5b, -0.3b, b) m/s^2, body)')
        axs[1].legend(fontsize=7)
        made.append(save(fig, out, '07_accel_bias_sweep.png'))
    # 8 GNSS outage drift (S24)
    fig, axs = plt.subplots(1, 2, figsize=(10, 4))
    s24 = main[main.scenario == 'S24']
    durs = [('out0_gnss_5s', 5), ('out1_gnss_10s', 10), ('out2_gnss_30s', 30), ('out3_gnss_60s', 60)]
    for c in MAIN + ['D_vert']:
        for ax, suf in zip(axs, ['h_end', 'v_end']):
            mu = [np.nanmean(np.abs(s24[(s24.candidate == c) & (s24.metric == f'{p}_{suf}')].value)) for p, _ in durs]
            ax.plot([d for _, d in durs], mu, '-o', ms=3, color=COL[c], label=LBL.get(c, c))
    axs[0].set_title('|altitude error| at end of GNSS outage (m)')
    axs[1].set_title('|vertical-velocity error| at end of GNSS outage (m/s)')
    for ax in axs:
        ax.set_xlabel('outage length (s)')
    axs[1].legend(fontsize=7)
    made.append(save(fig, out, '08_gnss_outage_drift.png'))
    # 9 NEES consistency
    fig, ax = plt.subplots(figsize=(8, 4))
    data = [np.log10(main[(main.candidate == c) & (main.metric == 'nees_hv') & main.category.isin(['nominal'])].value
                     .dropna().clip(lower=1e-3)) for c in MAIN]
    ax.boxplot(data, tick_labels=[LBL[c] for c in MAIN], showfliers=False)
    ax.axhline(np.log10(2), color='g', lw=0.8, label='ideal mean NEES (2 dof)')
    ax.axhline(np.log10(stats.chi2.ppf(0.975, 2 * 100 * 20) / (100 * 20)), color='g', ls=':', lw=0.8)
    ax.set_ylabel('log10 time-averaged NEES [h, vz]')
    ax.set_title('Covariance consistency, nominal scenarios (per held-out run)')
    ax.legend(fontsize=7)
    plt.setp(ax.get_xticklabels(), rotation=15)
    made.append(save(fig, out, '09_nees_consistency.png'))
    # 10 delayed-measurement policies
    if timing is not None:
        fig, axs = plt.subplots(1, 2, figsize=(11, 4.5))
        cands = [c for c in timing.candidate.cat.categories if c != '_run']
        for ax, m in zip(axs, ['v_rmse', 'h_rmse']):
            dotplot(ax, timing, m, cands, ['S02', 'S24', 'S28', 'S29', 'S30'])
            ax.set_title(f'{m} by delayed-measurement policy')
        for line in axs[0].get_lines():
            pass
        handles = []
        cc = plt.cm.tab20(np.linspace(0, 1, len(cands)))
        for ax in axs:
            for k, coll in enumerate(ax.containers):
                for art in coll.get_children():
                    art.set_color(cc[k % len(cc)])
        handles = [plt.Line2D([], [], marker='o', ls='', color=cc[k], label=c) for k, c in enumerate(cands)]
        axs[1].legend(handles=handles, fontsize=6, loc='lower right')
        made.append(save(fig, out, '10_delayed_measurement_policies.png'))
    # 11 redundant sensors
    if red is not None:
        fig, axs = plt.subplots(1, 3, figsize=(13, 4.5), sharey=True)
        rs = sorted(red.scenario.cat.categories)
        for ax, m in zip(axs, ['h_rmse', 'v_rmse', 'rot_rmse_deg']):
            dotplot(ax, red, m, MAIN, rs, True)
            ax.set_title(f'{m}, redundant sensors via production voter')
        axs[-1].legend(fontsize=7, loc='lower right')
        made.append(save(fig, out, '11_redundant_sensor_comparison.png'))
    # 12 safety replay
    fig, axs = plt.subplots(2, 2, figsize=(11, 7.5))
    for ax, (scope, kind) in zip(axs.flat, [('safety', 'missed'), ('safety', 'false'), ('all', 'missed'), ('all', 'false')]):
        saf = main[main.category == 'safety'] if scope == 'safety' else main
        w = ['descent', 'lowclear', 'closure', 'hazard']
        x = np.arange(len(w))
        for j, c in enumerate(MAIN):
            v = [np.nansum(saf[(saf.candidate == c) & (saf.metric == f'warn_{k}_{kind}')].value) for k in w]
            ax.bar(x + (j - 2) * 0.16, v, 0.16, color=COL[c], label=LBL.get(c, c))
        ax.set_xticks(x)
        ax.set_xticklabels(w)
        ax.set_title(f'{kind} warning episodes, ' + ('safety scenarios S33-S40 (800 runs)' if scope == 'safety'
                                                      else 'all scenarios S01-S40 (4000 runs)'), fontsize=9)
    axs[0, 0].legend(fontsize=7)
    made.append(save(fig, out, '12_safety_replay.png'))
    # 13-14, 16-17 traces
    def trace_plot(name, fname, cols, title, truth=None, ylab=''):
        p = os.path.join(raw, f'trace_{name}.csv')
        if not os.path.exists(p):
            return
        t = pd.read_csv(p)
        fig, ax = plt.subplots(figsize=(9, 3.6))
        for c in MAIN:
            col = f'{c}_{cols}'
            if col in t:
                y = t[col] - (t[truth] if truth else 0)
                ax.plot(t.t, y, color=COL[c], lw=0.9, label=LBL.get(c, c))
        ax.set_title(title)
        ax.set_xlabel('time (s)')
        ax.set_ylabel(ylab)
        ax.legend(fontsize=7, ncol=3)
        made.append(save(fig, out, fname))
    trace_plot('S20', '13_trace_S20_baro_step_altitude_error.png', 'h', 'S20 (+15 m barometer step at 100 s): '
               'altitude error, baro frame', 'h_true', 'm')
    trace_plot('S05', '14_trace_S05_turns_vz_error.png', 'vz', 'S05 sustained turns: vertical-velocity error', 'vz_true',
               'm/s')
    # 15 computation
    fig, axs = plt.subplots(1, 3, figsize=(13, 3.8))
    hu = [np.nanmedian(main[(main.candidate == c) & (main.metric == 'host_us_per_frame')].value) for c in MAIN]
    mg = np.nanmedian(main[(main.candidate == '_run') & (main.metric == 'madgwick_us_per_frame')].value)
    hu_tot = [h + (mg if c in ('A_prod', 'B_m9', 'C_lkf4') else 0) for h, c in zip(hu, MAIN)]
    axs[0].bar(range(5), hu_tot, color=[COL[c] for c in MAIN])
    axs[0].set_xticks(range(5))
    axs[0].set_xticklabels(['A', 'B', 'C', 'D', 'E'])
    axs[0].set_title('HOST us per 10 ms frame incl. attitude\n(x86, not embedded timing)')
    if arm:
        code = arm['code_bytes_by_estimator']
        ks = ['C_lkf4_float', 'D_eskf15_float', 'E_eskf16_float', 'frontend_replay_eskf16_float']
        axs[1].bar(range(len(ks)), [code[k] / 1024 for k in ks], color=['#A3BE8C', '#D08770', '#B48EAD', '#888'])
        axs[1].set_xticks(range(len(ks)))
        axs[1].set_xticklabels(['C', 'D', 'E', 'replay FE'])
        axs[1].set_title('Cortex-M7 code size (KiB, -O2, compiler)')
        st = arm['worst_static_stack_frames']
        ks2 = ['C_lkf4_float', 'D_eskf15_float_propagate', 'E_eskf16_float_propagate', 'E_eskf16_double_propagate',
               'frontend_replay']
        axs[2].bar(range(len(ks2)), [(st[k] or {}).get('bytes', 0) for k in ks2],
                   color=['#A3BE8C', '#D08770', '#B48EAD', '#7d5f7a', '#888'])
        axs[2].set_xticks(range(len(ks2)))
        axs[2].set_xticklabels(['C', 'D', 'E', 'E dbl', 'replay'])
        axs[2].set_title('Worst static stack frame (bytes, -fstack-usage)')
    made.append(save(fig, out, '15_computational_cost.png'))
    trace_plot('S39', '16_failure_trace_S39_synthetic_disturbance.png', 'vz',
               'S39 SYNTHETIC adversarial inertial disturbance: vertical-velocity error', 'vz_true', 'm/s')
    trace_plot('RF2', '17_failure_trace_RF2_gyro_fault_roll.png', 'roll',
               'RF2 redundant IMU#2 gyro-bias fault at 86 s: roll estimate minus truth', 'roll_true', 'rad')

    extra_plots(out, main, raw, made)
    return made


def _trace(raw, name):
    p = os.path.join(raw, f'trace_{name}.csv')
    return pd.read_csv(p) if os.path.exists(p) else None


def extra_plots(out, main, raw, made):
    """Figures 18-26: the remaining required views (truth overlays, biases, envelopes, NIS, tails, availability)."""
    t = _trace(raw, 'S09')
    if t is not None:  # 18 true vs estimated altitude and vertical velocity
        fig, axs = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
        for ax, q, ylab in zip(axs, ['h', 'vz'], ['altitude (m, baro frame)', 'vertical velocity (m/s)']):
            ax.plot(t.t, t[f'{q}_true'], color='k', lw=1.4, label='truth')
            for c in MAIN:
                if f'{c}_{q}' in t:
                    ax.plot(t.t, t[f'{c}_{q}'], color=COL[c], lw=0.8, label=LBL.get(c, c))
            ax.set_ylabel(ylab)
        axs[0].set_title('S09 landing flare, seed 5000: truth and estimates')
        axs[0].legend(fontsize=7, ncol=3)
        axs[1].set_xlabel('time (s)')
        made.append(save(fig, out, '18_truth_vs_estimate_altitude_velocity_S09.png'))
    t = _trace(raw, 'S05')
    if t is not None:  # 19 roll in sustained turns, 20 gravity-compensated vertical acceleration error
        fig, ax = plt.subplots(figsize=(9, 3.6))
        ax.plot(t.t, np.degrees(t.roll_true), color='k', lw=1.4, label='truth')
        for c in ['A_prod', 'D_eskf15']:
            ax.plot(t.t, np.degrees(t[f'{c}_roll']), color=COL[c], lw=0.8,
                    label='A/B/C (Madgwick)' if c == 'A_prod' else 'D/E (ESKF)')
        ax.set_title('S05 sustained 25/30/40 deg turns, seed 5000: true and estimated roll')
        ax.set_ylabel('roll (deg)')
        ax.set_xlabel('time (s)')
        ax.legend(fontsize=7)
        made.append(save(fig, out, '19_truth_vs_estimate_roll_turns_S05.png'))
        fig, ax = plt.subplots(figsize=(9, 3.6))
        for c in ['A_prod', 'B_m9', 'D_eskf15']:
            if f'{c}_az' in t:
                e = (t[f'{c}_az'] - t.az_true).rolling(50, min_periods=1, center=True).mean()
                ax.plot(t.t, e, color=COL[c], lw=0.9, label=LBL.get(c, c) + (' (= C input)' if c == 'B_m9' else ''))
        ax.set_title('S05: vertical acceleration error used by each estimator (0.5 s mean)')
        ax.set_ylabel('m/s^2')
        ax.set_xlabel('time (s)')
        ax.legend(fontsize=7)
        made.append(save(fig, out, '20_gravity_compensated_vertical_accel_error_S05.png'))
    t = _trace(raw, 'S24')
    if t is not None:  # 21 accel-bias convergence, 23 uncertainty envelope during GNSS outages
        fig, ax = plt.subplots(figsize=(9, 3.6))
        for c in ['B_m9', 'C_lkf4', 'D_eskf15', 'E_eskf16']:
            if f'{c}_ba' in t:
                ax.plot(t.t, t[f'{c}_ba'], color=COL[c], lw=0.9, label=LBL.get(c, c))
        ax.set_title('S24, seed 5000: estimated vertical accelerometer bias (truth not logged in the trace; '
                     'per-seed error in ba_vert_rmse)', fontsize=8)
        ax.set_ylabel('m/s^2')
        ax.set_xlabel('time (s)')
        ax.legend(fontsize=7)
        made.append(save(fig, out, '21_accel_bias_convergence_S24.png'))
        fig, axs = plt.subplots(3, 1, figsize=(9, 7.5), sharex=True)
        for ax, c in zip(axs, ['B_m9', 'C_lkf4', 'D_eskf15']):
            e = t[f'{c}_h'] - t.h_true
            sg = t[f'{c}_sh']
            ax.plot(t.t, e, color=COL[c], lw=0.8, label=LBL.get(c, c) + ' error')
            ax.fill_between(t.t, -2 * sg, 2 * sg, color=COL[c], alpha=0.18, label='+-2 sigma reported')
            ax.set_ylabel('m')
            ax.legend(fontsize=7, loc='upper left')
        axs[0].set_title('S24 GNSS outages (5/10/30/60 s), seed 5000: altitude error vs reported uncertainty')
        axs[-1].set_xlabel('time (s)')
        made.append(save(fig, out, '23_uncertainty_envelope_S24.png'))
    t = _trace(raw, 'S20')
    if t is not None:  # 22 baro-bias convergence, 24 NIS
        fig, ax = plt.subplots(figsize=(9, 3.6))
        ax.plot(t.t, t['C_lkf4_bp_true'], color='k', lw=1.4, label='true baro offset vs truth datum')
        for c in ['C_lkf4', 'E_eskf16']:
            ax.plot(t.t, t[f'{c}_bp'], color=COL[c], lw=0.9, label=LBL.get(c, c))
        ax.set_title('S20 (+15 m common-mode step), seed 5000: barometer-bias estimate')
        ax.set_ylabel('m')
        ax.set_xlabel('time (s)')
        ax.legend(fontsize=7)
        made.append(save(fig, out, '22_baro_bias_convergence_S20.png'))
        fig, ax = plt.subplots(figsize=(9, 3.6))
        for c in MAIN:
            col = f'{c}_nis_baro'
            if col in t and np.isfinite(t[col]).any():
                ax.plot(t.t, t[col].rolling(100, min_periods=1, center=True).mean(), color=COL[c], lw=0.9,
                        label=LBL.get(c, c))
        ax.axhline(1.0, color='k', lw=0.6, ls='--')
        ax.set_yscale('log')
        ax.set_title('S20, seed 5000: barometer NIS, 1 s running mean (expected 1)')
        ax.set_xlabel('time (s)')
        ax.legend(fontsize=7, ncol=3)
        made.append(save(fig, out, '24_innovation_nis_S20.png'))
    # 25 tails: P99 and max per category
    cats = ['nominal', 'sensor', 'outage', 'timing', 'safety']
    fig, axs = plt.subplots(1, 3, figsize=(13, 3.8))
    for ax, met, lab in zip(axs, ['h_p99', 'v_p99', 'v_max'], ['altitude P99 (m)', 'vertical velocity P99 (m/s)',
                                                             'vertical velocity max (m/s)']):
        x = np.arange(len(cats))
        for j, c in enumerate(MAIN):
            v = [np.nanmean(main[(main.candidate == c) & (main.metric == met) & (main.category == k)].value)
                 for k in cats]
            ax.bar(x + (j - 2) * 0.16, v, 0.16, color=COL[c], label=LBL.get(c, c))
        ax.set_xticks(x)
        ax.set_xticklabels(cats, fontsize=8)
        ax.set_title(lab, fontsize=9)
    axs[0].legend(fontsize=7)
    made.append(save(fig, out, '25_p99_and_max_error_by_category.png'))
    # 26 availability vs accuracy
    fig, ax = plt.subplots(figsize=(7, 4.5))
    for c in MAIN:
        a = main[(main.candidate == c) & (main.metric == 'availability')].groupby('scenario', observed=True).value.mean()
        v = main[(main.candidate == c) & (main.metric == 'v_rmse')].groupby('scenario', observed=True).value.mean()
        j = a.index.intersection(v.index)
        ax.scatter(a[j], v[j], s=14, color=COL[c], label=LBL.get(c, c), alpha=0.8)
    ax.set_xlabel('availability (fraction of time with a valid output)')
    ax.set_ylabel('vertical velocity RMSE (m/s)')
    ax.set_yscale('log')
    ax.set_title('Availability versus accuracy, one point per scenario (mean of 100 seeds)', fontsize=9)
    ax.legend(fontsize=7)
    made.append(save(fig, out, '26_availability_vs_accuracy.png'))



def git(*a):
    try:
        return subprocess.run(['git', *a], capture_output=True, text=True, cwd=os.path.dirname(__file__)).stdout.strip()
    except OSError:
        return ''


def main():
    raw, out = sys.argv[1], sys.argv[2]
    os.makedirs(out, exist_ok=True)
    sets = {k: load(raw, k) for k in ['main', 'timing', 'redundant', 'bank', 'noise', 'bias']}
    arm = None
    ap = os.path.join(out, 'arm_build.json')
    if os.path.exists(ap):
        arm = json.load(open(ap))
    tables = {}
    for k, d in sets.items():
        if d is None:
            continue
        s = summary(d[d.candidate != '_run'])
        s.to_csv(os.path.join(out, f'summary_{k}.csv'), index=False, float_format='%.6g')
        keyd = d[d.metric.isin(KEY + [m for m in d.metric.cat.categories if m.startswith(('warn_', 'out', 'seg'))])
                 | (d.candidate == '_run')]
        with gzip.open(os.path.join(out, f'per_seed_{k}.csv.gz'), 'wt') as fh:
            keyd.to_csv(fh, index=False, float_format='%.6g')
        tables[k] = s
    m = sets['main']
    pairs = [(c, 'A_prod') for c in MAIN[1:]] + [('C_lkf4', 'B_m9'), ('D_eskf15', 'B_m9'), ('E_eskf16', 'D_eskf15'),
                                                  ('E_eskf16', 'C_lkf4'), ('D_eskf15', 'C_lkf4'),
                                                  ('B_m9', 'B_noGnssH'), ('C_lkf4', 'C_noBa'), ('C_lkf4', 'C_noBp'),
                                                  ('D_eskf15', 'D_vert'), ('E_eskf16', 'E_vert')]
    pm = paired(m, ['h_rmse', 'hmsl_rmse', 'v_rmse', 'v_rmse_turn', 'rot_rmse_deg', 'roll_rmse_deg', 'v_p99'], pairs)
    pm.to_csv(os.path.join(out, 'paired_differences_by_scenario.csv'), index=False, float_format='%.6g')
    pp = pooled(m, ['h_rmse', 'hmsl_rmse', 'v_rmse', 'v_rmse_turn', 'rot_rmse_deg', 'roll_rmse_deg', 'v_p99', 'nees_hv'],
                pairs, ['nominal', 'sensor', 'outage', 'timing', 'safety', 'all'])
    pp.to_csv(os.path.join(out, 'paired_differences_pooled.csv'), index=False, float_format='%.6g')
    extra = {}
    for k in ['redundant', 'timing', 'bank', 'noise', 'bias']:
        d = sets[k]
        if d is None:
            continue
        cands = [c for c in d.candidate.cat.categories if c != '_run']
        base = 'A_prod'
        pr = [(c, base) for c in cands if c != base]
        extra[k] = paired(d, ['h_rmse', 'v_rmse', 'rot_rmse_deg'], pr)
        extra[k].to_csv(os.path.join(out, f'paired_differences_{k}.csv'), index=False, float_format='%.6g')
    perf = None
    pf = os.path.join(raw, 'perf.csv')
    if os.path.exists(pf):
        perf = pd.read_csv(pf)
        perf.to_csv(os.path.join(out, 'host_perf.csv'), index=False)
    made = plots(out, m, sets['timing'], sets['redundant'], sets['bank'], sets['noise'], sets['bias'], perf, arm, raw)
    # failure-case traces kept as data
    os.makedirs(os.path.join(out, 'traces'), exist_ok=True)
    for p in glob.glob(os.path.join(raw, 'trace_*.csv')):
        with open(p, 'rb') as fi, gzip.open(os.path.join(out, 'traces', os.path.basename(p) + '.gz'), 'wb') as fo:
            fo.write(fi.read())
    manifest = dict(
        git_commit=git('rev-parse', 'HEAD'), branch=git('rev-parse', '--abbrev-ref', 'HEAD'),
        seeds=dict(development='1-99', tuning='1000-1009', held_out_main='5000-5099 (100 per scenario)',
                   held_out_other_sets='5000-5049 (50 per scenario)'),
        trials={k: int(d[['scenario', 'seed']].drop_duplicates().shape[0]) for k, d in sets.items() if d is not None},
        scenarios={k: sorted(d.scenario.cat.categories.tolist()) for k, d in sets.items() if d is not None},
        candidates={k: sorted([c for c in d.candidate.cat.categories if c != '_run']) for k, d in sets.items()
                    if d is not None},
        statistics='paired per (scenario, seed); 95% two-sided Student-t intervals; pooled = per-seed mean over '
                   'the category scenarios', plots=made,
        files={os.path.basename(p): hashlib.sha256(open(p, 'rb').read()).hexdigest()[:16]
               for p in sorted(glob.glob(os.path.join(out, '*.csv')) + glob.glob(os.path.join(out, '*.gz')))},
        caveat='Synthetic simulation only. No hardware, flight or embedded-timing validation.')
    json.dump(manifest, open(os.path.join(out, 'manifest.json'), 'w'), indent=2)
    # headline JSON for the reports
    head = {}
    for _, r in pp.iterrows():
        head.setdefault(r.metric, {}).setdefault(r.category, {})[f'{r.x}-{r.y}'] = dict(
            mean=r.mean_diff, ci95=[r.ci95_lo, r.ci95_hi], n_seeds=int(r.n_seeds), x_mean=r.x_mean, y_mean=r.y_mean)
    json.dump(head, open(os.path.join(out, 'headline_pooled.json'), 'w'), indent=1, default=float)
    print('plots:', len(made))


if __name__ == '__main__':
    main()
