#!/usr/bin/env python3
import re
import warnings
from pathlib import Path

import numpy as np
from cycler import cycler
from matplotlib.pyplot import close, rcParams, subplots
from pandas import Categorical, DataFrame, concat, isna, read_csv
from scipy.stats import sem
from scipy.stats import t as student_t


__author__ = 'Jacob Taylor Cassady'
__email__ = 'jcassad1@jh.edu'

RESULTS_DIR = Path('test_results')
TABLE_DIR = Path('tables')
OUT_DIR = Path('figures')
ALGOS = ['EKF', 'DR', 'PF']
REF_NOISE = 0.0  # noise scale used for the headline accuracy figure and kidnap profile
KIDNAP_JUMP = 1.0  # [m] ground truth (or shared error) jump that marks the kidnap

# Recovery criterion
RECOVER_POS_THRESH = 0.3  # [m]
RECOVER_YAW_THRESH = 0.2  # [rad]
HOLD_TIME = 2.0  # [s] window over which the criterion must hold
RECOVERY_HORIZON = 25.0  # [s] window after the kidnap each run is judged over

# Kidnap-aligned error profiles
PROFILE_TAU = np.arange(-5.0, 40.0 + 1e-9, 0.1)  # [s] time since kidnap
MIN_PROFILE_RUNS = 5

METRIC_NAMES = {
    'pos_rmse': 'Position RMSE (m)',
    'yaw_rmse': 'Yaw RMSE (rad)',
    'runtime_ms': 'Average Runtime (ms)',
}

# JHU brand palette (verify hex values against brand.jhu.edu)
JHU = {
    'heritage_blue': '#002D72',
    'spirit_blue': '#68ACE5',
    'orange': '#FF9E1B',
    'green': '#009B77',
    'red': '#CF4520',
    'purple': '#A15A95',
    'gold': '#F1C400',
}
COLORS = list(JHU.values())
rcParams.update(
    {
        'axes.prop_cycle': cycler(color=COLORS),
        'axes.grid': True,
        'grid.linestyle': ':',
        'grid.alpha': 0.6,
        'axes.spines.top': False,
        'axes.spines.right': False,
        'errorbar.capsize': 4,
        'savefig.dpi': 300,
        'savefig.bbox': 'tight',
    }
)

PATH_RE = re.compile(r'particles_(\d+)/noise_([\d.]+)/(baseline|kidnapped)/run_(\d+)/')
PALETTE = {}  # label -> color, filled in main() so every figure and table uses the same order


def set_palette(particles):
    labels = ALGOS + [f'PF-{p}' for p in particles]
    PALETTE.clear()
    PALETTE.update({lbl: COLORS[i % len(COLORS)] for i, lbl in enumerate(labels)})


def label_of(algo, particles):
    return f'PF-{particles}' if algo == 'PF' else algo


# per-sample metrics
def derive_metrics(df):
    for a in ALGOS:
        dx = (df[f'{a}_X'] - df['GT_X']).to_numpy()
        dy = (df[f'{a}_Y'] - df['GT_Y']).to_numpy()
        dyaw = (df[f'{a}_Yaw'] - df['GT_Yaw']).to_numpy()
        df[f'{a}_Pos_Err'] = np.hypot(dx, dy)
        df[f'{a}_Yaw_Err'] = np.abs(np.arctan2(np.sin(dyaw), np.cos(dyaw)))
    return df


# per-run metrics
def kidnap_time(df):
    gt_step = np.hypot(df['GT_X'].diff(), df['GT_Y'].diff())
    err_step = concat([df[f'{a}_Pos_Err'].diff() for a in ALGOS], axis=1).min(axis=1)
    for step in (gt_step, err_step):
        if step.notna().any():
            i = step.idxmax()
            if step[i] > KIDNAP_JUMP:
                return df.at[i, 'Time(s)']
    return np.nan


def held(mask, n):
    return mask.astype(float).rolling(n, min_periods=n).min().to_numpy() == 1


def first_start(tt, ok, n):
    return tt[int(np.argmax(ok)) - n + 1] if ok.any() else np.nan


def rmse(x):
    return np.sqrt(np.nanmean(x**2))


def recovery_metrics(df, a, times, t0):
    """Recovery outcome of one run. A run that doesn't recover within RECOVERY_HORIZON counts
    as failed (recovered = 0), including one that ended before the window was over."""
    out = dict(recovery_s=np.nan, recovered=np.nan, post_pos_rmse=np.nan)
    if np.isnan(t0):
        return out
    after = times >= t0
    tt, d = times[after], df.loc[after]
    if len(tt) < 2:
        return out
    n = max(1, int(round(HOLD_TIME / np.median(np.diff(tt)))))

    ok = held(
        (d[f'{a}_Pos_Err'] < RECOVER_POS_THRESH) & (d[f'{a}_Yaw_Err'] < RECOVER_YAW_THRESH), n
    )
    rec = first_start(tt, ok, n) - t0
    if rec <= RECOVERY_HORIZON:
        out.update(recovery_s=rec, recovered=1.0)
        out['post_pos_rmse'] = rmse(d[f'{a}_Pos_Err'].to_numpy()[tt >= t0 + rec])
    else:
        out['recovered'] = 0.0
    return out


def summarize_rate(d, by):
    """Recovered runs (hits) out of kidnapped runs with a detected kidnap (n)."""
    s = (
        d.dropna(subset=['recovered'])
        .groupby(by, observed=True)
        .recovered.agg(hits='sum', n='count')
    )
    return s[s.n > 0].reset_index().assign(mean=lambda x: x.hits / x.n)


def ci95(x):
    """Half-width of the 95% t-interval of the mean."""
    x = x.dropna()
    return sem(x) * student_t.ppf(0.975, len(x) - 1) if len(x) > 1 else np.nan


def summarize(d, by, col):
    return d.groupby(by, observed=True)[col].agg(mean='mean', ci=ci95, n='count').reset_index()


def load(root=RESULTS_DIR):
    runs, traces = [], []
    for csv in sorted(root.glob('particles_*/noise_*/*/run_*/*.csv')):
        m = PATH_RE.search(csv.as_posix())
        if not m:
            print(f'Skipping {csv}: unrecognized path')
            continue
        try:
            df = read_csv(csv)
            if len(df) < 2:
                raise ValueError('fewer than 2 rows')
            df = derive_metrics(df)
            particles, noise, cond, seed = int(m[1]), float(m[2]), m[3], int(m[4])
            times = df['Time(s)'].to_numpy()
            kidnapped = cond == 'kidnapped'
            t0 = kidnap_time(df) if kidnapped else np.nan
            if kidnapped and np.isnan(t0):
                print(f'Warning: no kidnap detected in {csv}')

            for a in ALGOS:
                label = label_of(a, particles)
                pos, yaw = (df[f'{a}_{k}'].to_numpy() for k in ('Pos_Err', 'Yaw_Err'))
                row = dict(
                    particles=particles,
                    noise=noise,
                    condition=cond,
                    seed=seed,
                    algo=a,
                    label=label,
                    runtime_ms=df[f'{a}_Runtime'].mean() * 1e3,
                    pos_rmse=rmse(pos),
                    yaw_rmse=rmse(yaw),
                )
                if kidnapped:
                    row.update(recovery_metrics(df, a, times, t0))
                runs.append(row)

                if not np.isnan(t0):
                    rel = times - t0
                    traces.append(
                        dict(
                            label=label,
                            noise=noise,
                            **{
                                k: np.interp(PROFILE_TAU, rel, v, left=np.nan, right=np.nan)
                                for k, v in (('pos', pos), ('yaw', yaw))
                            },
                        )
                    )
        except Exception as e:
            print(f'Skipping {csv}: {e}')
    return DataFrame(runs), traces


def by_estimator(df):
    pf = df[df.algo == 'PF']
    other = (
        df[df.algo != 'PF']
        .groupby(['label', 'algo', 'noise', 'condition', 'seed'], as_index=False)
        .mean(numeric_only=True)
    )
    out = concat([other, pf], ignore_index=True)
    out['label'] = Categorical(out.label, categories=list(PALETTE), ordered=True)
    return out


# Plotting
def lines(ax, d, x, col, ylabel, stat=None, log_floor=None, ymax=None):
    s = (stat or summarize)(d, ['label', x], col)
    for label, g in s.groupby('label', observed=True):
        lo, hi = g['ci'], g['ci']
        cut = np.zeros(len(g), bool)
        if log_floor is not None:
            cut = (g['mean'] - lo).to_numpy() <= log_floor
            lo = np.where(cut, g['mean'] - log_floor, lo)
        lo = np.minimum(lo, g['mean'])  # stop the lower whisker at 0
        if ymax is not None:
            hi = np.minimum(hi, ymax - g['mean'])
        lo, hi = np.clip(lo, 0, None), np.clip(hi, 0, None)
        color = PALETTE[str(label)]
        ax.errorbar(g[x], g['mean'], yerr=[lo, hi], marker='o', label=str(label), color=color)
        if cut.any():
            ax.plot(g[x][cut], np.full(cut.sum(), log_floor), 'v', color=color, ms=5)
    ax.set_ylabel(ylabel)
    return s.assign(metric=col)


def bars(ax, d, col, ylabel):
    """Mean +/- 95% CI bars with the individual runs overlaid."""
    s = summarize(d, ['label'], col)
    names = s.label.astype(str).tolist()
    x = np.arange(len(names))
    # lower whisker stops at 0: a skewed sample can make the symmetric t-interval reach below it
    yerr = [np.minimum(s['ci'], s['mean']), s['ci']]
    ax.bar(x, s['mean'], yerr=yerr, color=[PALETTE[n] for n in names], alpha=0.85)
    rng = np.random.default_rng(0)
    for i, name in enumerate(names):
        y = d.loc[d.label == name, col].dropna().to_numpy()
        ax.scatter(
            i + rng.uniform(-0.2, 0.2, y.size),
            y,
            s=10,
            color='k',
            alpha=0.5,
            linewidths=0,
            zorder=3,
        )
    ax.set_xticks(x, names, rotation=30)
    ax.set_ylabel(ylabel)
    return s.assign(metric=col)


def plot_recovery_curves(kid_runs, noises):
    """Fraction of runs recovered within tau seconds of the kidnap (unrecovered = failure)."""
    taus = np.linspace(0, RECOVERY_HORIZON, 201)
    fig, axs = subplots(1, len(noises), figsize=(4.5 * len(noises), 4), sharey=True, squeeze=False)
    for ax, nz in zip(axs[0], noises):
        g = kid_runs[(kid_runs.noise == nz) & kid_runs.recovered.notna()]
        for label in PALETTE:
            r = g[g.label == label]
            if r.empty:
                continue
            rec = np.where(r.recovered == 1, r.recovery_s, np.inf)  # never recovered = inf
            frac = (rec[None, :] <= taus[:, None]).mean(axis=1)
            ax.step(taus, frac, where='post', color=PALETTE[label], label=f'{label} (n={len(r)})')
        ax.set(title=f'k={nz:g}', xlabel='Time since kidnap (s)', ylim=(0, 1.05))
    axs[0, 0].set_ylabel('Fraction of runs recovered')
    axs[0, 0].legend(fontsize='small')
    fig.suptitle(f'Recovery within {RECOVERY_HORIZON:g} s of kidnapping')
    save(fig, 'recovery_curves')


def plot_profiles(traces, noise):
    """Mean and 95% CI of position and yaw error vs. time since kidnap, one band per estimator."""
    groups = {}
    for tr in traces:
        if tr['noise'] == noise:
            groups.setdefault(tr['label'], []).append(tr)
    if not groups:
        return
    panels = (('pos', 'Position error (m)'), ('yaw', 'Yaw error (rad)'))
    fig, axs = subplots(len(panels), 1, figsize=(9, 6), sharex=True)
    for label in (lbl for lbl in PALETTE if lbl in groups):
        for ax, (key, _) in zip(axs, panels):
            Y = np.vstack([tr[key] for tr in groups[label]])
            n = np.sum(~np.isnan(Y), axis=0)
            with warnings.catch_warnings():
                warnings.simplefilter('ignore', RuntimeWarning)  # all-NaN / n=1 columns
                mu = np.nanmean(Y, axis=0)
                half = (
                    np.nanstd(Y, axis=0, ddof=1)
                    / np.sqrt(n)
                    * student_t.ppf(0.975, np.maximum(n - 1, 1))
                )
            mu[n < MIN_PROFILE_RUNS] = np.nan  # tail where few runs remain
            lo, hi = np.clip(mu - half, 0, None), mu + half  # errors are >= 0
            ax.plot(PROFILE_TAU, mu, color=PALETTE[label], label=label)
            ax.fill_between(PROFILE_TAU, lo, hi, color=PALETTE[label], alpha=0.2, linewidth=0)
    for ax, (_, ylabel) in zip(axs, panels):
        ax.set_ylabel(ylabel)
        ax.axvline(0, color='k', lw=0.8)
    axs[0].legend(ncol=4, fontsize='small')
    axs[-1].set_xlabel('Time since kidnap (s)')
    fig.suptitle(f'Kidnap-aligned error profiles, noise {noise:g} (mean, 95% CI band)')
    save(fig, f'kidnap_profile_noise_{noise:g}')


def save(fig, name, summaries=()):
    OUT_DIR.mkdir(exist_ok=True)
    for ext in ('png', 'pdf'):  # PDF is vector, better for LaTeX
        fig.savefig(OUT_DIR / f'{name}.{ext}')
    close(fig)
    if summaries:
        table = concat(summaries)
        table.to_csv(OUT_DIR / f'{name}_summary.csv', index=False)
        print(f'\n=== {name} (mean, 95% CI half-width, n) ===\n{table.to_string(index=False)}')


# Latex
PM = r'${}\pm{}$'


def decimals(u, digits, sig):
    """Decimal places that leave the uncertainty u with `sig` significant figures.

    Negative means rounding left of the point (870 +/- 370 at sig=2 is -1).
    Falls back to `digits` when u is missing or zero (a single run, or every run agreeing)."""
    if isna(u) or u == 0:
        return digits
    exp = int(np.floor(np.log10(abs(u))))
    d = sig - 1 - exp
    if abs(round(u, d)) >= 10.0 ** (exp + 1):  # 0.0996 -> 0.100 would show one figure too many
        d -= 1
    return d


def number(x, d):
    """x rounded to d decimal places: (14.94, 1) -> '14.9', (86.651, 0) -> '87'."""
    return f'{round(x, d) if d < 0 else x:.{max(d, 0)}f}'


def phantom(s):
    return f'\\phantom{{{s}}}' if s else ''


def aligned(rows, slots):
    live = [r for r in rows if r is not None]
    pads = []
    for i, (prefix, suffix, _) in enumerate(slots):
        nums = [r[i] for r in live if r[i] is not None]
        width = max((sum(ch.isdigit() for ch in n) for n in nums), default=0)
        point = '.' if any('.' in n for n in nums) else ''
        pads.append(prefix + '0' * width + point + suffix)

    out = []
    for r in rows:
        if r is None:
            out.append('--')
            continue
        cell = ''
        for (prefix, suffix, align), pad, n in zip(slots, pads, r):
            if n is None:
                cell += phantom(pad)
            elif align == 'r':
                cell += phantom(pad) + f'\\llap{{{prefix}{n}{suffix}}}'
            else:
                cell += f'\\rlap{{{prefix}{n}{suffix}}}' + phantom(pad)
        out.append(cell)
    return out


def latex(
    s,
    name,
    caption,
    cols='metric',
    head=None,
    digits=3,
    sig=2,
    transpose=False,
    corner=None,
    colsep=None,
    split=None,
):
    s = s.assign(label=s.label.astype(str))
    order = [lbl for lbl in PALETTE if lbl in set(s.label)]
    rate = 'hits' in s.columns
    vals = ['hits', 'n'] if rate else ['mean', 'ci']
    p = s.pivot(index='label', columns=cols, values=vals).reindex(order)
    keys = p[vals[0]].columns

    def numbers(lbl, k):
        if rate:
            h = p['hits'].at[lbl, k]
            return None if isna(h) else [f'{h:.0f}', f'{p["n"].at[lbl, k]:.0f}']
        m = p['mean'].at[lbl, k]
        if isna(m):
            return None
        c = p['ci'].at[lbl, k]
        d = decimals(c, digits, sig)
        return [number(m, d), None if isna(c) else number(c, d)]

    if rate:  # hits/n
        slots = [('', '', 'r'), ('/', '', 'l')]
        note = 'Values are runs recovered/runs.'
    else:  # mean +/- ci
        slots = [('', '', 'r'), (PM, '', 'l')]
        note = r'Values are mean $\pm$ 95\% CI.'
    key_names = [METRIC_NAMES[k] if head is None else head.format(k) for k in keys]
    if transpose:  # one row per key, one column per estimator
        row_names, col_names = key_names, list(p.index)
        columns = [aligned([numbers(lbl, k) for k in keys], slots) for lbl in p.index]
        heads = [corner or ''] + col_names
    else:  # one row per estimator, one column per key
        row_names, col_names = list(p.index), key_names
        columns = [aligned([numbers(lbl, k) for lbl in p.index], slots) for k in keys]
        heads = ['Algorithm'] + col_names

    def panel(lo, hi):
        """One tabular holding data columns lo..hi-1, each row led by its row name."""
        rows = [
            ' & '.join([r] + [col[i] for col in columns[lo:hi]]) for i, r in enumerate(row_names)
        ]
        return [
            f'    \\begin{{tabular}}{{l{"c" * (hi - lo)}}}',
            r'        \toprule',
            '        '
            + ' & '.join(f'\\textbf{{{h}}}' for h in [heads[0]] + heads[1 + lo : 1 + hi])
            + r' \\',
            r'        \midrule',
            *[f'        {row} \\\\' for row in rows],
            r'        \bottomrule',
            r'    \end{tabular}',
        ]

    step = split or len(columns)
    panels = [panel(lo, min(lo + step, len(columns))) for lo in range(0, len(columns), step)]
    out = [
        r'\begin{table}[!htbp]',
        r'    \centering',
        f'    \\caption{{{caption} {note}}}',
        f'    \\label{{tab:{name}}}',
        *([f'    \\setlength{{\\tabcolsep}}{{{colsep}pt}}'] if colsep is not None else []),
        *[line for i, p in enumerate(panels) for line in ([r'    \par\medskip'] if i else []) + p],
        r'\end{table}',
    ]
    TABLE_DIR.mkdir(exist_ok=True)
    (TABLE_DIR / f'{name}.tex').write_text('\n'.join(out) + '\n')


def main():
    raw, traces = load()
    if raw.empty:
        raise SystemExit(f'No results found under {RESULTS_DIR}/')
    set_palette(sorted(raw.particles.unique()))
    noises = sorted(raw.noise.unique())
    est = by_estimator(raw)
    base = est[est.condition == 'baseline']
    kid = est[est.condition == 'kidnapped']
    noise_x = 'Odometry noise scale'
    noise_col = 'k={:g}'

    # Accuracy at the reference noise level
    fig, axs = subplots(1, 2, figsize=(11, 4))
    ref = base[base.noise == REF_NOISE]
    s = [
        bars(axs[0], ref, 'pos_rmse', 'Position RMSE (m)'),
        bars(axs[1], ref, 'yaw_rmse', 'Yaw RMSE (rad)'),
    ]
    fig.suptitle(f'Accuracy, baseline, noise scale {REF_NOISE:g} (95% CI, dots = runs)')
    save(fig, 'accuracy', s)
    latex(
        concat(s),
        'accuracy',
        f'Baseline localization accuracy at odometry noise scale {REF_NOISE:g}.',
    )

    # Noise sensitivity
    fig, axs = subplots(1, 2, figsize=(11, 4), sharex=True)
    s = []
    for ax, col, ylabel in (
        (axs[0], 'pos_rmse', 'Position RMSE (m)'),
        (axs[1], 'yaw_rmse', 'Yaw RMSE (rad)'),
    ):
        floor = 0.5 * base.groupby(['label', 'noise'], observed=True)[col].mean().min()
        s.append(lines(ax, base, 'noise', col, ylabel, log_floor=floor))
    for ax in axs:
        ax.set(xlabel=noise_x, yscale='log')
    axs[1].legend(loc='center left', bbox_to_anchor=(1.02, 0.5))
    fig.suptitle('Accuracy vs. odometry noise, baseline (mean, 95% CI; ▼ = CI extends below axis)')
    save(fig, 'noise', s)
    for summary, name, quantity in [
        (s[0], 'noise_pos', 'position RMSE (m)'),
        (s[1], 'noise_yaw', 'yaw RMSE (rad)'),
    ]:
        latex(
            summary,
            name,
            f'Baseline {quantity} vs. odometry noise scale $k$.',
            cols='noise',
            head='{:g}',
            transpose=True,
            corner='$k$',
            colsep=4,
            split=4,  # EKF, DR, PF-100, PF-500 on top; the larger PFs stacked below
        )

    # PF runtime vs. particle count (baseline, pooled over noise levels). EKF and DR don't
    # depend on the particle count, so they're left off; the runtime table still has them.
    rt = raw[(raw.condition == 'baseline') & (raw.algo == 'PF')]
    rt = rt.assign(label=Categorical(rt.algo, categories=list(PALETTE), ordered=True))
    particles = sorted(raw.particles.unique())
    fig, ax = subplots(figsize=(6, 4))
    s = [lines(ax, rt, 'particles', 'runtime_ms', 'Mean update time (ms)')]
    ax.set(xscale='log', yscale='log', xlabel='PF particle count')
    ax.set_xticks(particles, [str(p) for p in particles])
    ax.minorticks_off()
    ax.set_title('PF runtime per update (95% CI)')
    save(fig, 'runtime', s)
    latex(
        summarize(base, ['label'], 'runtime_ms').assign(metric='runtime_ms'),
        'runtime',
        'Average runtime per update step across algorithms, baseline runs pooled over all '
        'noise levels.',
    )

    # Kidnap recovery summary
    crit_txt = (
        f'error < {RECOVER_POS_THRESH} m and < {RECOVER_YAW_THRESH} rad held for '
        f'{HOLD_TIME:g} s, within {RECOVERY_HORIZON:g} s'
    )
    crit_tex = (
        f'position error $<$ {RECOVER_POS_THRESH} m and yaw error $<$ {RECOVER_YAW_THRESH} rad '
        f'held for {HOLD_TIME:g} s'
    )
    kid_runs = raw[raw.condition == 'kidnapped']
    kid_runs = kid_runs.assign(
        label=Categorical(kid_runs.label, categories=list(PALETTE), ordered=True)
    )
    fig, axs = subplots(1, 3, figsize=(16, 4), sharex=True)
    s = [
        lines(axs[0], kid_runs, 'noise', 'recovered', 'Recovery rate', ymax=1.0),
        lines(axs[1], kid, 'noise', 'recovery_s', 'Time to recover (s), recovered runs'),
        lines(axs[2], kid, 'noise', 'post_pos_rmse', 'Post-recovery position RMSE (m)'),
    ]
    axs[0].set_ylim(0, 1.05)
    for ax in axs:
        ax.set_xlabel(noise_x)
    axs[0].legend()
    fig.suptitle(f'Kidnapping recovery ({crit_txt}; 95% CI)')
    save(fig, 'recovery', s)
    latex(
        summarize_rate(kid_runs, ['label', 'noise']),
        'recovery_rate',
        f'Kidnapped runs recovered within {RECOVERY_HORIZON:g} s ({crit_tex}). '
        'A run that ended before recovering counts as not recovered.',
        cols='noise',
        head=noise_col,
    )
    latex(
        s[1],
        'recovery_time',
        f'Time to recover (s) from kidnapping, recovered runs only ({crit_tex}).',
        cols='noise',
        head=noise_col,
        digits=1,
    )
    rmse_mm = s[2].assign(mean=s[2]['mean'] * 1e3, ci=s[2]['ci'] * 1e3)
    latex(
        rmse_mm,
        'recovery_rmse',
        'Position RMSE (mm) from the moment of recovery to the end of the run.',
        cols='noise',
        head=noise_col,
        digits=0,
    )

    # Recovery over time (unrecovered runs count as failures, so no survivorship bias)
    plot_recovery_curves(kid_runs, noises)

    # Kidnap-aligned error profile at the reference noise level
    plot_profiles(traces, REF_NOISE)


if __name__ == '__main__':
    main()
