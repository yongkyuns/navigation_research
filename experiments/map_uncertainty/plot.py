"""Plot retained-scenario map-prior tradeoffs from executed evidence.

Markers show the arithmetic mean of per-run horizontal position RMSE; whiskers
show the minimum and maximum per-run RMSE, not confidence intervals. Availability
is the fraction of all retained scenario epochs with LATCHED publication.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import numpy as np


CASES = (
    ('map_offset', 'Displaced map', 'Map shifted north by 6 m; GNSS remains unbiased'),
    ('parallel_bias', 'Persistent GNSS bias', 'Position and velocity bias on parallel roads'),
    ('turn_outage', 'Turn with GNSS outage', 'Same curve support and latch policy at every setting'),
)
COLORS = ('#2474B5', '#18857E', '#CC7828')
INK, MUTED, GRID, RAW = '#20323E', '#52616B', '#E3E8EB', '#687780'


def plot(evidence, output):
    summary = json.loads((evidence / 'summary.json').read_text())
    rows = json.loads((evidence / 'per-case-metrics.json').read_text())
    sigmas = list(summary['map_sigma_m'])
    if sigmas != [3., 6., 12.]:
        raise ValueError('This comparison figure expects the declared 3, 6, 12 m prior settings')
    grouped = {(name, sigma): [r for r in rows if r['family'] == 'regression'
                               and r['case_id'] == name and r['map_sigma_m'] == sigma]
               for name, _, _ in CASES for sigma in sigmas}
    counts = {len(group) for group in grouped.values()}
    if len(counts) != 1 or not next(iter(counts)):
        raise ValueError('Each retained scenario/prior needs the same nonzero number of runs')
    count = next(iter(counts))
    expected_seeds = set(summary['regression_seeds'])
    for group in grouped.values():
        if len({r['seed'] for r in group}) != count or {r['seed'] for r in group} != expected_seeds:
            raise ValueError('Retained scenario/prior seed sets differ')

    plt.rcParams.update({
        'font.family': 'DejaVu Sans', 'font.size': 10.5,
        'text.color': INK, 'axes.labelcolor': MUTED, 'xtick.color': MUTED, 'ytick.color': MUTED,
        'axes.edgecolor': '#BBC5CB', 'axes.linewidth': .8,
        'axes.spines.top': False, 'axes.spines.right': False,
        'axes.titleweight': 'semibold', 'axes.titlelocation': 'left',
        'savefig.facecolor': 'white', 'figure.facecolor': 'white',
    })
    fig, axes = plt.subplots(2, 2, figsize=(13.5, 9.2))
    fig.subplots_adjust(left=.075, right=.965, top=.79, bottom=.18, wspace=.27, hspace=.62)
    fig.text(.075, .947, 'Persistent map uncertainty', fontsize=24, weight='semibold')
    fig.text(.075, .907, 'Position error and the availability of road-aided output', fontsize=15, color=MUTED)
    stage = f'Synthetic planar study  ·  {count} seeds per setting  ·  unchanged estimator and latch policy'
    if summary.get('quick'):
        stage = f'SMOKE RUN — {count} seed per setting; the full evaluation is not shown'
    fig.text(.075, .865, stage, fontsize=10.8, color=MUTED)

    x = np.array(sigmas, dtype=float)
    availability = {}
    for index, (name, title, description) in enumerate(CASES):
        ax = axes.flat[index]
        means, lows, highs, raw_means = [], [], [], []
        for sigma in sigmas:
            group = grouped[name, sigma]
            values = np.array([r['scores']['all']['rmse_m'] for r in group])
            means.append(float(values.mean()))
            lows.append(float(values.min()))
            highs.append(float(values.max()))
            raw_means.append(float(np.mean([r['scores']['all']['raw_rmse_m'] for r in group])))
            availability[name, sigma] = 100 * sum(r['scores']['all']['latched'] for r in group) / sum(
                r['scores']['all']['epochs'] for r in group)
        np.testing.assert_allclose(raw_means, raw_means[0], rtol=0, atol=1e-12,
                                   err_msg='Raw baseline changed across map priors')
        ymax = max(max(highs), raw_means[0]) * 1.25
        ax.set_ylim(0, ymax)
        padding = .14 * (x[-1]-x[0])
        ax.set_xlim(x[0]-padding, x[-1]+padding)
        ax.set_xticks(x, [f'{sigma:g}' for sigma in sigmas])
        ax.set_xlabel('Persistent map-error prior σ (m)', labelpad=7)
        ax.set_ylabel('Horizontal position RMSE (m)', labelpad=8)
        ax.grid(axis='y', color=GRID, linewidth=.8)
        ax.set_axisbelow(True)
        ax.set_title(f'{chr(65+index)}   {title}', fontsize=13.5, pad=26)
        ax.text(0, 1.04, description, transform=ax.transAxes, fontsize=9.3, color=MUTED)
        ax.axhline(raw_means[0], color=RAW, ls=(0, (5, 3)), lw=1.4, zorder=2)
        ax.plot(x, means, color='#A7B4BC', lw=1.5, zorder=3)
        for i, color in enumerate(COLORS):
            ax.errorbar(x[i], means[i], yerr=[[means[i]-lows[i]], [highs[i]-means[i]]],
                        fmt='o', ms=7.7, color=color, ecolor=color, capsize=4, elinewidth=1.4,
                        markeredgecolor='white', markeredgewidth=.8, zorder=4)
            ax.annotate(f'{means[i]:.2f}', (x[i], means[i]), xytext=(8, 5),
                        textcoords='offset points', fontsize=10, weight='semibold',
                        bbox=dict(facecolor='white', edgecolor='none', alpha=.85, pad=.6))
        ax.legend([Line2D([0], [0], color=RAW, lw=1.4, ls=(0, (5, 3)))],
                  [f'Raw filter: {raw_means[0]:.2f} m'], loc='upper left', frameon=False,
                  fontsize=9.5, handlelength=2.6, borderaxespad=.5)

    ax = axes[1, 1]
    ax.set_title('D   Aiding availability', fontsize=13.5, pad=26)
    ax.text(0, 1.04, 'Fraction of all epochs with a latched road-aided output',
            transform=ax.transAxes, fontsize=9.3, color=MUTED)
    categories = np.arange(len(CASES))
    width = .23
    for i, (sigma, color) in enumerate(zip(sigmas, COLORS)):
        heights = [availability[name, sigma] for name, _, _ in CASES]
        positions = categories + (i-1)*width
        ax.bar(positions, heights, width=width*.86, color=color, label=f'σ = {sigma:g} m', zorder=3)
        for at, height in zip(positions, heights):
            if height == 0:
                ax.plot(at, 0, marker='_', markersize=10, color=color, mew=2.4, zorder=5, clip_on=False)
            ax.text(at, height+2., f'{height:.0f}%', ha='center', va='bottom',
                    fontsize=8.8, color=INK)
    ax.set_xticks(categories, ['Displaced\nmap', 'GNSS\nbias', 'Turn /\noutage'])
    ax.tick_params(axis='x', length=0, pad=8)
    ax.set_ylim(0, 117)
    ax.set_yticks([0, 25, 50, 75, 100])
    ax.set_ylabel('Latched epochs (%)', labelpad=8)
    ax.grid(axis='y', color=GRID, linewidth=.8)
    ax.set_axisbelow(True)
    ax.legend(loc='upper right', bbox_to_anchor=(1., 1.23), ncol=3, frameon=False,
              fontsize=9.2, columnspacing=1.2, handlelength=1.2, borderaxespad=0)

    abstained = all(availability[name, 12.] == 0 for name in ('map_offset', 'parallel_bias'))
    if abstained:
        fig.text(.075, .087, 'At σ = 12 m, both straight-road cases withhold aiding for every epoch and publish the raw filter.',
                 fontsize=11, weight='semibold', color=INK)
    fig.text(.075, .046,
             'Points: mean per-run RMSE. Whiskers: minimum–maximum across seeds, not confidence intervals. '
             'All 120 epochs per run remain in error scores.\n'
             'Existing synthetic scenarios; these results do not establish field accuracy or select a production map prior.',
             fontsize=9.2, color=MUTED, linespacing=1.6)
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=180)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--evidence', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    arguments = parser.parse_args()
    plot(arguments.evidence, arguments.output)
