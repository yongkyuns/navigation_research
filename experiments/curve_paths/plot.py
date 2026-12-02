"""Plot the retained seed-100 fork and degree-2 handoff diagnostics."""
import argparse
import gzip
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Patch


def plot(evidence, output):
    case = json.loads(gzip.decompress(
        (evidence / 'cases/turn_outage_seed100.json.gz').read_bytes()))
    arms = case['arms']
    fig, (mass, status) = plt.subplots(2, 1, figsize=(9, 5.4), sharex=True,
                                     gridspec_kw={'height_ratios': [2, 1]})
    for arm, label, color in [('original', 'PR17 default', '#49627d'),
                               ('joined', 'Curve option', '#007c78')]:
        rows = [row for row in arms[arm]['epochs'] if 33 <= row['t'] <= 52]
        mass.plot([r['t'] for r in rows], [r['pruned_mass'] for r in rows],
                  label=label, color=color, linewidth=2.2,
                  marker='o' if arm == 'original' else '.', markersize=3.5)
        y = 1 if arm == 'original' else 0
        for row in rows:
            color = '#007c78' if row['status'] == 'LATCHED' else '#d89a32'
            status.broken_barh([(row['t']-.5, 1)], (y-.25, .5), facecolors=color)
    for axis in (mass, status):
        axis.axvspan(35.5, 42.5, color='#49627d', alpha=.07, zorder=-1)
        axis.axvspan(43.5, 47.5, color='#007c78', alpha=.07, zorder=-1)
        axis.spines[['top', 'right']].set_visible(False)
    mass.axhline(.05, color='#555555', linestyle='--', linewidth=1, label='Pruning gate: 0.05')
    mass.set(ylabel='Discarded branch mass', ylim=(-.005, .23))
    mass.text(39, .217, 'Fork + normal dwell', ha='center', fontsize=10)
    mass.text(45.5, .217, 'Degree-2 handoff', ha='center', fontsize=10)
    mass.legend(loc='upper left', bbox_to_anchor=(0, .88), frameon=False, fontsize=9)
    mass.grid(axis='y', alpha=.15)
    status.set(yticks=[0, 1], yticklabels=['Curve option', 'PR17 default'],
               ylim=(-.65, 1.65), xlim=(32.5, 52.5), xlabel='Time (seconds)')
    status.set_xticks(range(33, 53))
    status.tick_params(axis='x', labelsize=9)
    status.legend(handles=[Patch(color='#007c78', label='Latched'),
                           Patch(color='#d89a32', label='Ambiguous / raw fallback')],
                  loc='upper center', bbox_to_anchor=(.5, -.42), ncol=2, frameon=False)
    fig.suptitle('Turn/outage, seed 100: the extra post-turn dropout disappears',
                 fontsize=13, fontweight='bold', y=.97)
    fig.subplots_adjust(left=.16, right=.98, top=.89, bottom=.20, hspace=.15)
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=170, metadata={'Software': 'Matplotlib; retained replay evidence'})
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--evidence', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    plot(args.evidence, args.output)
