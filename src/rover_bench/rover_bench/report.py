"""Turns saved benchmark runs into a table, two charts and a fair comparison.

    ros2 run rover_bench report results docs/results

Every method drives the same rooms, so methods are compared room by room. The
question is not just who did better, but whether the difference could be luck.
"""

import glob
import json
import math
import os
import sys
from collections import defaultdict

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from rover_bench.drawing import draw_course, draw_trail  # noqa: E402
from rover_sim.course import make_course  # noqa: E402

INK, QUIET, GRID, AXIS = '#191919', '#666666', '#e7e7e7', '#c2c2c2'
BLUE, ORANGE = '#257de0', '#f47230'
NAMES = {
    'nav2': 'Nav2 (MPPI)',
    'custom_none': 'Custom, no extra margin',
    'custom_fixed': 'Custom, fixed margin',
    'custom_learned': 'Custom, learned margin',
}
KINDS = {'normal': 'Normal rooms', 'busy': 'Busy rooms'}


def load(folder):
    """{(kind, method): {seed: run}}"""
    runs = defaultdict(dict)
    for path in sorted(glob.glob(os.path.join(folder, '*.jsonl'))):
        with open(path) as file:
            for line in file:
                run = json.loads(line)
                method = run['controller']
                if method == 'custom':
                    method += '_' + run['margins']
                runs[run['kind'], method][run['seed']] = run
    return runs


def likely_range(hits, count, z=1.96):
    """95% interval for a true rate, given hits out of count (Wilson score)."""
    if count == 0:
        return 0.0, 1.0
    rate = hits / count
    centre = (rate + z**2 / (2 * count)) / (1 + z**2 / count)
    half = z * math.sqrt(rate * (1 - rate) / count + z**2 / (4 * count**2)) / (1 + z**2 / count)
    return max(centre - half, 0.0), min(centre + half, 1.0)


def chance_of_luck(only_first, only_second):
    """Exact McNemar test: how often chance alone gives a split this uneven.

    Only rooms where the two methods disagreed say anything about which is better.
    """
    count = only_first + only_second
    if count == 0:
        return 1.0
    few = min(only_first, only_second)
    return min(1.0, 2 * sum(math.comb(count, k) for k in range(few + 1)) / 2**count)


def summarise(runs):
    finished = [run for run in runs.values() if run['result'] == 'success']
    return {
        'count': len(runs),
        'success': len(finished),
        'collision': sum(run['result'] == 'collision' for run in runs.values()),
        'timeout': sum(run['result'] == 'timeout' for run in runs.values()),
        'time': np.mean([run['time'] for run in finished]) if finished else math.nan,
        'efficiency': np.mean([run['shortest_path'] / run['distance'] for run in finished])
        if finished else math.nan,
        'closest': np.median([run['closest'] for run in finished]) if finished else math.nan,
    }


def write_table(runs, path):
    lines = []
    for kind, title in KINDS.items():
        methods = [method for method in NAMES if (kind, method) in runs]
        if not methods:
            continue
        shared = set.intersection(*(set(runs[kind, method]) for method in methods))
        lines += [f'### {title}', '', f'{len(shared)} rooms, the same ones for every method.', '',
                  '| Method | Reached goal | Likely range | Collisions | Ran out of time | '
                  'Average time | Path efficiency | Typical closest gap |',
                  '| --- | --- | --- | --- | --- | --- | --- | --- |']
        for method in methods:
            s = summarise({seed: runs[kind, method][seed] for seed in shared})
            low, high = likely_range(s['success'], s['count'])
            lines.append(f'| {NAMES[method]} | {s["success"] / s["count"]:.1%} | '
                         f'{low:.0%} to {high:.0%} | {s["collision"]} | {s["timeout"]} | '
                         f'{s["time"]:.1f} s | {s["efficiency"]:.2f} | {s["closest"] * 100:.0f} cm |')
        lines += ['', 'Room-by-room comparison:', '',
                  '| Comparison | Only the first succeeded | Only the second succeeded | '
                  'Chance of a split this uneven by luck |', '| --- | --- | --- | --- |']
        for a, b in (('custom_learned', 'nav2'), ('custom_learned', 'custom_none'),
                     ('custom_learned', 'custom_fixed')):
            if a not in methods or b not in methods:
                continue
            won = [(runs[kind, a][seed]['result'] == 'success',
                    runs[kind, b][seed]['result'] == 'success') for seed in shared]
            first, second = won.count((True, False)), won.count((False, True))
            luck = chance_of_luck(first, second)
            lines.append(f'| {NAMES[a]} against {NAMES[b]} | {first} | {second} | '
                         f'{"under 0.1%" if luck < 0.001 else f"{luck:.1%}"} |')
        lines.append('')
    with open(path, 'w') as file:
        file.write('\n'.join(lines))
    print('\n'.join(lines))


def draw_rates(runs, path):
    kinds = [kind for kind in KINDS if any(key[0] == kind for key in runs)]
    figure, axes = plt.subplots(len(kinds), 2, figsize=(9, 0.9 + 1.9 * len(kinds)), squeeze=False)
    for row, kind in zip(axes, kinds):
        methods = [method for method in NAMES if (kind, method) in runs][::-1]
        shared = set.intersection(*(set(runs[kind, method]) for method in methods))
        for axis, what, title in ((row[0], 'success', 'Reached the goal'),
                                  (row[1], 'collision', 'Hit something')):
            highest = 0
            for place, method in enumerate(methods):
                s = summarise({seed: runs[kind, method][seed] for seed in shared})
                rate = s[what] / s['count']
                low, high = likely_range(s[what], s['count'])
                highest = max(highest, high)
                axis.plot([low, high], [place, place], color=BLUE, lw=2, alpha=0.45,
                          solid_capstyle='round')
                axis.plot(rate, place, 'o', color=BLUE, ms=8, mec='white', mew=1.5)
                axis.annotate(f'{rate:.1%}', (rate, place), xytext=(0, 8), ha='center',
                              textcoords='offset points', fontsize=9, color=INK)
            axis.set_yticks(range(len(methods)),
                            [NAMES[m] for m in methods] if what == 'success' else [''] * len(methods))
            axis.set_ylim(-0.6, len(methods) - 0.2)
            if what == 'success':
                lowest = min(likely_range(sum(run['result'] == 'success' for seed, run in
                                              runs[kind, m].items() if seed in shared),
                                          len(shared))[0] for m in methods)
                axis.set_xlim(math.floor(lowest * 10) / 10, 1.005)
            else:
                axis.set_xlim(-0.004, highest * 1.1)
            left, right = axis.get_xlim()
            axis.xaxis.set_major_locator(matplotlib.ticker.MultipleLocator(
                0.05 if right - left > 0.12 else 0.02))
            axis.xaxis.set_major_formatter(matplotlib.ticker.PercentFormatter(1, decimals=0))
            axis.set_title(f'{KINDS[kind]}: {title.lower()}', loc='left', fontsize=10, color=INK)
            axis.grid(axis='x', color=GRID, lw=0.8)
            axis.set_axisbelow(True)
            axis.tick_params(length=0, labelsize=9, colors=QUIET)
            for tick in axis.get_yticklabels():
                tick.set_color(INK)
            for side, spine in axis.spines.items():
                spine.set_visible(side == 'bottom')
                spine.set_color(AXIS)
    figure.text(0.01, 0.005, 'Dots are measured rates. Lines show the likely range of the true rate (95%).',
                fontsize=8.5, color=QUIET)
    figure.tight_layout(rect=(0, 0.03, 1, 1), h_pad=1.6)
    figure.savefig(path, dpi=160, facecolor='white')
    plt.close(figure)


def draw_paths(runs, path, count=6):
    """A few rooms with both paths. Rooms are taken in order, not hand-picked."""
    kind = 'busy' if ('busy', 'nav2') in runs else 'normal'
    ours, theirs = runs.get((kind, 'custom_learned')), runs.get((kind, 'nav2'))
    if not ours or not theirs:
        return
    seeds = sorted(set(ours) & set(theirs))[:count]
    figure, axes = plt.subplots(2, 3, figsize=(10, 6.6))
    for axis in axes.flat:
        axis.axis('off')
    for axis, seed in zip(axes.flat, seeds):
        draw_course(axis, make_course(seed, kind))
        draw_trail(axis, theirs[seed]['trail'], color=ORANGE)
        draw_trail(axis, ours[seed]['trail'], color=BLUE)
        for run, colour in ((theirs[seed], ORANGE), (ours[seed], BLUE)):
            if run['result'] == 'collision':
                axis.plot(*run['trail'][-1], 'X', color=colour, ms=9, mec='white')
        axis.set_title(f'Room {seed}', fontsize=9.5, color=INK, loc='left')
    figure.legend(handles=[
        matplotlib.lines.Line2D([], [], color=BLUE, lw=2, label='Custom, learned margin'),
        matplotlib.lines.Line2D([], [], color=ORANGE, lw=2, label='Nav2 (MPPI)'),
        matplotlib.lines.Line2D([], [], color='#333333', marker='o', ls='', ms=5, label='Start'),
        matplotlib.lines.Line2D([], [], color='#333333', marker='o', ls='', ms=9, mfc='none', label='Goal'),
        matplotlib.lines.Line2D([], [], color='#e0a184', marker='o', ls=':', ms=8, label='Moving obstacle'),
    ], loc='lower center', ncol=5, frameon=False, fontsize=9, labelcolor=INK)
    figure.tight_layout(rect=(0, 0.05, 1, 1))
    figure.savefig(path, dpi=150, facecolor='white')
    plt.close(figure)


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    folder, out = sys.argv[1], sys.argv[2]
    os.makedirs(out, exist_ok=True)
    runs = load(folder)
    write_table(runs, os.path.join(out, 'table.md'))
    draw_rates(runs, os.path.join(out, 'rates.png'))
    draw_paths(runs, os.path.join(out, 'paths.png'))
