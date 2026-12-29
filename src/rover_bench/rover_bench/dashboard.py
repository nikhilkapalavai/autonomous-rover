"""Builds a web page that replays every failed run.

    ros2 run rover_bench dashboard results docs/dashboard

Open docs/dashboard/index.html in a browser. Nothing else is needed.
"""

import json
import math
import os
import shutil
import sys

from rover_bench.report import KINDS, NAMES, chance_of_luck, likely_range, load, summarise
from rover_sim.course import Walker, make_course
from rover_sim.geometry import Circle, distance_to_shape

TRAIL_STEP = 0.28  # seconds between saved positions, see CourseRunner.drive_to
ORDINARY_ROOMS = 6


def keyframes(mover, until):
    """Where a moving obstacle changes direction, as [time, x, y]."""
    if isinstance(mover, Walker):
        points = [point for point in mover.path if point[0] <= until]
        end = mover.at(until)
        return [*points, (until, end.x, end.y)]
    leg = math.dist((mover.x1, mover.y1), (mover.x2, mover.y2)) / mover.speed
    count = int(until / leg) + 2
    return [(i * leg, *((mover.x1, mover.y1) if i % 2 == 0 else (mover.x2, mover.y2)))
            for i in range(count)]


def what_happened(run, course):
    """One plain sentence about how a run ended, and a short label for counting."""
    if run['result'] == 'success':
        return 'reached', f'Reached the goal in {run["time"]:.0f} s.'
    trail, end = run['trail'], run['time']
    back = trail[max(len(trail) - 4, 0)]
    speed = math.dist(trail[-1], back) / (TRAIL_STEP * min(3, max(len(trail) - 1, 1)))
    if run['result'] == 'timeout':
        away = math.dist(trail[-1], course.goal)
        stuck = math.dist(trail[-1], trail[max(len(trail) - 100, 0)]) < 0.5
        label = 'stuck' if stuck else 'too slow'
        doing = 'It was stuck in one spot' if stuck else 'It was still driving'
        return label, f'Ran out of time {away:.1f} m from the goal. {doing}.'
    fixed = [*course.boxes, *course.circles]
    moving = [mover.at(end) for mover in course.movers]
    gaps = [float(distance_to_shape(trail[-1], shape)) for shape in fixed + moving]
    nearest = gaps.index(min(gaps))
    still = speed < 0.05
    if nearest < len(fixed):
        kind = 'post' if isinstance(fixed[nearest], Circle) else 'box or wall'
        return 'hit something fixed', f'Drove into a {kind} after {end:.0f} s.'
    if still:
        return 'was hit while standing still', \
            f'A moving obstacle ran into it after {end:.0f} s. The rover was standing still.'
    return 'hit something moving', \
        f'Met a moving obstacle after {end:.0f} s, while driving at {speed:.2f} m/s.'


def build(runs):
    rooms, causes, summary = [], {}, []
    for kind, title in KINDS.items():
        methods = [method for method in NAMES if (kind, method) in runs]
        if not methods:
            continue
        shared = sorted(set.intersection(*(set(runs[kind, method]) for method in methods)))
        for method in methods:
            s = summarise({seed: runs[kind, method][seed] for seed in shared})
            low, high = likely_range(s['success'], s['count'])
            summary.append({'kind': kind, 'method': method, 'count': s['count'],
                            'success': s['success'], 'collision': s['collision'],
                            'timeout': s['timeout'], 'low': low, 'high': high})
        ordinary = 0
        for seed in shared:
            results = {method: runs[kind, method][seed] for method in methods}
            failed = any(run['result'] != 'success' for run in results.values())
            if not failed:
                ordinary += 1
                if ordinary > ORDINARY_ROOMS:
                    continue
            course = make_course(seed, kind)
            longest = max(run['time'] for run in results.values())
            entry = {
                'kind': kind, 'seed': seed, 'failed': failed,
                'size': [round(course.width, 2), round(course.depth, 2)],
                'start': [round(v, 2) for v in course.start[:2]],
                'goal': [round(v, 2) for v in course.goal],
                'boxes': [[round(v, 3) for v in (b.x, b.y, b.length, b.width, math.degrees(b.angle))]
                          for b in course.boxes],
                'circles': [[round(v, 3) for v in (c.x, c.y, c.radius)] for c in course.circles],
                'movers': [{'r': round(m.radius, 3),
                            'path': [[round(v, 2) for v in point] for point in keyframes(m, longest + 1)]}
                           for m in course.movers],
                'runs': {},
            }
            for method, run in results.items():
                label, sentence = what_happened(run, course)
                if run['result'] != 'success':
                    counts = causes.setdefault(kind, {}).setdefault(method, {})
                    counts[label] = counts.get(label, 0) + 1
                entry['runs'][method] = {
                    'result': run['result'], 'time': run['time'], 'story': sentence,
                    'closest': run['closest'],
                    'trail': [v for point in run['trail'] for v in (round(point[0], 2), round(point[1], 2))]}
            rooms.append(entry)

    luck = None
    if ('busy', 'custom_learned') in runs and ('busy', 'nav2') in runs:
        a, b = runs['busy', 'custom_learned'], runs['busy', 'nav2']
        busy_rooms = set.intersection(*(set(done) for (kind, _), done in runs.items()
                                        if kind == 'busy'))
        both = [(a[s]['result'] == 'success', b[s]['result'] == 'success') for s in busy_rooms]
        wins, losses = both.count((True, False)), both.count((False, True))
        luck = {'wins': wins, 'losses': losses, 'chance': chance_of_luck(wins, losses)}
    return {'names': NAMES, 'kinds': KINDS, 'step': TRAIL_STEP, 'summary': summary,
            'causes': causes, 'luck': luck, 'rooms': rooms}


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    folder, out = sys.argv[1], sys.argv[2]
    os.makedirs(out, exist_ok=True)
    data = build(load(folder))
    with open(os.path.join(out, 'data.js'), 'w') as file:
        file.write('window.DATA = ' + json.dumps(data, separators=(',', ':')) + ';\n')
    shutil.copyfile(os.path.join(os.path.dirname(__file__), 'dashboard.html'),
                    os.path.join(out, 'index.html'))
    failed = sum(room['failed'] for room in data['rooms'])
    print(f'{failed} rooms with a failure. Open {os.path.join(out, "index.html")}')


if __name__ == '__main__':
    main()
