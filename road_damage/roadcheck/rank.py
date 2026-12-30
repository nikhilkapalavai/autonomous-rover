"""Ranks short pieces of road by how much they need repair.

The weights are a judgement and this is not the official Pavement Condition Index, which
needs a trained inspector's measurements. `steadiness` shows how much the order depends on them.
"""
import math

import numpy as np

from roadcheck.merge import certainty

WEIGHTS = {'D00': 1.0, 'D10': 1.0, 'D20': 2.0, 'D40': 3.0}


def size_factor(area):
    """Bigger damage counts for more, within limits because the area is a rough estimate."""
    return min(max(math.sqrt(area), 0.5), 3.0)


def pieces(shots, length=50.0):
    """Cut each road into pieces about `length` metres long, centred on photo positions."""
    centres = []
    for shot in shots:
        if all(road != shot.road or math.hypot(e - shot.east, n - shot.north) >= length
               for road, e, n in centres):
            centres.append((shot.road, shot.east, shot.north))
    return centres


def piece_of(road, east, north, centres):
    options = [(math.hypot(e - east, n - north), i) for i, (r, e, n) in enumerate(centres) if r == road]
    return min(options)[1]


def amounts(defects, centres):
    """How much damage of each kind each piece has, before the weights are applied."""
    kinds = list(WEIGHTS)
    table = np.zeros((len(centres), len(kinds)))
    for d in defects:
        i = piece_of(d.road, d.east, d.north, centres)
        table[i, kinds.index(d.kind)] += size_factor(d.area) * certainty(d)
    return table


def rank(table, weights=WEIGHTS):
    """Return (order, scores), worst piece first."""
    scores = table @ np.array(list(weights.values()))
    return np.argsort(-scores, kind='stable'), scores


def steadiness(table, top=10, rounds=1000, seed=0):
    """How often each piece stays in the worst `top` when every weight is changed at random.

    Each weight is multiplied by something between a half and two.
    """
    rng = np.random.default_rng(seed)
    base = np.array(list(WEIGHTS.values()))
    hits = np.zeros(len(table))
    for _ in range(rounds):
        scores = table @ (base * 2 ** rng.uniform(-1, 1, len(base)))
        order = np.argsort(-scores, kind='stable')[:top]
        hits[order[scores[order] > 0]] += 1
    return hits / rounds
