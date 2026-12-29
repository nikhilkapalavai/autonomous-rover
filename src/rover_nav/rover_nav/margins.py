"""Learns how much extra space moving obstacles need.

The avoidance code assumes moving things keep going at the same speed and in the
same direction. They don't always. This class checks each prediction against what
really happened, and sets the margin so that a chosen share of recent
predictions (90% by default) would have been inside it.

This is adaptive conformal prediction (Gibbs and Candes, 2021). It needs no
assumption about how obstacles move. What it promises is about the long run: on
average, close to 90% of predictions fall inside the margin. It does not promise
that any one prediction does, or that there will never be a collision.
"""

import math
from collections import deque

import numpy as np

# The average learned margin at each time step, measured on tuning rooms 1000 to
# 1095. Used as a fair comparison: the same amount of caution, without learning.
FIXED_MARGINS = np.array([
    0.018, 0.027, 0.037, 0.045, 0.054, 0.063, 0.073, 0.082, 0.093, 0.103, 0.113, 0.124, 0.135,
    0.147, 0.160, 0.171, 0.183, 0.192, 0.206, 0.219, 0.229, 0.238, 0.244, 0.251, 0.257])


class LearnedMargins:
    def __init__(self, steps=25, time_step=0.1, coverage=0.9, memory=200, rate=0.02,
                 start_growth=0.05, largest=0.35):
        self.options = dict(steps=steps, time_step=time_step, coverage=coverage, memory=memory,
                            rate=rate, start_growth=start_growth, largest=largest)
        self.times = np.arange(1, steps + 1) * time_step
        self.target_miss = 1 - coverage
        self.rate = rate
        self.largest = largest
        self.errors = [deque(maxlen=memory) for _ in range(steps)]
        self.miss_level = np.full(steps, self.target_miss)
        # Used until there is enough experience: a margin that grows with time.
        self.starting = start_growth * self.times
        self.values = self.starting.copy()
        self.waiting = deque()
        self.checked = np.zeros(steps)
        self.inside = np.zeros(steps)

    def forget(self):
        """Start learning again, so one test can't affect the next."""
        self.__init__(**self.options)

    def update(self, movers, time):
        """Score old predictions against where things are now, then make new ones."""
        places = {track.number: track.position.copy() for track in movers}
        still_waiting = deque()
        changed = False
        for made, number, place, velocity, next_step in self.waiting:
            # Every step whose moment has come is checked once.
            while next_step < len(self.times) and time >= made + self.times[next_step] - 0.05:
                if number in places and time <= made + self.times[next_step] + 0.06:
                    predicted = place + velocity * (time - made)
                    self.score(next_step, float(np.hypot(*(places[number] - predicted))))
                    changed = True
                next_step += 1
            if next_step < len(self.times):
                still_waiting.append((made, number, place, velocity, next_step))
        self.waiting = still_waiting
        for track in movers:
            self.waiting.append((time, track.number, track.position.copy(),
                                 track.velocity.copy(), 0))
        if changed:
            self.values = self.compute()
        return self.values

    def score(self, step, error):
        missed = error > self.values[step]
        self.checked[step] += 1
        self.inside[step] += not missed
        self.errors[step].append(error)
        # After a miss, ask for more coverage; after a hit, relax a little.
        self.miss_level[step] += self.rate * (self.target_miss - missed)
        self.miss_level[step] = min(max(self.miss_level[step], 0.0), 0.5)

    def compute(self):
        values = np.empty(len(self.times))
        for step, errors in enumerate(self.errors):
            count = len(errors)
            rank = math.ceil((count + 1) * (1 - self.miss_level[step]))
            if count < 20:
                values[step] = self.starting[step]
            elif rank > count:
                values[step] = self.largest
            else:
                values[step] = np.partition(errors, rank - 1)[rank - 1]
        # Looking further ahead can never be more certain.
        return np.minimum(np.maximum.accumulate(values), self.largest)

    def coverage(self):
        """Share of predictions that ended up inside the margin so far."""
        return float(self.inside.sum() / max(self.checked.sum(), 1))
