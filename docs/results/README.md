# Results

## Both rounds at a glance

Rooms where the rover reached its goal, on rooms never used while building or tuning.

| Method | Round 1, busy | Round 2, busy | Round 1, normal | Round 2, normal |
| --- | --- | --- | --- | --- |
| Nav2 (MPPI) | 92.7% | 92.0% | 98% | 97% |
| Custom, learned margin | 98.0% | 99.3% | 97% | 98% |
| Custom, fixed margin | 99.0% | 99.0% | | |
| Custom, no extra margin | 98.7% | 97.0% | | |

Each busy figure is from 300 rooms and each normal figure from 100.

These results are for the code versions named below. The planner has changed since: it can
now get out of tight spots it used to stay stuck in. These rooms never tested that, because
the rover always starts them in the open.

## Does learning the margin help when obstacles behave differently?

The fixed margin was measured on tuning rooms, so it could be wrong for obstacles that move
in other ways. Learning should have the advantage there. To test that, 300 practice rooms
(3000 to 3299) were run in the quick simulator with the moving obstacles sped up.

| Obstacle speed | Learned margin | Fixed margin | No margin |
| --- | --- | --- | --- |
| Normal | 300 of 300 | 300 of 300 | 294 of 300 |
| 2 times | 278 of 300 | 288 of 300 | 270 of 300 |
| 3 times | 247 of 300 | 248 of 300 | 247 of 300 |

**It did not help.** The comparison chosen beforehand was learned against fixed at double
speed. Only the fixed margin solved 16 rooms and only the learned one solved 6. Luck would
give a split that uneven about 5% of the time, so fixed may even be better.

Having a fixed margin did beat having none at double speed (24 rooms to 6, 0.1% by luck). At
triple speed nothing helped: many obstacles are then faster than the rover.

A likely reason, not tested, is time. A room takes about 25 seconds, and the rover starts
learning from nothing in each one. The raw output is in
[results/margins](../../results/margins).

## Round 2

Code version `fb7e36f`. Busy rooms 300 to 599 and normal rooms 300 to 399, all new.
The full table is in [round2/table.md](round2/table.md).

![Success and collision rates](round2/rates.png)

**What it shows**

- The custom planner beat Nav2 in busy rooms again. Only the custom planner succeeded in
  23 rooms, and only Nav2 did in 1. Luck alone would do that less than 0.1% of the time.
- In normal rooms there was again no real difference.
- The learned margin did no better than the fixed one.
- The learned margin beat no margin in 8 rooms and lost in 1. Luck would give a split that
  uneven about 4% of the time. That is a hint and not proof: round 1 leaned the other way
  (4 rooms to 6), and several comparisons were made, so one was likely to look good by luck.

**What it does not show**

- Whether the changes made after round 1 helped. Collisions were too rare in both rounds,
  and the rooms were different.

**Repeated runs.** In 380 of the 1,400 runs, the laptop could not keep the simulator at 0.9
times real speed, as it did for every run in round 1. Each was repeated until it had a run at
normal speed, and the first such run was used. Runs were chosen by speed alone, not by result.
Eight of the 380 results changed: six got worse and two got better.
The numbers before the repeats are in
[round2_as_recorded/table.md](round2_as_recorded/table.md), and the conclusion about Nav2 is
the same with either set. The hint about the learned margin is weaker without the repeats:
7 rooms to 2, or an 18% chance of luck.

## Round 1

Code version `c737f6f`. Rooms 0 to 299, which were never used while building or tuning.
The full table is in [round1/table.md](round1/table.md).

![Success and collision rates](round1/rates.png)

**What it shows**

- In busy rooms, the custom planner reached the goal in 98.0% of rooms and Nav2 in 92.7%.
  Only the custom planner succeeded in 19 rooms, and only Nav2 did in 3. Luck alone would
  give a split that uneven less than 0.1% of the time.
- In normal rooms there was no real difference: 97% against 98%.
- The extra margin around moving obstacles did not help, whether it was learned or fixed.
  The differences between the three custom versions are small enough to be luck.

**What it does not show**

- That the custom planner is better in general. It estimates how obstacles are moving, and
  Nav2's controller does not. The normal rooms suggest that this is most of the difference.
- How either would do on a real robot.

**What went wrong**, found with the [replay dashboard](../dashboard/index.html)

- The custom planner clipped fixed obstacles in a few tight gaps. It ignored the delay
  between the lidar measuring and the wheels responding, which is 3 to 5 cm of driving.
- Some routes went through gaps too tight for either controller.

Round 2 has a change for each of these, and uses new rooms to find out whether they help.
Testing a change on the rooms that revealed the problem would not be fair.
