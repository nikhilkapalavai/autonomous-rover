# Results

## Round 2 (provisional)

Code version `fb7e36f`. Busy rooms 300 to 599 and normal rooms 300 to 399, all new.
The full table is in [round2/table.md](round2/table.md).

**These numbers may still change.** In 380 of the 1,400 runs, the laptop could not keep the
simulator at 0.9 times real speed or better, as it did for every run in round 1. Those runs
are being repeated. They were chosen by speed alone, not by result, and both sets of numbers
will be reported.

![Success and collision rates](round2/rates.png)

- In busy rooms, the custom planner with learned margins reached the goal in 99.3% of rooms
  and Nav2 in 92.0%. Only the custom planner succeeded in 23 rooms, and only Nav2 did in 1.
- In normal rooms it was 99% against 96%, which could easily be luck.
- The three custom versions reached 97.7% (no margin), 99.7% (fixed) and 99.3% (learned).
  Learned against no margin was 7 rooms to 2, which could also be luck.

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
