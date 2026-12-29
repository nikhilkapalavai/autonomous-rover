# Results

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
