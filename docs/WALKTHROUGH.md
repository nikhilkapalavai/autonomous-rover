# How the rover works

This explains the whole project in the order the information flows, and why each
part is the way it is. File names are given so you can read along.

## The big picture

Ten times a second, this happens:

1. The lidar measures the distance to everything around the rover.
2. The rover works out where it is.
3. It checks whether anything nearby is moving, and where that will be soon.
4. It has a route to its goal, refreshed once a second.
5. The avoidance code picks a speed and a turn rate.
6. A safety check has the last word before the motors move.

Each part is a separate program that passes messages to the others. That is what
ROS 2 does. The avoidance code doesn't know whether the lidar is real or simulated.

## 1. The simulated world

**Files:** `rover_sim/course.py`, `world.py`, `rover_driver.py`, `referee.py`

**Rooms.** `make_course(1000)` builds a random room. The same number always gives the
same room, so a failure can be replayed as often as needed. Rooms with no way
through are thrown out.

**The rover.** It is 25 cm long with two driven wheels and a lidar with 500 beams. The
simulation adds faults on purpose: lidar readings jitter by about 1.5 cm, the wheels
slip a little, and the gyro drifts.

**Knowing how far it moved.** Wheel sensors are good at distance and bad at turning,
because slipping looks like turning. A gyro is the opposite. So distance comes from
the wheels and turning comes from the gyro.

**The referee.** It sees the true positions of everything and decides whether the rover
crashed. The rover's own code never uses that information while driving.

## 2. Where am I, and what is around me?

**Tool:** SLAM Toolbox. SLAM means building a map and finding your place on it at the
same time. It lines up each new scan with the map so far.

**A bug worth remembering.** Early on, the rover drove in circles for 20 seconds. The
log showed it moving while its map position stayed at exactly (0, 0). SLAM Toolbox
only refreshed the time on that position after processing a new scan, so every
program was steering with old data. One setting, `restamp_tf`, fixed it.

**A worse one, found late.** In 2 of 18 practice rooms the map suddenly jumped about 3 m, and
saved places went with it. When SLAM Toolbox thinks it recognises a place, it shifts the map
to line the views up. This is called *loop closure*, and it removes drift that builds up over
a long drive. By default it searches an area 8 m wide, which suits an office building. In a
6 m room, one box can look a lot like another. The wheels and gyro only drift about 10 cm
here, so a match metres away has to be wrong. Now it searches 1 m. In room 1010 the map
jumped in 6 of 6 tries before the change and in 0 of 6 after it.

The official benchmark could not have caught this, because there the simulator supplies the
true position. That keeps the comparison about avoidance alone, but it also hides mapping
mistakes. `map_check` measures them separately: the typical worst error in a room is 5 cm.

## 3. What is moving?

**File:** `rover_nav/tracking.py`

1. Split the lidar points into groups wherever there is a jump. Each group is an object.
2. Match each object to one from the previous scan, choosing the pairs that make the
   total distance smallest.
3. Give each object a **Kalman filter**. It predicts where the object should be,
   compares that with what the lidar saw, and corrects itself. The result is a steady
   position and velocity from noisy measurements.
4. If an object is more than 6 cm from where it was about a second ago, it is moving.

Step 4 used to compare speed with the filter's own uncertainty. That missed anything
slower than about 13 cm/s, which was most of the obstacles.

## 4. Choosing what to do

**File:** `rover_nav/avoidance.py`. This is the part to know best.

Think of a joystick. There are 136 positions: 9 speeds times 15 turn rates, plus
"keep doing what I'm doing". For each one, the code:

1. **Imagines the next 2.5 seconds**, including the time it takes to speed up or slow
   down, and where moving obstacles will be.
2. **Rejects it** if the rover would hit something before it could change its mind and
   stop.
3. **Scores it.** Lower is better:

| Question | Weight |
| --- | --- |
| Does it leave plenty of space? | 2.0 |
| Does it get closer to the next point on the route? | 1.0 |
| Does it stay near the route? | 0.8 |
| Does it face the right way? | 0.6 |
| Is it driving backwards? | 0.5 |
| Is it slow? | 0.3 |
| Is it doing nothing? | 0.3 |
| Is it changing its mind? | see `weight_change` |

The cheapest one wins. If all of them are rejected, it picks the one that puts off
touching anything for longest.

**Sticking with a plan.** In tight spots the rover used to choose "reverse", then
"forward" a tenth of a second later, then "reverse" again. Speeding up takes time, so it
went nowhere while the obstacle kept coming. Changing its mind now costs a little.

**Getting out of tight spots** (`escape.py`). The official test starts every room in the
open, so it never showed this problem: after exploring, the rover could park 8 cm from
something and never leave. Two things held it there. Turning slowly on the spot counted as
"doing something", so it twisted left and right forever. And once it was inside the 5 cm
limit, every move counted as too close, even moving away. Now turning only counts if it
helps the rover face its route. If it hasn't moved 20 cm in 8 seconds, it heads for open
space, and may make any move that brings it no closer to anything. In 200 tight starting
spots in the quick simulator, the number it never left fell from 7 to 1.

The first version of this fix allowed moves up to 5 mm closer, to be lenient. A test caught
it: 5 mm per decision, ten decisions a second, adds up to a crash.

**Allowing for delay.** The wheels respond about 0.1 seconds after a command. At full
speed that is 3 cm, so predictions start from where the rover will be by then.

**Where this came from.** The first version was the classic *dynamic window approach*
from 1997. It only considers speeds the motors can reach before the next decision,
about 5 cm/s either way. When something came at the rover from the side, none of
those small changes looked like an escape, so it froze and got hit. Looking at the full
range of speeds, with realistic acceleration, fixed that. Together with noticing slow
movers sooner (section 3), it cut collisions from 6 to 1 in the same 96 tuning rooms, in
the quick simulator. The two changes were made at the same time, so how much each one
helped was not measured.

## 5. How much space do moving things need?

**File:** `rover_nav/margins.py`

The rover assumes moving things keep going the way they are going. They don't always.
So it keeps score: "Two seconds ago I predicted this would be *here*. How wrong was I?"

It sets the extra space so that 90% of its recent predictions would have been inside.
Looking half a second ahead that is about 5 cm. Looking 2.5 seconds ahead it is about
25 cm. This is **adaptive conformal prediction**.

**What it promises:** over a long time, close to 90% of predictions fall inside the
margin, no matter how the obstacles move.

**What it does not promise:** that there will be no collisions, or that any one
prediction is right.

**Two mistakes that taught something:**

- At first the margin was treated as a solid wall. The rover froze, and sometimes hit a
  real box while avoiding space where something *might* go. Now real obstacles are a hard
  limit and the margin is only a preference.
- In the quick simulator the margin looked helpful. In the official test, on 300 new rooms
  with real physics, it made no measurable difference, learned or fixed. The rest of the
  planner was already avoiding almost everything. That is why final results only come
  from rooms that were never used for tuning.

## 6. The safety check

**File:** `rover_nav/safety.py`

Every command passes through this, whoever sent it. If something is inside the
distance needed to stop, forward speed becomes zero. If the lidar goes quiet, the rover
stops. It is short on purpose, so it is easy to be sure it is right.

## 7. The jobs it can do

**Go somewhere** (`commands.py`, `mission_node.py`). "Go to the desk, then come back"
becomes a list of steps. Every step is checked before the rover moves.

*A bug worth knowing about:* a new command sends two messages, "cancel the old drive" and
"go here". They travel on different ROS topics, and ROS does not promise the order they
arrive in. Sometimes the cancel came second and wiped out the new goal, so the rover said
"Going to the desk" and sat still. Now each message carries the time it was sent, and a
cancel older than the goal is ignored.

**Knowing when to ask** (`meaning.py`, `dialogue.py`). People don't always use the exact
phrases it knows. For anything else, a small model gives every possible meaning a
probability, and the rover keeps the plausible ones. If one is left, it does it. If
several are left, it asks. If none are, it says so.

How plausible is "enough" comes from the same idea as the safety margins: conformal
prediction. On sentences set aside for this, the right meaning has to survive 90% of the
time. On 2,000 test sentences built from patterns the model had never seen, it survived
90.0% of the time. The rover did the wrong thing on 0.1% of them, against 7.6% if it had
always taken its best guess. The price is that it asked a question on 48% of them.
Most everyday phrases never get that far, because the exact rules understand them.

So one idea runs through the whole project: **the rover measures how unsure it is, and
gets more careful when it should.** The test sentences were written by the same person
as the training ones, so real users could be harder to understand.

**Explore** (`explore.py`). A *frontier* is the border between floor it has seen and
space it hasn't. It keeps driving to frontiers until there are none. It prefers ones that
are close now but far from everywhere else, because coming back for those later is
expensive. This is from a 2025 paper.

**Follow a person** (`follow.py`). Near the floor, a person is two small round things that
move. The code finds leg-sized objects, pairs them up and stays about 80 cm behind. If the
person turns back toward it, it backs away. If it loses them, it goes to where they were last
seen, then the way they were heading. It can't tell people apart, and a person walking at
normal speed is much faster than the rover.

*A lesson in testing.* This was first checked in one room, where it worked. Tested in 40
rooms, it passed in only 25. Replaying the failures showed three causes:

- When the person turned round, the rover sat still and they walked into it.
- Far from the lidar, walls break up into leg-sized pieces, and it chased those. Now a leg
  has to be within 2.5 m and stand alone, with something further away on both sides.
- It sometimes mixed the person up with a table leg and stayed with that. Now, if its target
  has stopped and something nearby is walking, it switches.

It then passed in 33 of the same 40 rooms, and in 51 of 56 rooms it had never been tuned on.
Passing means staying within 1.8 m for 80% of 90 seconds and touching nothing. These numbers
are from the quick simulator. In Webots it passed in 3 of 4 rooms and touched nothing. In the
fourth it stayed close only 68% of the time. The simulated person walks slowly and never steps
aside.

## 8. What the official test showed

The test was run twice, on different rooms each time. In 300 busy rooms, the custom planner
reached the goal 98.0% of the time in round 1 and 99.3% in round 2. Nav2 reached it 92.7%
and 92.0% of the time. In 100 normal rooms there was no real difference in either round.

The learned margin did no better than a fixed one. That held in a separate test with obstacles
moving 2 and 3 times faster, where learning was supposed to shine. At double speed the fixed
one even looked better. A likely reason is that a room lasts about 25 seconds, and the rover
starts learning from nothing in each one. The details, and what the test does *not* show, are
in [the results](results/README.md).

## 9. How it is tested

- **Small tests** (`bash scripts/test.sh`) check each part by itself in about 30 seconds.
- **A quick 2D simulator** (`fast_sim.py`) has no real physics but runs a room in a few
  seconds. It is for tuning only.
- **Automatic checks** run on GitHub after every push: all the small tests, 24 busy rooms
  and 16 rooms with a person to follow in the quick simulator, and a set of commands.
- **The replay dashboard** (`docs/dashboard/index.html`) shows every failed run. It is how
  most of the problems described here were found.
- **The benchmark** runs in Webots with full physics. Rooms 0 to 599 were kept for
  the two official rounds and never used while building or tuning.
- **The whole system** is checked separately (`MAPPING=true`), because the benchmark supplies
  the true position. Finding its own way on its own map, the rover crossed 40 of 40 busy
  practice rooms in Webots. That is a check, not an official result.

**What the benchmark missed.** It scored 98% and 99%, and the rover still failed when someone
simply used it: commands got lost, it stayed stuck in tight spots, the map jumped, and it
followed people badly. Every one of those was outside what the benchmark measured. A good
score only covers what the test looks at, so using the thing like a person would matters too.

**Making the comparison with Nav2 fair took real work.** The first result had Nav2 looking
terrible, and it was wrong four times over:

1. Its time limits were too strict for a busy computer, so it kept giving up.
2. It needed a standard add-on for turning on the spot.
3. Obstacles were moving during setup, and hit it before it had been told to go.
4. It needs more computing power, so fewer can run side by side.

One difference remains and should always be mentioned: this project's code estimates
how obstacles are moving, and Nav2's controller only sees where they are now.

## 10. The road-damage add-on

This is a separate program in [`road_damage`](../road_damage). It takes street photos with GPS, finds
cracks and potholes, and ranks 50 m pieces of road by how much they need repair. **It has no real
results yet.** Only a small trial detector has been trained.

1. **Find damage** (`detect.py`). A YOLO detector draws a box around each crack or pothole and says
   how sure it is.
2. **Work out where the phone was pointing** (`aim.py`). As a car drives straight, everything in view
   spreads out from one spot on the horizon. Finding that spot in two photos in a row gives the
   camera's tilt. It matters: the phones pointed 5 to 12 degrees up, and one slipped mid-trip.
3. **Place each find on the map** (`place.py`). With the tilt known and the road assumed flat, how low a
   box sits in the photo gives its distance.
4. **Join repeats** (`merge.py`). It uses the same matching method as the rover's moving-obstacle
   tracker, so one pothole in three photos counts once.
5. **Rank the road** (`rank.py`). The weights are a judgement, so the page also shows how often a piece
   stays in the worst 10 when they are changed at random.

**The mistake worth talking about.** The first test set was unfair. The United States photos are
frames from the same drives with their numbers shuffled, so 368 of 900 test photos had a
look-alike outside the test set. A detector could have scored well by remembering streets.
`alike.py` now compares the photos themselves and keeps every street on one side.

**Three scores, for three questions.** The "choose" photos set the confidence cut-off. The test
photos give the fair score on new streets, and are used once. Photos marked by hand
(`street.py`) will show whether it works on the phone photos the map is made from.

## Questions to expect in an interview

- Why does the rover need a gyro if it has wheel sensors?
- What happens if an obstacle speeds up right after the rover commits to a move?
- Why is the learned margin a preference and not a hard limit?
- Why did learning the margin not help, and what would you try next?
- What does "90% coverage" mean, and what does it not mean?
- Why did the first version freeze?
- How do you know the comparison with Nav2 is fair?
- What did the benchmark miss, and how did you find it?
- What would break first on a real robot?
- How did test photos leak into training, and how did you find out?
- Why does the camera's tilt matter so much for placing a pothole?
- Why is a good score on the test photos not enough to trust the map?

Try answering each one out loud without looking. Then ask me about any that feel shaky.
