# Teach the rover to measure doubt

The best single upgrade is **conformal prediction on top of your existing planner**: a safety margin around moving obstacles, sized by how wrong the rover's own recent predictions were. In the closest published test, two unpredictable obstacles near a robot moving at 0.3 m/s, it cut runs with a collision from 7 of 30 to 0 of 30 ([Safe-Ballbot](https://arxiv.org/html/2611.03307)) [SIM, UNREVIEWED]. It needs no training and only a small code change, and a first version was being added to the project while this report was written. Your standard 100 rooms cannot show the benefit, though. Their obstacles move back and forth in straight lines, so the margin comes out near zero, and the final test has to use the harder "busy" rooms your code can already generate. After that, build plain-English commands to named places with a proper test set, then person following, then exploration of multi-room maps. A control barrier function (a last-moment safety filter) is a worthwhile add-on. Skip the newer sampling planners and end-to-end neural planners for now, because their evidence is mixed or comes from faster robots with graphics cards. What will stand out in an interview is less any one algorithm than a fair experiment that shows when it helps and when it doesn't.

**How to read the numbers.** Four labels mark weaker evidence:

| Label | Meaning |
|---|---|
| [SIM] | Measured only in simulation |
| [UNREVIEWED] | A preprint, vendor figure or code repository, or peer review could not be confirmed |
| [AUTO] | Read only through an automated page reader, search summary or research note, and not rechecked. Verify before quoting |
| [CALC] | Calculated for this report, not published |

Research results without [AUTO] were checked against the text of the source, though some supporting details, such as test conditions and licences, come from the research notes. Nothing here has been run on your rover unless it says so.

## Moving obstacles: size the margin from the rover's own mistakes

Your planner uses the *dynamic window approach*. Ten times a second it lists the speeds and turns the motors can reach, predicts the curve each would drive, discards unsafe curves and scores the rest. It assumes a moving obstacle keeps its current velocity, and it keeps every curve 5 cm clear. That assumption fails when something turns, stops or starts.

**Conformal prediction** adds a measured amount to that hand-picked 5 cm. Record how far off each past prediction was, sort those errors, and take the value that 90% of them fall under. If 90% of predictions made 0.8 s ahead were within 6.5 cm, add 6.5 cm around moving obstacles at that point in the prediction. There are two versions. The *offline* one calibrates once on recorded data. The *adaptive* one keeps adjusting while driving, growing after a miss and shrinking after a run of hits ([Dixit et al., 2023](https://arxiv.org/pdf/2212.00278)).

### Your current rooms would hide the improvement

I ran your own room generator on tuning seeds 1100-1199 and measured how wrong a constant-velocity guess is, using each obstacle's average velocity over the previous second. The 0.8 s row matters most. At full speed your planner rejects a curve only if the predicted hit comes within the 0.6 s stopping time plus 0.2 s reaction time.

| [CALC] [SIM], perfect obstacle positions | Standard rooms | Busy rooms |
|---|---|---|
| Rooms with no moving obstacle | 28 of 100 | 0 of 100 |
| Error that 90% of predictions stay under, 0.8 s ahead | **0.0 cm** | **6.3 cm** |
| Error that 90% of predictions stay under, 2 s ahead | 7.4 cm | 22.1 cm |
| Moments when the 0.8 s error exceeds your 5 cm margin | 4.9% | 12.7% |

This is a check of the obstacles' motion, not a driving result. Real lidar tracking will add error, and a different way of estimating velocity will shift the numbers. It still shows two useful things. In standard rooms a 90% margin adds nothing. And a margin calibrated on standard rooms covered only **76%** of busy-room motion instead of 90% [CALC]. That is a clean example of *distribution shift*, where test conditions differ from the data a method was tuned on, and it is the reason to build the adaptive version.

### What the evidence supports, and what it doesn't

The Safe-Ballbot result matches your rover's speed and obstacle count, but not its shape or sensing: it is a ball-balancing robot whose planner was given obstacle positions with 1 cm of noise. Safety had a price, since typical clearance grew to 28 cm against 13 cm for a planner that knew the future. In a longer 90-second run collisions fell from 3 to 1, not to zero ([Safe-Ballbot](https://arxiv.org/html/2611.03307)) [SIM, UNREVIEWED].

The missing comparison matters more. That paper did not test a simply larger fixed margin. Another 2026 paper did, for a different method, and **the larger fixed margin also gave 0 collisions in 100 runs**, though at a higher driving cost ([DR2-MPPI](https://arxiv.org/pdf/2611.37322)) [SIM, UNREVIEWED]. If you skip that control, an interviewer can fairly say you just made the robot more timid.

The guarantee is narrow. Over a long run, about 90% of one-step predictions fall inside the margin, without assuming a bell curve. It does not promise zero collisions, it does not cover a whole run, and it says nothing about obstacles the lidar missed. The offline version also needs calibration data that resembles the test.

**Code:** your own. [ECP-MPC](https://github.com/CORE-SNU/ECP-MPC) and [ICP](https://github.com/tedhuang96/icp) (both MIT) are useful references. Safe-Ballbot's code is promised only after acceptance. **Effort:** low. Three details decide whether it works. The tracker must recognise the slowest obstacles as moving, which means 0.05 m/s in your rooms. A paused obstacle must keep its margin, because it may start again. And the margins must be reset or frozen between test rooms, so that one room's result doesn't depend on which room came before it.

**In an interview:** "My planner assumed obstacles keep going straight. I measured how wrong that was and turned the errors into a margin with a known hit rate. Then I tested it against a fixed margin of the same average size."

### A safety filter is the sensible second layer

A **control barrier function** is a rule that keeps a safety quantity, such as distance to an obstacle, from dropping below zero. A small calculation just before the motors changes the planner's command as little as possible to keep the rule true.

The best lidar evidence is strong in isolation. A version designed for noisy scans reached 93.2% success against 61.7% for a plain filter in 1,000 trials [SIM], and a real two-wheeled robot had 0 collisions in 150 trials ([DR-CBF](https://arxiv.org/html/2405.18251v4)) [UNREVIEWED]. The real test had no baseline, though, and two of the three robot shapes got stuck in 10-16% of trials. In the test closest to your setup, adding a filter to an already good planner moved moving-obstacle success only from **80% to 82%** over 50 trials ([SE-MPPI table](https://github.com/kjungmo/se-mppi-nav2/blob/HEAD/docs/papers/arxiv_ref/tables/bench_success.tex)) [SIM, UNREVIEWED].

It guarantees safety only while the calculation has a solution, the obstacle's velocity is right, and the rule holds between updates. A 10 Hz lidar will sometimes break those conditions. **Code:** [SE-MPPI](https://github.com/kjungmo/se-mppi-nav2) (Apache-2.0, built for Jazzy) and [CBFKit](https://github.com/bardhh/cbfkit) (BSD-3). **Effort:** medium. **In an interview:** "The planner decides what is best and the filter decides what is allowed. I tested the filter on and off to see whether it earned its place."

### Why not the newer planners?

Nav2's **MPPI** (model predictive path integral control) samples many random command sequences and blends the best ones. *Risk-aware* versions add an estimated collision probability. One paper reports 98% success against 43% for plain MPPI among 12 pedestrians ([DRA-MPPI](https://arxiv.org/html/2506.21205v2)) [SIM]. When a second team tested the same method in dense scenes, it got **50.4% against 47.8%** ([DUCCT-MPPI](https://arxiv.org/pdf/2605.28330)) [SIM, UNREVIEWED]. That simulated robot was allowed 1.0 m/s, and the risk calculation ran on a graphics card.

Learned planners look no safer as a bet. In the 2026 BARN robot navigation contest, which used tight static courses, none of the three winning teams used machine learning, and the organizers called avoiding moving obstacles "an underdeveloped capability across the field" ([BARN 2026 report](https://people.cs.gmu.edu/~xiao/papers/barn26_report.pdf)). That gap is part of what makes your project interesting.

## Commands: let a language model choose, and let code refuse

For "go to the desk, then come back", the safe design is narrow. You name places on the map. A language model turns the sentence into a short list such as `goto desk, goto start`. Ordinary code then checks that each place exists, is allowed and can be reached. Nav2 does the driving. **The model never outputs coordinates or speeds**, because a wrong name fails a lookup while a wrong coordinate can look perfectly valid.

The checking matters more than the model. A December 2026 study ran 38 small local models on 33 commands in a lidar-based simulation. The plans ran without error 73.8% of the time but did the right thing only **46.0%** of the time. When a command needed a clarifying question, the models asked in just 79 of 760 runs ([Seçkin, 2026](https://doi.org/10.3390/sci8120416)) [SIM; read from the abstract]. So your code, not the model, should ask "which box?" when a name matches two places. The same study's simple rule-based parser scored 57.6%, and only 14 of the 38 models beat it [SIM, AUTO], which makes a plain parser a serious baseline.

Large cloud models handle easy commands well. One test reported 100% success for GPT-4o at 1.19 s on average ([Das et al., 2026](https://pmc.ncbi.nlm.nih.gov/articles/PMC12846292/)) [SIM]. There the model returned coordinates directly, which is the part not to copy.

The checker can guarantee that an unknown or forbidden place never becomes a driving goal. It cannot guarantee that the model picked the *right* known place, so that has to be measured. **Code:** mostly your own. [ROSA](https://github.com/nasa-jpl/rosa) and [RAI](https://github.com/RobotecAI/rai) (both Apache-2.0) are larger frameworks worth reading. **Effort:** low for the feature, medium for the test set.

The test set is the real asset. A Summer 2027 posting at Collaborative Robotics lists "experience building evaluations or test harnesses for large language model or agent systems" ([posting](https://simplify.jobs/p/deaa9929-a354-4508-9096-5c106cc90406)). That role is for graduate students, but the skill carries over to AI and data roles.

**In an interview:** "I treat the model as an untrusted translator. I report how often it was confidently wrong, and how often it asked when it should have."

## Following a person: tracking is feasible, identity is not

**Speed limits this feature more than any algorithm.** Your rover tops out at 0.3 m/s, while people usually walk at about 1.3 m/s [AUTO; the source page could not be opened]. Describe it honestly as slow following, or raise the simulated speed limit and say so.

Two other limits come from your setup. Your lidar sends 500 beams around a circle, so a 10 cm leg gets about 3 points at 2.6 m, and your grouping code needs at least 3. Expect to lose single legs near **2.5 m** [CALC]. A walker's legs also swing, stop and swap places, so following needs a tracker that treats two legs as one person, not just the obstacle tracker.

**Start with a classical tracker.** Group lidar points into legs, pair two legs into one person, and follow each person with a *Kalman filter*, which blends a motion prediction with each new measurement. Treating two legs as one person has solid real-robot evidence: 7 identity swaps in 21 minutes of indoor following, against 196 for the standard ROS leg detector ([Leigh et al., 2015](https://www.cs.mcgill.ca/~aleigh1/ICRA_2015.pdf)). The method is older than your 2022-2026 window, but it is still the right baseline.

**Then add a small neural network and measure what it buys.** The best match is Sixth-Sense and its 2026 successor ST-Block, trained with a lidar 9.5 cm above the floor (yours is at 16 cm). ST-Block has about 40,000 parameters and ran in roughly 3 ms on a robot's desktop-class processor. Its most useful lesson is a warning. A model trained on a dataset recorded at 35 cm scored **12.4** out of 100 for detection quality on the low-lidar data, and **52.6** after three days of adaptation ([ST-Block](https://arxiv.org/pdf/2607.21309)) [UNREVIEWED]. The room and sensor changed too, so height is not the only cause. Either way, don't trust downloaded weights without retraining. The [Sixth-Sense code](https://github.com/idsia-robotics/sixth_sense_lhpe) is MIT and its dataset is listed as CC BY 4.0 [AUTO]. The better-known DR-SPAAM detector is [GPL-3.0](https://github.com/VisualComputingInstitute/2D_lidar_person_detection), which would affect how you license your own repository.

**For the driving itself**, Nav2 on Jazzy documents a following server that keeps a set distance, 1 m by default ([Nav2 docs](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/others/configuring_following_server/)). You supply the person's position. Its example settings turn collision checking off, so keep your own safety node last in the chain.

**When the person disappears around a corner**, driving to the last seen spot and turning works badly: 8%, 94% and 1% success in three simulated rooms. Going to the last seen spot and then checking the nearest unseen areas gave 77%, 94% and 65%. The paper's full method, which keeps a probability map of where the person could be, reached 100% in all three ([RPF-Search, 2025](https://arxiv.org/pdf/2503.02188)) [SIM]. That robot had a camera, so expect less from lidar alone. The middle option is the right first version.

Modular pipelines are also the better bet here. In a 2026 benchmark the best one succeeded 51.6% of the time, against 14.6% and 14.2% for two end-to-end neural policies ([Follow-Bench 2.0](https://arxiv.org/pdf/2611.32579)) [SIM]. Even the best system failed about half the time in hard scenes.

**None of this can recognise *who* someone is.** If two people meet and part, a 2D lidar cannot reliably tell them apart, so the rover should stop and ask. **Effort:** medium for the classical version, medium to high with the network. Webots' built-in pedestrian has moving legs, but its stride length is fixed, so slow walking looks unnatural. The project's own follow rooms, which were being added while this report was written, use a person made of two moving legs at a slow stroll, and that is a sensible place to start.

**In an interview:** "I compared a simple leg detector with a 40,000-parameter network on the same data. I also ran it with perfect detections from the simulator, to separate seeing errors from driving errors."

## Exploring: the map has to be hard enough to need a strategy

A **frontier** is the border between mapped free space and the unknown. The classic method drives to the nearest one and repeats. Your rover currently wanders for 90 seconds, so nearest-frontier is already a real step up.

**Distance advantage** is the best newer rule to try. It prefers frontiers that are close now but far from everything else, so the rover doesn't have to come back for them later. In an office map it shortened the path from 1,892 m to 1,578 m, about **17%**. Always chasing the most new information made the path **23% longer** ([Ericson et al., 2025](https://arxiv.org/abs/2504.01980)) [SIM, UNREVIEWED]. The reason makes a good interview answer: if you intend to finish the whole map, the total information is fixed, so grabbing the biggest piece first only causes backtracking.

**Your rooms are too small to show this.** They are 6-8 m by 5-7 m, and the lidar sees 12 m, so the first scan reveals much of the room. The authors report that the gain shrinks as layouts get simpler, and another paper says its learned method's gains are "less pronounced on smaller maps" ([MapExRL](https://arxiv.org/abs/2503.01548)) [SIM]. Build worlds with 4-8 rooms, doors and dead ends. Keep single rooms as a case where you expect no difference.

**Map prediction** is the machine-learning version. A network guesses the unseen floor plan, and the rover goes where the guess is uncertain. MapEx beat nearest-frontier by 33.3% on a coverage score ([MapEx, 2025](https://arxiv.org/html/2409.15590v3)) [SIM], on campus-sized floors with perfect positioning. Smaller networks exist: one with 709,000 parameters took 332 ms per prediction on a processor without its graphics chip ([SenseExpo](https://arxiv.org/abs/2503.16000)) [UNREVIEWED]. Its speed claims against other methods need caution, because it may count predicted areas as explored. Your separate GPU suits this training job.

No exploration rule guarantees the shortest route, and these papers assume perfect or near-perfect positioning, which your mapping software won't provide. **Code:** [frontier_exploration_ros2](https://github.com/mertgulerx/frontier_exploration_ros2) (Apache-2.0) targets Jazzy, and [m-explore-ros2](https://github.com/robo-friends/m-explore-ros2) (BSD) is the familiar baseline. The first project's own benchmark holds a lesson for your experiment. Changing the ordering rule inside one package saved about 3% of the distance, while switching packages saved about 26% (37.72 m against 50.73 m) [SIM, UNREVIEWED]. **Compare rules inside one codebase, or you will be measuring the code rather than the idea.** **Effort:** low for the two rules, medium for the map predictor and multi-room worlds.

**In an interview:** "Collecting the most information at each step made exploration slower. I can show you why, and the kind of map where it stops mattering."

## Ranked recommendation: build in this order

The ranking weighs evidence, effort, fit with your four goals and how well you can defend the work.

| Rank | Build | Goal | Effort | Strongest audience | Main risk |
|---|---|---|---|---|---|
| 1 | Conformal margins, tested in busy rooms | Avoid moving obstacles | Low | Data science, robotics | Too cautious, or no gain over a fixed margin |
| 2 | Named-place commands with checker and test set | Go somewhere | Low to medium | AI/ML | Test commands too easy or written after tuning |
| 3 | Leg tracker and following, then the small network | Follow a person | Medium to high | Robotics, ML | Rover too slow; simulated legs unrealistic |
| 4 | Frontier explorer with distance advantage, multi-room worlds | Explore and map | Low to medium | Robotics | Maps too simple to show a difference |
| 5 | Barrier-function safety filter | Avoid moving obstacles | Medium | Robotics | Little measurable gain |
| 6 | Map predictor (stretch) | Explore and map | Medium | ML | Helps only on large maps |

Before any of these, **save baseline results for both planners in busy rooms**. I found no saved benchmark results in the project folder. If your planner already succeeds almost everywhere, no algorithm can show a gain until the rooms get harder. If most collisions come from obstacles detected late or not at all, better tracking should come before better margins.

Later results can change the order. If conformal margins only match a fixed margin of the same size, report that and move on. An honest null result with a good control is still strong interview material.

### Test each choice against the right opponent

| Choice | Compare against | The control that makes it fair | Report |
|---|---|---|---|
| Conformal margin | Current 5 cm planner; Nav2 MPPI | **Fixed margin with the same average size at each look-ahead time**, plus a version given true obstacle motion | Collisions, timeouts, path length, and measured coverage against the 90% target |
| Commands | Rule-based parser; cloud model alone | Same checker for all; commands written before tuning, some by other people | Correct outcome by command type, confident mistakes, missed and needless questions, delay |
| Following | Nav2 following server; hand-made leg detector | Run with perfect detections from the simulator | Time in the 0.7-1.5 m band, wrong-person rate, recovery time, false people per minute in an empty furnished room |
| Exploration | Random wander; nearest frontier; m-explore-ros2 | Same code with only the scoring rule changed | Distance to 90% and 99% coverage, counting only areas actually **seen** |
| Safety filter | Same planner with the filter off | Same obstacle tracks for both | Collisions and stuck runs separately; how often the filter stepped in |
| Map predictor | Distance advantage without prediction | Floor plans never used in training | Accuracy on unseen cells only, plus the exploration scores |

**One mismatch needs stating in every planner comparison.** Your planner receives obstacle velocities. Nav2's MPPI sees moving obstacles only as occupied squares at their present position, and support for moving obstacles is still an [open request](https://github.com/ros-navigation/navigation2/issues/1597). Beating it shows the value of predicting motion. It does not prove your planner is better overall.

**Use the same rooms for every method**, so each room gives a paired result. *McNemar's test* then looks only at rooms where the two methods disagreed. With 100 rooms you need at least 6 wins and no losses to reach the usual 5% threshold [CALC]. That is too few rooms for modest gains. If one method alone fails in 8% of rooms and the other alone fails in 2%, you need about **216 rooms** for an 80% chance of detecting it [CALC]. Aim for 300 busy rooms, using seeds 0-299. Keep tuning on seeds 1000 and up, and run the final test once. Also, zero collisions in 100 rooms still allows a true rate of about 3% [CALC], so always show a confidence interval.

**Hardware, briefly:** every method in the top five should be light enough for a small computer such as a Raspberry Pi 5, but no source timed them there. Measure it if you build the rover.

## Ideas beyond the plan that need your approval

None of these should start until you say yes. They are listed in the order I would pick them.

| Idea | Why it could be worth it | Cost and caution |
|---|---|---|
| **1. One uncertainty method for driving and commands** | The same conformal idea can decide when a robot should ask for help. On a real robot, KnowNo reached 76% task success while asking for help 67% of the time, against 51% when it never asked ([KnowNo, 2023](https://arxiv.org/abs/2307.01928)). It would tie the whole project into one story. | Medium. A later benchmark found that a simple "certain or uncertain?" prompt often did better ([AmbiK](https://arxiv.org/abs/2506.04089)) [AUTO] |
| **2. A lidar-height study** | Move the simulated lidar from 10 to 35 cm and measure person detection. The research notes found no study that changes only the height, so this could be a small original result. | Low to medium, once following works. Simulated legs may not match real ones |
| **3. A failure-analysis dashboard with automatic tests** | A Toyota Research Institute internship open to bachelor's students lists simulated-hardware tests and log-analysis tools as useful experience ([posting](https://jobs.lever.co/tri/6bd01d1f-bad6-45f3-984a-4ec2eefa6b72)). | Low to medium. Little algorithmic novelty |
| **4. Fine-tune a tiny command model on your GPU** | Google reports that its 270-million-parameter FunctionGemma rose from 58% to 85% on phone actions after fine-tuning ([model card](https://gemma.ai/models/functiongemma/model-card/)) [UNREVIEWED]. This gives you a full train-and-evaluate cycle. | Medium. Needs separate training and test commands. Check the model licence first |
| **5. A small learned planner behind the safety filter** | The strongest deep-learning story, and it would use your GPU. | High. It may lose to your current planner, and it is the hardest to explain |

I would approve the first and third. The first turns four separate features into one argument: a rover that knows how unsure it is, whether the doubt is about a moving obstacle or about what you meant. The third makes every other result easier to trust.
