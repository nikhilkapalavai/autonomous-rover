# What the referee sees during a run. These are true values from the simulator,
# for scoring only. The rover's own code must not use them.
int32 seed
int32 load_number          # goes up by one each time a course is loaded
float64 time               # seconds since the course was loaded
float64 run_time           # seconds since the run started; obstacles wait until then
float64 x
float64 y
float64 heading
float64 distance_to_goal
float64 distance_driven
float64 clearance          # gap to the nearest obstacle now
float64 closest_approach   # smallest gap so far
bool collided
