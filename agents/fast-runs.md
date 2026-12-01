# Fast runs: a figure planned whole, then replayed as fast as the servos go

src/path.c src/fast.c python/so101ik/fast.py and _path.c (path.c on numpy arrays): read it before changing them or a
run's limits and stop rules, which change what the arm does at full torque, so try such a change at `--speed 0.5`
first. The model and the IK: design.md The slow moves: driver.md The limits and the servos' response were measured
on one follower: measurements.md Fast runs. The earlier text:
[agents/design.md at 86e3df6](https://github.com/stepankandrushin/lerobot-so101-inverse-kinematics/blob/86e3df6/agents/design.md)

## Planning src/path.c

- **Poses along the path** so101_path_poses: each pose from the one before, so101_ik_pitch at the point's pitch on
  the elbow branch of the pose before first, or so101_ik_near for the least-loaded poses. Every pose allowed by the
  rules, the meshes gap apart every 5th point and the last, pan to wrist flex within 3 degrees of the pose before.
  figures.outline spaces the points 2 mm apart; the C code takes any spacing. A closed path, its last point its
  first, must come back to its first pose within 0.05 degrees. In the least-loaded poses a second lap starts where
  the first ended: the least-loaded pose at the first point need not be the one the path returns to.
- **The fastest pitch** so101_path_fastest: the pitch is one smooth function of the place along the lap, a mean and
  three harmonics. The best constant pitch from -75 to 75 degrees in steps of 15 starts it; then each coefficient in
  turn up and down by 16 degrees, halved down to 2 when nothing gains, both elbow branches each time, 3000 laps at
  most. A lap's cost is the shortest of three timed in a row, as a run of several laps goes round it. The gripper
  then nods with the figure, the wrist taking part of the tip's way. A local best, not a global one.
- **Timing** so101_path_time on the grid of points, x the squared path speed: a joint's speed is its step times
  sqrt(x), its acceleration its step's change times x (the bend) plus its step times half x's change. Each point
  gets the largest x vmax and the bend at amax allow, a backward pass lowers x to what can brake for what follows,
  a forward pass to what can be reached. The two parts are added by size: on the safe side of TOPP-RA's optimum.
  A joint's straight 90 degrees take d/v + v/a = 0.5558 s, which make test checks. Laps are indexed modulo the lap.
  The limits bind the five arm joints.
- **Ticks** so101_path_sample: the place along the path as a function of time, its speed smoothed by a Hann window
  over smooth 40 ms (the joints stay on the path, only the timing is smoothed, so no acceleration starts at once),
  sampled every dt 10 ms from half a window before to half a window after, so the run starts and ends at rest.
  speed divides the time, so the accelerations scale with its square.
- **so101_run_check** before anything moves: every arm joint 2 degrees inside its range, every tick under top 295
  degrees/s, the meshes gap apart every 5th tick and the last.

## Driving src/fast.c

- **so101_arm_play** at so101_arm_fast's Torque_Limit 1000 and Acceleration 0 a joint follows a goal streamed
  at 100 Hz as a first-order lag of 60 ms behind a dead time of 22 ms. So the goal sent at t is where the joint
  should be at t + dead plus lag times its speed there, plus the sag 3.7 degrees per N m (lift to roll) and the learned
  correction, clipped to the ranges; t is when the tick really starts, so a late tick sends its own time's goal. The
  gripper gets the plan.
- It refuses a run that starts over 5 degrees from the goals. One sync read a tick; the error is against the plan at
  t. A joint err_max 12 degrees off for 0.15 s, an arm joint at 99 % load for 0.4 s, or hal.stop() freezes every
  goal where its joint stands; the checks go on for rest s after the last tick.
- **Learning** so101_path_learn: after a replay, each arm joint's error at each tick (planned less measured),
  smoothed by a Gaussian of 25 ms both ways so nothing shifts, through the inverse of the joint's response (the
  error dead later plus lag times its rate); 0.7 of it is added to the corrections.
- **From the rest pose and back** so101_unfold_path so101_unfold_clear: one joint path, half a degree a point, timed
  like a run. Wrist flex, elbow, roll and gripper go evenly; lift and pan wait out the first quarter and catch up on
  a smooth step, because the gripper rests just above the table and the lift forward with the wrist still down
  puts it there. The way is checked at 25 poses, each also with lift, elbow and wrist flex tube 6 degrees ahead or
  behind in all eight combinations, for any contact; the replay stops at 6 degrees off. Backwards it is the way
  home. With zero offsets the folded gripper lies on the table in the model, so the slow unfold is taken.

## In Python fast.py

- closed_run plans and samples; join chains runs with straight joint moves between them.
- Arm.run (drive) checks the run, then takes the fast way out when the arm still stands folded and the way is clear,
  else (after the slow unfold when unfold_first) a move at 60 degrees/s to the first point. learn corrected
  replays, 0 by default, each followed by 0.3 s rest and 0.7 s, come before the run that counts. The servos stay at
  the run's settings. The ways out and home go at min(1, speed).
- Leaving Arm's with block without an exception folds at the run's pace fold_home if the goals are within 0.5
  degrees of the run's end and the way is clear; else the settings go back and the arm goes home the slow way, as
  arm.home() always does.
