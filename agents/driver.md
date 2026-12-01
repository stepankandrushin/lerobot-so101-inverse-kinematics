# The arm: the driver src/arm.c src/sts.c

How so101ik drives the Feetech STS servos: read it before changing src/arm.c sts.c hal_posix.c sim.c or
python/so101ik/_arm.c The model and the collision check: design.md Fast runs: fast-runs.md What a C caller does
that Arm does for Python: c-api.md The earlier text:
[agents/design.md at 86e3df6](https://github.com/stepankandrushin/lerobot-so101-inverse-kinematics/blob/86e3df6/agents/design.md)

## The loop and the stops

- **Every move** but the grasp runs on one loop, run() in arm.c whole in C from the data its call was given (a
  target, a chain, the gripper's rate): nothing calls back to steer it, so a board can run one from a command over
  a link esp32.md The grasp has its own loop on the same tick() Each tick: the wanted angles on a minimum-jerk
  profile, the goals sent with the sag 3.7 degrees per N m of model torque, one sync read, the tick reported, the
  stops. The deadline is the last one + tick_us 20 ms so a late wake-up pushes nothing back; a tick that ends past
  it starts the count again from now.
- **The stops** freeze every goal where its joint stands. A stall: an arm joint over lag_max 7 degrees behind that
  moved under 0.5 since a position at least WINDOW 0.3 s old (kept every 10 ms 64 of them, so it fits any tick);
  never the gripper, never in a move's first 0.3 s. An overload: load_max 45 % for 0.3 s. Or hal.stop() A freeze
  leaves the lead; torque-on, adopting, a press and a grip stop clear it.
- **Torque-on** writes Acceleration 254 where it differs and lowers Torque_Limit to 500 where it is higher, sets the
  goals to the present positions and reads them back; 0.5 s later a joint moved over 30 steps switches the torque
  off with SO101_EMOVED. It does not check the calibration: so101_arm_check compares it with the servos' EEPROM
  Homing_Offset Min_Position_Limit Max_Position_Limit and the caller calls it, Arm on entering its with block.

## The bus and the board

- One sync read a tick gets position, load and current of all six, registers 56 to 70 The registers and sign bits
  are LeRobot's lerobot/motors/feetech/tables.py position sign at bit 15 load at 10 Homing_Offset at 11 load in
  tenths of a percent, current in 6.5 mA steps. Degrees are (raw - mid) * 360 / 4095 the gripper 0-100 over its
  range. so101_arm_where reads the positions alone; so101_cal_read reads the calibration lerobot-calibrate wrote
  into the EEPROM, so a board needs no calibration file.
- **so101_hal** is the board: write, read with a timeout, drain, a microsecond clock, sleep, and stop, log and tick
  for the caller. src/hal_posix.c is macOS and Linux at 1 Mbaud (IOSSIOSPEED on macOS, IOSSDATALAT 1 us); its open
  zeroes the so101_hal so stop, log and tick are set after it. The binding adds stop (PyErr_CheckSignals so Ctrl-C
  freezes the move, and Arm.stop()), log, the CSV and on_tick.

## The moves

- **move_to** goes straight in joint space after the joint path's check: 30 points, ranges a degree out, the
  rules' axes, tip and base, the table at gap 0 line_to and move_by take so101_ik_near every 2 mm from the last
  move_to's pose, refused where neighbours are over 3 degrees apart, and go through follow.
- **The start pose** is the arm's own: where it stood at torque-on if folded there (lift within 10 degrees of 2
  inside its range's back end, elbow within 10 of 3 inside its folded end), else that fold from the ranges with the
  wrist flexed 76.5 degrees down (3 inside its range at most), roll and gripper as they were. A LeRobot
  calibration's ranges end at the joints' stops, so the fold follows each arm's own calibration.
- **unfold** the wrist flex to the ready pose's (the start pose, the wrist straight) unchecked, then the ready pose
  checked, at 40 degrees/s. **home** rises to 6 cm at 1 cm/s when the tip is within 5 cm of the table, straight up
  to 15 cm at least when the joint path to the ready pose fails the check, then the ready pose, the start pose,
  0.3 s rest, torque off.
- **so101_arm_follow** a chain the caller planned, linearly between its poses. Refused if its first pose is over
  start_max 5 degrees from the goals, two neighbours over 3 apart, a pose a degree outside the ranges (pan to wrist
  flex), or a grip guard's bounds or chain are wrong; nothing else is checked. The duration is the tips' path length
  over the speed times 1.875 (the minimum-jerk peak), at least 0.3 s. line_to move_by and rise go through it.
- **The lead** a servo stands still until its goal is 1-1.5 degrees away (gearbox friction under P control), so
  along a chain each joint trails and stops short. Pan, lift, elbow and wrist flex are led by their lag: lead +=
  lead_rate 5 x dt x lag over lead_min 0.1 degrees, clipped to lead_max 1.6 kept from one chain to the next. With
  within over 0 (0 by default) the hold ends once the joints stand that close to the last pose, else after settle.
- **A press** lowering until contact: over the free stretch, 0.15 to 0.5 of the duration, the tip from the servos'
  positions trails its goal by a steady height; after it, once that gap is press over its median for press_ticks
  ticks running, the move stops. At contact or the chain's end the goals go where the joints stand (the gripper's
  as it was), the lead to 0 held for settle, and contact says which. The tip's height catches a tip that slides,
  which one joint's lag misses.
- **The grip guard** follow's grip_guard with inclusive grip_min grip_max watches the gripper every tick, the
  settle included, and the chain must keep the gripper's goal. A reading outside returns SO101_EGRIP freezes the
  five arm joints, keeps the gripper's goal, clears the lead and invalidates the pose, torque on: the caller plans
  the way out. Python raises GripLost a Fault.
- **so101_arm_grasp** closes the gripper's goal at rate percent/s until the jaw stands within 0.5 percent of a
  position at least 0.3 s old (0.25 s in the first 0.3 s) with the goal past percent beyond it or at 0 Short of
  empty it holds nothing; else the goal goes squeeze past where the jaw stopped and holds 0.4 s. Acceleration stays
  254: at 0 the servo lets go for a tick and grips again wider. The overload rule leaves the gripper alone here.
- **so101_arm_adopt_powered** takes over powered servos writing nothing, where torque_on would reset the goals
  and drop a suspended arm's holding effort. It checks the calibration, torque enable, Acceleration and
  Torque_Limit, reads the goals twice to refuse a concurrent writer, takes the sag out of them so the next command
  does not add it twice and absorbs the old lead, the lead at 0 Unpowered servos, a nonfinite sag or goals outside
  the ranges are refused with nothing changed. The caller closes the former driver and checks a way out from both
  the measured joints and the adopted goal.

## The simulated servos src/sim.c

so101_sim answers sts.c's packets from each servo's control table and moves the servos a millisecond at a time
between packets: toward the goal at 20 steps/s per step of distance up to 2300 steps/s none within 12 steps (the
friction the lead is for), load 0.1 percent a step of distance, 0.8 when held back. A floor stops the arm where the
tip would pass below it, a block one joint. No gravity, no sag: it tries logic and rules, not accuracy.
test/test_arm.c runs the moves on it.
