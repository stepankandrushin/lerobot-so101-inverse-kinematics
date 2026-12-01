# The C API

The library from C, without Python: read it before writing a C program, a firmware or a new board's HAL.
Everything is in [`include/so101ik.h`](../include/so101ik.h): functions `so101_*` constants `SO101_*` `make` builds
`build/libso101ik.a` link with `-lm` How the parts work inside: design.md driver.md fast-runs.md The ESP32
plan: esp32.md.

## The kinematics

`make example` builds and runs [`examples/ik.c`](../examples/ik.c), the kinematics alone:

```c
#include "so101ik.h"

so101_model m;
so101_model_init(&m);                       /* zero offsets, the compiled-in calibration's ranges */
so101_real xyz[3] = {0.20, 0.12, 0.18};
so101_pose p;
if (so101_ik(&m, xyz, 0, 0, &p) == SO101_OK)   /* wrist roll 0, gripper closed */
    printf("lift %.1f, elbow %.1f\n", p.deg[SO101_LIFT], p.deg[SO101_ELBOW]);
```

`so101_tip(&m, deg, tip, &pitch)` is the forward kinematics of the tip alone, from calibrated degrees;
`so101_pose_eval` adds the gravity torques and the other frames. `so101_link_frames` and `so101_link_points` give
each link's frame and mesh points.

## The arm

Through the serial port of `src/hal_posix.c` It zeroes the `so101_hal` before it sets the port's own callbacks,
so set `stop` `log` and `tick` after it:

```c
so101_hal hal = {0};
so101_hal_posix_open(&hal, "/dev/ttyACM0");
so101_arm arm;
so101_arm_init(&arm, &hal, cal);           /* your six so101_servo_cal; NULL for the compiled-in one */
so101_real corner[3] = {0.20, 0.12, 0.18}, left[3] = {0, 0.08, 0};
int rc = so101_arm_check(&arm);            /* every servo answers and holds the calibration */
if (!rc) rc = so101_arm_torque_on(&arm);
if (!rc && arm.folded) rc = so101_arm_unfold(&arm);
if (!rc) rc = so101_arm_move_to(&arm, corner, NULL, 30);
if (!rc) rc = so101_arm_move_by(&arm, left, 0.05);
if (rc) printf("%s\n", arm.err);
if (arm.torque) so101_arm_home(&arm);      /* folds, then torque off */
so101_hal_posix_close(&hal);
```

What `Arm` does for Python, a C caller does itself:

- **The check.** Only `so101_arm_check` compares the servos' EEPROM with the calibration and returns
  `SO101_ECAL` the moves do not call it, so call it before `so101_arm_torque_on` to refuse another arm's
  calibration.
- **The unfold.** `so101_arm_unfold` unfolds from wherever the goals stand; take it only when `arm.folded` says the
  arm stood folded at torque-on. `arm.start` is where `so101_arm_home` goes: that pose if it stood folded, else the
  fold from the calibration's ranges.
- **The stops.** A joint more than `lag_max` (7) degrees behind its goal with under 0.5 degrees of progress in 0.3 s
  (not the gripper), or above `load_max` (45 %) for 0.3 s, or `hal.stop()` stops the move: every goal goes to where
  its joint stands and the call returns the error.

## Fast runs

`src/path.c` plans, `src/fast.c` drives, the buffers the caller's:

```c
so101_fast f;
so101_fast_init(&f);                       /* the limits: 220 degrees/s, 1500 degrees/s^2, a tick every 10 ms */
so101_path_fastest(&m, xyz, n, roll, grip, &f, pitch, q, &lap, work);   /* a closed path's joints, n points */
so101_path_time(q, n, 3, &f, t);           /* three laps at the limits */
int k = so101_path_sample(q, n, 3, t, 1, &f, ticks, NULL, cap);         /* the joints every 10 ms */
if (!so101_run_check(&m, ticks, k, &f, why, sizeof why) && !so101_arm_fast(&arm, &f, 1))
    rc = so101_arm_play(&arm, &f, ticks, k, NULL, NULL, 0.3, f.err_max, NULL, NULL);
so101_arm_fast(&arm, &f, 0);               /* Torque_Limit and Acceleration back */
```

`so101_arm_fast(&arm, &f, 1)` writes Torque_Limit 1000 and Acceleration 0; nothing in C puts 500 and 254 back but
`so101_arm_fast(&arm, &f, 0)` and the next `so101_arm_torque_on` not `so101_arm_home` and not a stop, so call it
after every run. `so101_arm_play` stops when a joint is `err_max` degrees off for 0.15 s or at a load of 99 % for
0.4 s. `so101_unfold_path` gives the way from the rest pose to a run and back; play it with `f.tube` (6) as
`err_max` and only where `so101_unfold_clear(&m, a, b, f.tube)` returns 1: the check is the caller's.
`so101_path_learn` gives the corrections for the next replay.

## Chains, the gripper, the tip

A chain of poses planned by the caller (`so101_follow` says how: speed or duration, a steady pace, the lead,
lowering until contact), the gripper closed on an object, and the tip straight up:

```c
so101_follow o;
so101_follow_init(&o);
o.lead = 1, o.within = 0.25;               /* the joints held on the chain, ending within a quarter degree */
rc = so101_arm_follow(&arm, q, n, &o);     /* q: n poses, six calibrated angles each, 2 mm apart say */
so101_real at;
rc = so101_arm_grasp(&arm, 40, 3, 2.5, 4, &at);
rc = so101_arm_rise(&arm, 0.10, 0.01);
```

For a guarded chain, set `o.grip_guard = 1` and `o.grip_min` `o.grip_max` to the allowed gripper positions in
percent. `SO101_EGRIP` means the arm stopped with its gripper goal kept; the caller handles the object before
folding home. Invalid bounds or a chain that changes the gripper goal return `SO101_EPATH` before the chain is sent.

Where the tip is, from the calibration the servos hold in their EEPROM, as on a board without files
([`examples/where.c`](../examples/where.c), `./build/where PORT [ID.offsets]`):

```c
so101_servo_cal cal[SO101_NJ];
so101_cal_read(&hal, cal);                 /* reads only */
so101_arm_init(&arm, &hal, cal);
so101_arm_torque_off(&arm);                /* the joints turn by hand */
so101_real tip[3], pitch;
rc = so101_arm_where(&arm, NULL, tip, &pitch);   /* one read of the six positions, then so101_tip */
```

## Another board, the build flags

`src/sim.c` is simulated servos behind a `so101_hal` `so101_sim_init` `so101_hal_sim` `make test` drives them.
Another board is another `so101_hal` write, read with a timeout, drain, a microsecond clock, sleep, and optional
stop, log and tick callbacks. `-DSO101_FLOAT` makes `so101_real` a float, `-DSO101_SMALL` leaves out a 180 KB point
cache, and `-DSO101_NO_POSIX` compiles `hal_posix.c` to nothing; the POSIX HAL's port is the library's one
allocation. The IK keeps its samples in static memory: one thread at a time.
