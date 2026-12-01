# The Python API

Every call of `so101ik` with its arguments: read it before writing a program that drives the arm, plans a fast run
or uses the model. README.md comes first: the port and the calibration, the samples, and Safety for what the arm
does on a stall, an overload or Ctrl-C.

```python
from so101ik import Arm, Model, RobotKinematics, Pose, Unreachable, Fault, GripLost, SetupError
```

The module also exports `JOINTS` and the search `Arm` uses: `find_port` `find_calibration` `read_calibration`
`read_offsets` `offsets_file` Joint angles are LeRobot's calibrated degrees, 0 in the middle of each calibrated
range, the gripper 0 (closed) to 100. The joints: `shoulder_pan` `shoulder_lift` `elbow_flex` `wrist_flex`
`wrist_roll` `gripper` Coordinates are metres in the URDF's base frame: x forward, y to the arm's left, z up.

## Arm

**`Arm(port=None, calibration_file=None, offsets=None, name=None, out="outputs/so101ik", on_tick=None)`**
the follower, for a `with` block: entering it checks the servos against the calibration and switches the torque
on, and the first move unfolds the arm from its rest pose; leaving it folds home and switches the torque off, also
after an error. `on_tick(dict)` is called at every tick of a move (time, step, goal, pos, load, ma, tip, target),
to watch it.

| | |
|---|---|
| `move_to(x, y, z, pitch=None, speed=30)` | the tip to a point (m) in the least-loaded allowed pose, or at a gripper pitch (degrees, 0 forwards, -90 down); straight in joint space, peak speed in degrees/s Returns the `Pose` |
| `move_by(dx, dy, dz, speed=0.05)` | the tip along a straight line from where it is, peak speed in m/s |
| `line_to(x, y, z, speed=0.05)` | the tip along a straight line to a point |
| `move_joints(target, speed=30, check=True, step="joints")` | joints to angles: a dict of the joints to move (the others stay), or all six |
| `follow(poses, speed=0.03, *, duration=None, steady=False, settle=0.3, within=0, lead=False, press=0, free=(0.15, 0.5), press_ticks=3, step=None, grip_range=None)` | through a chain of poses you planned (Poses, dicts or six angles), linearly between them, on one minimum-jerk profile `steady` - at a steady pace. `lead` - each joint's goal led ahead by what it lags, so the joints end on the last pose and not a degree short `lead` stays for the next chain; `within` - the hold after it ends once they stand that close (degrees). `press` (m): lowering until contact: it stops once the tip, from the servos, stands that much higher above its goal than in the `free` stretch, and the goals go where the joints stand. Returns whether it touched. `grip_range=(lo, hi)` guards a held object: below |
| `grasp(rate=40, past=3, squeeze=2.5, empty=4, step="grasp")` | close the jaws at `rate` percent/s until they stop on something, then press `squeeze` past it; returns where they stopped (under `empty` nothing held) |
| `rise(z, speed=0.01)` | the tip straight up to height `z` without the table checks: the way out of a pose at the table |
| `run(run, learn=0, name="run", speed=1)` | a fast run (below): from the rest pose to its first point at `speed` of the limits (from anywhere else at the slow pace), `learn` correcting replays, the run. Leaving the block folds back at that pace. Returns its errors |
| `read()` | `(degrees, load %, mA)` each a dict by joint |
| `where()` | `(x, y, z, pitch)` the tip (m) and the gripper's pitch (degrees) from one read of the positions, the forward kinematics in C; works with the torque off |
| `home()` | fold to the start pose and switch the torque off |
| `stop()` | the move running, or the next, stops at its next tick and raises `Fault` from any thread, a signal handler or `on_tick` |
| `check()` `torque_on()` `unfold()` `torque_off()` `close()` `log(text)` | for a program that drives the arm without the `with` block (and `unfold_first = False` in a subclass that unfolds its own way) |
| `adopt_powered()` | after the previous driver closes, adopt servos already holding with torque on, without writing registers or resetting their goals. Requires matching calibration and normal RAM settings. Existing compensation is inverted into `goal` plan the next movement against both that goal and measured joints. Refuses if any motor is unpowered |
| `sim(floor=None, block=None, pose=None)` | the simulated arm's world `port="sim"` - a surface the tip stops at (m), joints blocked at angles `{"gripper": (12, None)}` - an object in the jaws, the servos put at a pose |
| `model` `pose` `goal` `offsets` `raw` | a `Model` with the arm's calibration and offsets, the pose last reached along the tip (settable: line_to goes on from it), the angles last sent, the offsets, the C arm `raw.tick` `raw.sag` `raw.lag_max` `raw.load_max` `raw.lead_rate` `raw.start_max` |
| `step` `lead` `contact` `table_z` `torque` `folded` `start_pose` | what the arm is doing (the log's and the CSV's name for it; settable), the lead, whether the last press touched, the table for the arm's checks, the torque, whether it stood folded at torque-on, where `home()` goes |

Every move is one call with its data (a point, a chain of poses, the gripper's rate) that the C library runs whole,
its ticks, checks and stops included, and Python waits on it without holding the GIL, so a camera's thread goes on
meanwhile. The same calls can later go to a board over a link.

**A held object.** `follow(..., grip_range=(lo, hi))` checks the gripper's measured position at every tick,
including the settle. Bounds are inclusive percentages, finite and within 0-100; the guarded chain must keep its
gripper goal unchanged. The first reading outside the range raises `GripLost` a subclass of `Fault` It freezes the
five arm joints at their measured positions while keeping the gripper's holding goal, clears the lead and
invalidates `pose` the torque stays on. Catch `GripLost` to lower or recover the object along a newly planned path
before leaving the `with` block, which otherwise folds home. The guard sees a change in grip; it cannot prevent
every drop. Leave it out when opening the jaws on purpose.

## Offsets

The model takes LeRobot's calibrated angle of each joint as the URDF's angle; `offsets` (degrees added to the
calibrated angle, pan to roll) correct a joint whose zero differs from the URDF's. For every program, put them in a
file beside the arm's calibration, with its name and `.offsets` for `.json` (`my_follower.offsets` next to
`my_follower.json`), one joint a line:

```
# degrees: URDF angle = calibrated angle + offset
shoulder_lift=2.3
elbow_flex=-5.9
```

`Arm` and `Model` read it wherever they find that calibration, in any shell or service, and each arm keeps its own;
a recalibrated arm may need them fitted again. `export SO101_OFFSETS="shoulder_lift=2.3,elbow_flex=-5.9"` overrides
the file for one shell (empty: 0 for every joint), and `Arm(offsets={"shoulder_lift": 2.3, ...})` overrides both.
They are 0 unless set; an arm's log says which ones it took and from where.

## Model and Pose

**`Model(stock=False, calibration_file=None, offsets=None)`** the kinematics, no arm needed: the calibration
`Arm` would find and its offsets, else the built-in ranges. `ik(x, y, z, roll=0, gripper=0, pitch=None, near=None)`
returns the least-loaded allowed `Pose` the pose at a given pitch, or with `near=pose` the next pose of a path
close to that one; it raises `Unreachable` when no allowed pose reaches the point. `pose(deg)` is the forward
kinematics with the gravity torques, `problems(pose)` lists why a pose is not allowed, `collides(pose)` names two
parts that come too close. `frames(deg)` gives each link's frame and the tip frame (4x4 by URDF link name,
`gripper_frame_link` the tip), `mesh_points()` each link's surface points in its own frame (about 4 mm apart: the
collision check's), `pan_axis` where the pan axis stands. Settings: `payload` (kg in the jaws), `table_z` `margin`
`gap` `collisions` `base_rule` `offsets` `ranges` set with `set_ranges` `stock=True` is LeRobot's view: the URDF's
limits, no table, no meshes, no offsets.

**`Pose`** `deg` (a dict by joint), `joints` `tip` (m, a numpy array), `pitch` `torque` (N m each servo holds),
`cost` `score` `points` (the elbow, wrist and roll axes and the tip). A Pose does not change:
`model.pose(dict(p.deg, gripper=40))` is the same pose with the jaws open.

**`RobotKinematics(urdf_path=None, target_frame_name="gripper_frame_link", joint_names=None, fallback=True)`**
LeRobot's class with the same calls, `forward_kinematics` and `inverse_kinematics` in URDF degrees. The model is
the library's own SO-ARM100 `so101_new_calib.urdf` so `urdf_path` is taken and not read; `target_frame_name` must
be `gripper_frame_link` and `joint_names` the five arm joints. Where its steps do not get the tip within 1 mm,
`fallback` takes the closed-form pose. After each `inverse_kinematics` call, `error` is the tip's distance from
the target (m) and `steps` the steps taken.

## Fast runs and figures

**`so101ik.fast`** `closed_run(model, points, laps=1, pitch="fast", speed=1, roll=0, gripper=0, name="path")`
plans a closed path of tip points (N x 3 m, about 2 mm apart, the last the first) into a `Run` - `q` (the six
joints every 10 ms), `tips` `parts` (each figure's laps, fastest lap, peak speeds). `pitch` is `"fast"` `"least"`
or degrees (one, or one a point); `Unreachable` if no pose gets round. `join(model, runs)` puts runs one after the
other, `check(model, run)` raises `Fault` if a joint would leave its range less 2 degrees or turn faster than 295
degrees/s or two parts come within 2 cm. `SETTINGS` holds the limits (`vmax` 220 degrees/s `amax` 1500
degrees/s^2 `dt` 0.01 s, the servo's `lag` and `dead` time, `gap` `err_max`); every call takes `settings=` to change
them.

**`so101ik.figures`** lays a figure's coordinates into a plane: `Plane(facing)` `outline(points, size)`
`figure(model, plane, name, points, size, laps)` and `draw(name, points)` the examples' command line:

- `--dry` plans and prints the timing, the arm not opened; `--size` cm, the larger side (24); `--laps` without a stop
  (3); `--speed 0.5` halves every speed, out of the rest pose and back included; `--name` the run's files in
  `outputs/so101ik/`
- `--facing X Y Z` the point the figure's plane faces (m, base frame; by default a viewer 1.5 m in front, 75 cm up).
- `--pitch fast` (the default) takes the gripper pitch along the lap that makes it shortest, `least` the
  least-loaded poses, `facing` the gripper pointed at the `--facing` point's height.
- `--learn N` replays the run N times first, each time correcting the goals by what the joints were off.
- The wrist roll and the gripper stay as the arm stands; with `--dry` 0 unless `--roll` and `--gripper` say.
