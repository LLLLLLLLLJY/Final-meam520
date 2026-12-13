# Fixes on branch `gxzhao`

Changes to the Team 14 final-project code found by running it in the course Gazebo
(`final.launch`, red) with ground-truth recording. Every fix is meant for both Gazebo and the
real Panda; where a hardware behavior is assumed rather than tested, it says so.

Evidence lives in Gaoxiang's private course repo under `runs/` (one directory per test, with
`summary.md`; not shared here, ask for any run named below).
Baselines with the code as shared (`498b53d`): `runs/20261130-2221_mac-m5_final-match1`
(1750 points, turntable not spinning) and `runs/20261130-2225_mac-m5_final-match2`
(1000 points, 2 static blocks, 0 dynamic). Scores follow the handout's 25 mm altitude steps.

**Rules note (2026-12-01).** Handout section 3.2: the only robot commands allowed are
`safe_move_to_position`, `safe_set_joint_positions_velocities`, `safe_move_to_touch`, and
`open_gripper()` / `close_gripper()`. Fixes 1 and 2 first used `exec_gripper_cmd`, which is not on
that list. The default is now `--gripper course` (only `open_gripper()` / `close_gripper()`, each
run in a helper thread while the measured finger width decides when to go on; see fixes 1-2).
`--gripper width` keeps the `exec_gripper_cmd` version for if the staff confirm it on Ed. All
runs before `final-show1` used the `width` version, including the 4750-point static run.

## 1. Opening the gripper waited 5 s every time

- **Problem.** `ArmController.open_gripper()` commands `0.99 * MAX_WIDTH`. In this interface
  `MAX_WIDTH = 0.2 m` (also stated in the Check-In 2 handout), but the Panda fingers stop at
  80 mm. The command can never complete, so each call waits for the action timeout.
- **Evidence.** Both baselines: every open took exactly 5.0 s; 7 gripper actions = 35 s, 24 % of
  the match. `final_project/tools/gripper_timing.py`: `open_gripper()` 5.00 s even when already
  open, `exec_gripper_cmd(0.08)` 0.00 s.
- **Fix.** `gripper.open_fingers()` polls the measured width until it is at least 70 mm (at most
  2.5 s) instead of waiting for the action. `--gripper course` (default): `open_gripper()` runs in
  a helper thread, its 5 s action timeout ends in the background. `--gripper width`: command
  79 mm (the physical maximum) with `exec_gripper_cmd`.
- **Hardware.** 79 mm is inside the real hand's range, so the command is valid there too; asking
  for 198 mm on the real hand is out of range.
- **Result.** Single cycle test `runs/20261130-2235_mac-m5_final-cycle1`: opens took 0.9 s and 0.2 s.

## 2. Closing had no force and also waited 5 s

- **Problem.** `close_gripper()` is a position move to `MIN_WIDTH` with no force. On a block the
  fingers stall before the target, so the move cannot complete (5 s timeout in Gazebo). On the
  real hand a stalled move is a failed move and does not hold the block with a set force; the
  course docstring says good grasping needs a force.
- **Fix.** `gripper.grasp_block()` waits until the measured width settles instead of waiting for
  the action. `--gripper course` (default): `close_gripper()` in a helper thread (it keeps
  squeezing until its action ends); holding window 40-56 mm, an empty close goes to 0 mm.
  `--gripper width`: `exec_gripper_cmd(0.047, 50)` (the grasp action); holding window
  48.5-56 mm (was 38-65 mm).
- **Hardware, course mode.** Whether `close_gripper()` (a move to 0 mm, no force) holds a block
  firmly on the real hand is not known here; check the width and a lift at the first lab slot.
- **Why 47 mm.** The real grasp action reports success within +-5 mm of the target, so a 50 mm
  block (42-52 mm) counts as grasped and the force is held. Gazebo's gripper is a position
  controller that ignores force and stops at the target, so an empty gripper ends at 47 mm; the
  new window rejects that, the old one would have accepted it. A turntable miss is therefore
  "narrower than a block", and only "wider than a block" is treated as ambiguous.
- **Hardware assumption to check at the robot.** That the hand holds a 50 mm block with 50 N and
  that an empty grasp ends below 48.5 mm. Print the width after a grasp in the first lab slot.
- **Result.** `runs/20261130-2235_mac-m5_final-cycle1`: grasp 0.3 s, block held through transport, placement verified.

## 3. One error ended the whole match

- **Problem.** Any `RuntimeError` (IK failure, a pose not reached, a block not re-seen from the
  pre-grasp view) propagated out of `run()` and stopped the match; a missed grasp or a block not
  confirmed from the pre-grasp view `break`s the static loop; an "unverified" placement made
  `final.py` skip the whole dynamic phase. In a 180 s match that throws away the remaining time.
- **Fix.** `static_stack.run_static` catches errors per block: with empty fingers it opens, backs
  straight up (`recover`) and moves on, at most 2 tries per block; with a block still held it
  makes one more placement attempt; it stops only when the finger state is unknown, a block is
  held after a failed placement, or the match time is over. The dynamic loop in `final.py`
  follows the same rule. Placements are verified by the next goal scan (`GoalBook`), and an
  unverified one no longer stops anything.
- **Hardware.** Behaviour only; the recovery moves are short vertical moves from the current pose.

## 4. The pick order depended on rounding noise

- **Problem.** Blocks were ordered by `round(z / 0.018)`. A block on the platform has its centre
  at 0.225 m, and 0.225 / 0.018 = 12.5 is exactly a rounding boundary, so tiny height noise put
  the rectangle and the loose cubes in different "layers" at random and the rectangle preference
  did nothing.
- **Evidence.** Match 1 picked the rectangle second, match 2 picked a cube second.
- **Fix.** An explicit test: a block resting on another block has its centre above 0.25 m
  (0.275 vs 0.225). Order: resting block first, then the rectangle, then the rest.
- **Result.** `runs/20261130-2244_mac-m5_final-stack1`: upper cube, then the rectangle, then the
  two loose cubes, as intended.

## 5. The turntable camera never saw a catchable cube

- **Problem.** The watching pose put the camera's wide image axis along the turntable radius, so
  it covered only about 25 cm of the ring: from 16 deg before the intercept to 52 deg after it
  (for the counter-clockwise Gazebo turntable). Every visible cube had just passed the intercept
  or was about to; any ETA under 5 s was pushed a full turn (about 155 s) and then rejected by
  the 37 s limit. Each attempt also lost 5 s to the gripper timeout (fix 1).
- **Evidence.** `runs/20261130-2225_mac-m5_final-match2`: both attempts saw no candidate while
  the next cubes were 18.6 s and 15.7 s away, out of view. The team's angle and speed estimates
  themselves agreed with ground truth.
- **Status:** run in Gazebo on 2026-12-01; the first runs found the timing and grasp problems
  in fix 9, which replaces the intercept described below.
- **Fix.** `dynamic_pick.py` rewritten around three steps.
  - Watch from a raised pose turned 90 deg (tool y, the wide image axis, along base x): at
    (0, 0.70, 0.50) the Gazebo camera sees the ring from -150 to -30 deg, i.e. +-60 deg around
    the intercept in both directions, about 26 s of warning at 0.04 rad/s.
  - Fit one angular speed across all tracked blocks (they share one turntable; rectangles count
    for the fit), with the sign from the data, then propagate every cube to the intercept.
  - Choose the earliest cube whose arrival is at least two measured move durations plus 1.5 s
    away (watch -> hover, hover -> grasp) and leaves time to place it; no fixed 5 s rule.
  - Hover, refine the arrival from the hover camera, start the descent one measured move
    duration plus 0.3 s before arrival, grasp with force 0.15 s before. Of the face-aligned
    finger orientations, the one closing most nearly radially is tried first, so the pads sit on
    both sides of the cube's path.
- **Hardware.** No Gazebo-only quantity is used: the camera pose comes from
  `get_H_ee_camera()`, the speed and direction from detections, the timing from measured moves.
  The watch pose was chosen with the Gazebo camera (78 x 49 deg); a narrower real camera sees a
  shorter arc (my estimate: about +-45 deg for a 69 deg lens), still more than the time needed;
  check the real camera's coverage at the first lab slot (`final.py dynamic --hardware`).

## 6. Rectangles on the real robot

- **Problem.** Two things the code relied on hold only in Gazebo. (a) Names: the hardware vision
  callback (`core/interfaces.py`, `vision_cb`) names every block `cube<index>_static/dynamic`,
  so no name contains "rect". (b) Long axis: the code grasps across pose axis x; the Gazebo
  spawner makes x the 100 mm side, but the hardware vision node (`getBlockPose.py`,
  `make_rect_offsets`) makes the block's **z** axis the long side. On the robot the fingers would
  straddle the 100 mm side with a 79 mm opening and come down on the block.
- **Fix.** `find_rectangles`: the static rectangle is also found by geometry, as the block directly
  under the upper cube (the handout guarantees that layout). `rect_rotation` reads the long axis
  per environment (x in Gazebo, z on hardware; `final.py` passes the environment) and skips the
  block if that axis is not horizontal instead of guessing.
- **Also.** Upstream (11/22) added a `type` field to the hardware `BlockDetection` message, but
  `vision_cb` ignores it, and cube and rectangle indices both start at 0, so a cube and a
  rectangle can arrive under the same name. `scan` now drops a name whose samples spread over
  more than 3 cm instead of averaging two blocks. **Raise on Ed:** ask the staff to use `type` in
  `vision_cb` (course code, not ours to edit). Dynamic rectangles cannot be told apart from cubes
  on hardware until then; the code skips blocks inside 0.212 m radius, which excludes them in
  Gazebo (r about 0.19) but is an assumption about the real layout.
- **Check.** Synthetic poses in the VM: geometry finds the rectangle under hardware-style names,
  and the finger axis is perpendicular to the long side under both conventions.

## 7. Moves per block

- **Problem.** Every `safe_move_to_position` takes about 3.6 s whatever its length (0.08 rad:
  3.53 s, 0.89 rad: 3.72 s, `runs/20261130-2235_mac-m5_final-cycle1`), so the number of moves
  sets the pace. One static block took 12-13 moves.
- **Fix.** 8 moves per block: one 12 cm descent instead of two steps; one lift straight to the
  transfer height instead of two; the goal view is the transfer waypoint, followed by a 35 mm
  approach and the placement (no 105 mm stage); no separate trip back to the goal view to verify
  (the next goal scan does it); no side view on the first placement when the platform is
  expected to be empty. The speed of the robot is not changed (rules).
- **Hardware.** The single 12 cm descent is a joint-space move between two IK solutions seeded
  from each other; its deviation from vertical is a few mm against 14 mm of clearance per side.
  The lift and the retreat stay vertical so a placed or neighbouring block is not dragged.
- **Time split.** The static phase used to stop starting blocks at `deadline - 60 s - 18 s`
  (t = 102 s), which cuts the 4th static block (it starts around t = 106 s). Now a block is started
  whenever its measured duration (8 moves + 5 s) still fits; the turntable gets the remaining time.
  Static blocks first because they are the reliable points and the base; a dynamic cube is worth
  twice as much per unit height, so it belongs on top.
- **Open decision (match 3).** A full match after these fixes (VM run of 2026-11-30, logs not yet
  copied off the VM) released all 4 static blocks and then made **0** turntable attempts: 4 static
  blocks take about 140 s, and one attempt needs about 41 s (watch, a cube at least 9 s away,
  about 26 s to place). `final.py --static-blocks 3` stops after 3 static blocks so the turntable
  gets about 70 s. My estimate: a dynamic cube on level 4 scores 3500 against 1750 for the 4th
  static cube, so `--static-blocks 3` pays off if a turntable attempt succeeds more than half the
  time.
- **Decision (2026-12-01): default `--static-blocks 3`.** With the turntable code of fix 9 every
  attempt so far picked its cube (4 of 4: `final-dyn6` 2/2, `final-show1` 1/1, `final-show2` 1/1);
  a small sample, but well above the 50 % break-even. Both full matches with 3 static blocks then
  the turntable scored **6500** (`runs/20261201-0345_mac-m5_final-show1`,
  `runs/20261201-0354_mac-m5_final-show2`) against 4750 for 4 static blocks.
- **Result.** `runs/20261130-2244_mac-m5_final-stack1` (static only, fresh scene): all 4 static
  blocks on one tower in 140 s, ground-truth score **4750**; 33 moves (8.25 per block), about
  33 s per block (was about 50 s); gripper 2.9 s in total (was 35 s). Baseline whole matches:
  1750 and 1000.

## 8. Column switch threshold

- **Problem.** The first column was used while its support was below 0.448 m. The fifth support
  level is 0.45 m, 2 mm away, so measurement noise decided between stacking a sixth block and
  switching columns.
- **Fix.** Switch at 0.425 m, halfway between the 0.40 and 0.45 levels.

## 9. Turntable intercept: timing, finger orientation, waiting

Found in the first Gazebo runs of fix 5 (2026-12-01, red, fresh scenes, ground truth from
`/gazebo/model_states` and `/joint_states`; `analyze_match.py` now prints where the target cube
really was at the planned arrival, at the end of the descent and at the grasp).

- **9a. Move time was a median of unlike moves.** The descent was started one "measured move"
  before the cube's arrival, the median of the last moves. Those included two 5.7 s wrist turns,
  while the descent itself took 3.6-4.0 s, so the fingers came down 2 s early, onto the cube
  (`runs/20261201-0254_mac-m5_final-dyn1`: cube lifted 9 mm and pushed 10 mm, then
  "Commanded pose was not reached"). The course move lasts
  `max_j(max(|dq_j| / v_j, 0.5)) / 0.15` s plus settling (`franka_interface` `arm.py`,
  `_speed_ratio = 0.15`), i.e. a fixed minimum for any joint step below 0.5 s at full joint speed.
  **Fix:** `TrackedArm` records each move's joint step with its duration; `predict_move` uses the
  median of this run's short moves plus `(step - 0.5) / 0.15` for long ones (checked against the
  logs: 3.61 s predicted vs 3.5-3.7 s for short moves, 5.59 vs 5.66 s for the wrist turn).
- **9b. Face-aligned fingers stand in the cube's path.** A cube's faces are at a random angle
  (here -42 to +25 deg) to the turntable radius. With the closing axis along a face normal, one
  pad is in the swept path unless the faces are radial, so early fingers land on the cube.
  Closing radially instead never touches the path (open pads at +-39.5 mm, a cube sweeps at most
  +-35.4 mm), but in Gazebo the jaws do not square a yawed cube: 18 deg stayed 15 deg, 42 deg did
  not turn and jammed at 71.7 mm (`runs/20261201-0310_mac-m5_final-dyn3`, widths 56.7, 56.0,
  71.7 mm, all rejected). **Fix:** fingers aligned to the faces again, with the descent timed:
  an aligned pad meets a face once the cube is more than `GAP / |sin psi|` along its path from the
  centre, the pads are below cube-top height for about the last 1.0 s of the descent, and that
  interval plus the 0.5 s of closing is centred on the arrival (the descent ends 0.25 s after
  it). `GAP` is 7.5 mm: 14.5 mm open clearance less 3 mm path bend, 2 mm radius error and 2 mm for
  the cube's size and pose. Every yaw keeps at least 0.35 s of slack each side at 0.041 rad/s;
  a cube with less (faster turntable) is skipped.
- **9c. The descent bends.** The descent is a straight line in joint space. From 0.15 m above the
  grasp the hand is 5.4 mm off the vertical in the last 35 mm (FK of the IK pair), about 10 mm in
  Gazebo, and a pad landed on a cube's top (`runs/20261201-0325_mac-m5_final-dyn5`, second
  attempt). From 0.095 m it is 2.3-3.0 mm (0.07 m: 1.3-1.5 mm). **Fix:** hover at 0.095 m (0.07 m
  if unreachable).
- **9d. One speed for all blocks.** The turntable's speed drifts by a few per cent within a match
  (0.040-0.043 rad/s in one run) and a cube can slip on it (one ran 8 % slow,
  `runs/20261201-0302_mac-m5_final-dyn2`); with the watch-pose speed the planned arrival was
  1.4 s early. **Fix:** from the hover, the camera on the upstream side (it sees the cube about
  10 s ahead) tracks the target, fits its own angular speed once the track spans 3 s, and
  updates the arrival until 0.6 s before the descent. Was: updates over 3 s were rejected, which
  kept a gate 3.4 s late once (`runs/20261201-0320_mac-m5_final-dyn4`).
- **9e. Waiting.** With no reachable cube in view the attempt ended and the arm went round
  again. **Fix:** stay at the watch pose and keep tracking (up to 40 s) until a cube's arrival
  leaves time for the two moves; ignore arrivals more than 35 s away (a cube that has just passed
  is predicted a full turn ahead, seconds off, and once blocked the arm for 130 s). Another
  tracked block that would pass under the open pads during the intercept rules a cube out.
- **9f.** After a good grasp the arm no longer rises to the hover first; `place_dynamic` lifts
  and checks for a slip (one move saved).
- **Hardware.** Nothing here reads Gazebo state. Assumed and to check at the first lab slot: the
  same 0.15 speed ratio and minimum move time (the median adapts, the slope does not), the
  descent profile behind the 1.0 s pad lead, and the gripper reaching 79 mm open. On the real
  gripper the jaws may square a yawed cube, which only helps.

## 10. What only held in Gazebo (first lab slot, 2026-12-07)

- **Problem.** On the robot the camera stops seeing a block as the gripper comes close, so a
  grasp that waits for a close view never happens (teammate's report from the first lab slot).
  The code had more of the same kind: places where it relied on something Gazebo gives and the
  robot does not. There is one lab slot left and nothing can be measured before it, so none of
  the fixes below uses a number measured or guessed for the robot.
- **What the course files say about the robot's camera** (read, not measured):
  `config/calibration_camera{1,3,4}.yaml` give 800 x 448 px with f = 611-630 px, i.e. about
  65 x 39 deg, against 78 x 49 deg in Gazebo (`franka_panda.xacro`); `core/interfaces.py` mounts
  it 30 mm (red) or 60 mm (blue) beside the tool point, 42 mm in Gazebo. From the old pre-grasp
  (tool 12 cm above the block) the block's tag then needs 54 mm (red) or 84 mm (blue) of image
  half-width and has 52 or 58 mm: outside the picture on both robots, inside it in Gazebo.
- **10a. The grasp no longer needs a close view** (`static_stack.pick_static`). The source scan
  gives the grasp position. On the way down the camera, not the tool, is put straight above the
  block (`perception.look_position`, from `get_H_ee_camera()`), 0.20 m from its top face; if the
  block is seen there its position and yaw replace the scan's, otherwise the scan's are used
  and the arm goes down anyway. Was: `RuntimeError("Block not confirmed from the pre-grasp
  view")`, two tries, block skipped.
- **10b. Scan poses put the camera, not the tool, over the platform** (`capture`). From the old
  fixed source pose the robots' cameras miss a 25 mm (red) or 40 mm (blue) strip of the static
  platform. Both scan poses are now computed from the camera mount, 0.48 m above the surface.
  If that view shows nothing to pick while blocks should be left (the platform starts with 4),
  four views beside the center are tried before the static phase ends.
- **10c. A block is a place, not a name** (`perception.group`, `Spots`, `GoalBook`,
  `dynamic_pick.track_key`). `vision_cb` names every block `cube<index>_...`, so a cube and a
  rectangle of the same index share a name on the robot. The old scan dropped both ("ambiguous
  name"); the old bookkeeping would have taken the rectangle for the cube already moved, left
  the tower's rectangle out as "the block in the gripper", and mixed two turntable blocks into
  one track. Detections are now clustered in space; tries, rectangles, the released block and
  the tower top are remembered by position; the block in the gripper is the detection at the
  tool point; a turntable detection continues the track it is next to.
- **10d. Heights come from the 50 mm layers**, not from the measured z (`perception.snap_z`):
  grasp height, tower support and release height. The handout (3.3) names the table height as a
  prior; a tag's depth is its noisiest coordinate, and a block set down 1 cm low presses into
  the tower. The turntable grasp height is the turntable's.
- **10e. Orientation is one yaw angle modulo 90 deg**, averaged over the frames whose pose is a
  block lying on a face (`perception.flat_yaw`, `summarize`); frames with a tilted pose (a
  flipped tag solution) do not count. Was: the last frame's rotation.
- **10f. The descent is checked before it is made** (`static_stack.descend`). A course move is a
  straight line in joint space; coming down from the close look it drifts up to 5.6 mm along
  the closing axis in its last 22 mm with the blue mount (2.8 mm in Gazebo). The path is run
  through FK first and a waypoint 4 cm above the block is added when the drift exceeds 3 mm.
- **10g. The tower stands in the middle of the goal platform**, and where the platform is, is
  an open question. The handout (1.2) puts the goal 0.731 m from the world x axis, 0.259 m from
  the robot, and the code stacked at x - 50 mm, y = 0.259. `final.world` puts the goal platform
  0.169 m from the robot (mirror of the static platform), so in Gazebo the tower stood 10 mm
  from the platform's edge. Now: columns at the center and 85 mm beyond it; y = 0.169 in Gazebo;
  on hardware y = 0.214, where a block is at least 55 mm inside the platform under either
  description; `--goal-y` sets it once someone has seen the table.
- **10h. Turntable: decide at the watch pose, as late as possible** (`pick_dynamic`). Was: leave
  for the hover as soon as a cube was chosen (up to 35 s ahead) and let the hover camera
  correct the arrival. From the hover the robots' cameras see the cube for its last few cm or
  not at all. Now the arm stays at the watch pose, where the camera looks straight down on the
  intercept, refitting every pass, and leaves when the two moves plus 1.5 s are all that is
  left: the arrival is predicted about 10 s ahead instead of up to 35. A hover view, when there
  is one, still replaces the prediction (the cube is recognised by its circle and arrival
  time, not its name).
- **10i. Turntable fit that survives noise** (`robust_line`, `fit_turntable`, `eta_sigma`).
  Median-slope start, one trimmed least-squares pass, noise judged by the robust spread (was:
  one sample 8 mm off dropped the block). A cube tracked 3 s or more gets its own speed at the
  watch pose (was: only at the hover). Each arrival comes with a standard deviation, and a
  cube is taken only if the safe interval holds twice that plus 0.3 s; otherwise the arm keeps
  watching, which shrinks it. A track is fitted over its last 5 s, and over 10 or 20 s only
  while the longer stretch shows the same speed and radius (`fit_recent`): in `final-h1` a cube
  slid 10 mm outward over 11 s on the turntable and its whole-track speed read 15 % high, which
  put the gate 16 mm early; the last 5 s were within 1 %.
- **10l. The arrival's uncertainty says what the track can support, and how sure the arm has to
  be depends on the time left** (`eta_sigma`, `pick_dynamic`). The common speed was taken as
  good to 5 % however short the tracks behind it: in `final-h2` (robot-like camera) a cube was
  taken 2.4 s after it came into view, on a speed 14 % high, and stood 22 mm short of the tool
  when the descent ended (it was still grasped, 15 mm off centre). The common speed now carries
  its standard error from the fits, and the best estimate of the match serves later attempts
  (`arm.turntable_speed`). The arrival has to fit the safe interval with twice its standard
  deviation to spare while the match leaves time for another pick and place after this one,
  and with once when it does not: a qualification match (180 s) leaves the turntable about
  40 s after three static blocks, and a cube passed over then is a cube not scored.
- **10j. The cube is at the tool point when the pads meet it** (`close_lag_s`). Centring the
  pads' whole time at cube height on the arrival left the cube 7 mm past the tool when the
  fingers had closed (more on a faster turntable). When the cube's yaw leaves room, the closing
  is now centred on the arrival, so a timing or calibration error has the same 20 mm of pad on
  either side; a yawed cube keeps the old centring, never more than 8 mm past.
- **10k. A view that starts too close** (`watch_shifted`). If cubes come into view too late
  for the two moves (a narrower camera, a faster turntable), the watch pose moves upstream by
  the distance the cube covers in the missing time, at most 0.10 m, and stays there for the
  rest of the match.
- **10m. From a review of the changes above** (read-only reviewer, checked with the repo's FK
  and IK). (1) With the red robot's camera mount the extra source view 60 mm toward +x has no IK
  solution, and a scan pose not reached ended the match with a traceback: an extra view is now
  tried at half its offset and then left out, and an error escaping the static phase leaves
  the turntable phase running when the fingers are empty (`final.run`). (2) `--goal-y` is
  limited to 0.14-0.27 m: from 0.28 on the red arm cannot reach the goal scan pose. (3) If the
  move to the hover overruns so far that the cube has passed, the arrival wrapped a full turn
  and the arm waited out the match there: now `turntable_passed`, next attempt. (4) A place
  (`Spots`) is a spot on the platform plus a layer, not a 3D distance with the measured z.
  (5) A close-look yaw replaces a scan yaw that came from no flat frame, whatever the jump.
  (6) Static and turntable blocks are told apart by where they are (source platform, turntable
  ring and height), not by `_static` / `_dynamic` in the name: upstream `getBlockPose.py` as
  checked in does not show which way the lab's node sets that flag.
- **10n. A grasp is not judged while the fingers are still closing** (`gripper.grasp_block`).
  Two width readings 0.1 s apart that agree were taken as the settled width. In `final-h10`
  they agreed at 57.7 mm, 0.4 s after the close request, with the fingers still moving: "closed
  on nothing", block released and picked again, 23 s lost and with them the turntable. Closing
  fingers end on a block or shut, so equal readings wider than a held block (56 mm) now mean
  wait, up to the same 1.5 s.
- **10o. The end of the match is not spent waiting** (`final.run`). The turntable phase ends
  when a pick and place (about 36 s) no longer fits; in five of eleven matches on 2026-12-07 it
  ended without a cube and the arm stood still for the last 38 s. A static block takes 33 s:
  with empty fingers the match now goes back to the blocks left on the source platform
  (`static_after`; `run_static` starts one only if its measured duration fits).
- **10p. The speed's error is measured by leaving out one stretch of the track at a time**
  (`slope_spread`, a delete-one-block jackknife over four stretches; `eta_sigma` uses it). In
  `final-h11` a cube was taken 3 s after it came into view on a speed 28 % high with a stated
  arrival uncertainty of 0.3 s, and the fingers closed 30 mm from it. Ground truth: the cube
  moved steadily; four camera samples in a row were 0.45 s late (the arm at rest), which a
  3 s line fit turns into speed while its residuals stay small. Replayed on that log the
  uncertainty is now 2.6 s and the cube is passed over; on tracks of 11 s and more it is
  0.03-0.2 s as before. Errors that last a while (a delay that changes, a cube that slips)
  are what the robot's camera is likelier to have than Gazebo's.
- **Test tools.** `robot_like.py` (`final.py --perception robot --robot-like mount=blue,...`)
  degrades Gazebo's detections toward the robot's: its mount, a tag-based field of view from
  the course calibration (and narrower), noise, flipped tag poses, dropped frames, a mount
  calibration error, the robot's names and block axes, delay, and `near` (nothing reported
  closer than a distance: the teammate's observation). `selftest.py` runs the match logic
  against a kinematic world with those cameras, without ROS: 31 cases (static stack, the
  lab-slot debug steps and the turntable, both sides, six cameras, turntable up to 0.09 rad/s),
  all passing; with the camera
  blind below 0.30 m the close look sees 0 of 4 blocks and all 4 are still stacked.
- **Not covered, and still unknown until the lab slot.** The real gripper (fix 2), the real
  move durations (fix 9), calibration errors beyond about 1 cm, a turntable more than twice as
  fast as Gazebo's with a camera narrower than calibrated (no attempt is made then), and
  telling a turntable rectangle from a cube (fix 6). The stated uncertainty of a track
  shorter than about 1 s is too small (`final-h8`: speed 19 % off against a stated 8.7 %). In
  Gazebo the cube was 22-26 mm from the tool point at the planned arrival in three matches
  (h2, h8, h9: short tracks, a cube sliding on the turntable) and was grasped each time; all
  three cubes were within 17 deg of square to the fingers. (Before 10p; with it, such tracks
  are passed over.)
- **Gazebo** (ground truth; `robot-like` is `final.py --perception robot`, runs in the MEAM5200
  repo under `runs/20261207-*_mac-m5_final-h*`). With the camera that reports nothing closer
  than 0.30 m, on the blue robot's mount and 20 % narrower than calibrated, the close look saw
  0 of 3 static blocks in both matches and all 3 were stacked both times: the first lab slot's
  failure no longer stops a grasp. Full table below: 15 scored 180 s matches, the static
  stack complete in all of them, a turntable cube in 10. Of the 5 without: no usable cube in the
  turntable's 40 s (h3, h4, h12), a grasp misread as empty (h10, fixed in 10n), a turntable
  grasp that missed on a 3 s track (h11, fixed in 10p).

## 11. A finger-width reading that stops the match (testing day, 2026-12-12)

- **Problem.** On Panda-Robot-4 every `final.py` run ended right after ENTER, before the first
  move: `'reason': 'start requires empty fingers'`, then `Static phase ended with uncertain
  gripper state.` The fingers were open and empty. `run_static` refused to start unless the
  finger sum from `get_gripper_state()['position']` was finite and outside 40-56 mm. The raw
  reading was not printed, so whether it was NaN (the course `get_gripper_state()` returns `{}`
  when the ArmController has no gripper, `core/interfaces.py`) or a finite value in that window
  is **not known**. Every later grasp and release decision used the same reading and the same
  stop-when-unknown rule (`static_stack.py`, `dynamic_pick.py`, `final.py`), so skipping only the
  start check would have moved the stop to the first grasp.
- **Fix.** `gripper.py` has a width-feedback flag. With feedback (default, and what Gazebo
  gives) nothing changes. The run goes **blind** for good when the open hand does not read
  between 70 and 85 mm at the start (`check_feedback`; the hand opens to 80 mm), or a reading
  is NaN, or a reading stays within 0.5 mm through a whole close (at the open width) or a whole
  open (below it). Blind: the fingers are taken to be where they were last commanded, each
  gripper call waits for its action thread (bounded by the same timeouts) instead of a width,
  every grasp is assumed to hold its block, and the camera's tower check (unchanged) decides
  what counts as placed. A missed grasp then costs one empty carry, after which the block is
  still on the source and is tried again. `fingers(arm)` ("held" / "empty") replaces the
  open-coded width tests at every decision.
- **Seen at a glance.** `final.py` prints the raw gripper state and finger sum before the START
  prompt; `gripper_check` and `gripper_blind` events record it in the run log, and a blind run
  prints one `WARNING: gripper width not usable (...)` line.
- **Checked offline only** (mac-m5, no Gazebo: the VM was not reachable). `selftest.py`: the
  31 earlier cases unchanged and 10 new ones (reading true / missing / half-scale / frozen, both
  sides, plus two turntable picks blind), 41 of 41 pass. A full `final.run("match")` against
  the same world, blind with 0, 1 and 2 forced missed grasps: the match runs its full time,
  3 or 4 blocks end on the goal, no early stop. **Not checked:** Gazebo, the robot, how long the
  real hand's open/close actions take (blind mode waits for them, up to 2.5 s / 1.8 s as before).

## 12. Course updates before the competition (2026-12-12)

- **Start block (Ed #224, 2026-12-10).** The TAs run `python final.py` in `labs/final/` and
  check that `final.py` contains the start code's block: `arm.safe_move_to_position(start_position)`,
  the team banner, `input("\nWaiting for start... Press ENTER to begin!\n")`, `print("Go!\n")`.
  Any other motion before that `input()` disqualifies. Our entry had its own prompt and no start
  move. Now `labs/final/final.py` contains the block word for word in `main()`, between
  `prepare()` (arguments, ROS node, arm, camera, the gripper reading; no motion) and `play()`
  (clock, perception and every move); the Gazebo `*-held` stages skip the start move. Submission (same post): a zip with `labs/` and `lib/`, Gradescope
  by 2026-12-12 23:59; elimination teams may update at lunch.
- **Vision node and interface (upstream `4b5d135`, 2026-12-11 "rectangular updates").**
  `getBlockPose.py` now relabels a rectangle's frame by `H_FIX_RECT` so its long side is the pose
  x axis, "matches the sim model"; `core/interfaces.py` names blocks by the type the node sends,
  so rectangles arrive as `rect<i>_static` / `rect<i>_dynamic` (before: all `cube<i>_*`, long
  side on z). `rect_rotation` used z on hardware, which on the new node is vertical for a lying
  rectangle: the rectangle was skipped (offline: 3 layers instead of 4). Now the long side is x
  for Gazebo and for any detection named `rect*`, z only for a rectangle found by geometry under
  all-`cube` names (the old node). Both node versions are in `robot_like.py` (`node=1211`) and
  `selftest.py` (two new cameras): 49 of 49 pass. Assumption: the robot machines run the
  node and the interface from the same commit; a mix would pick the wrong axis.
  Also in that commit: `H_ee_camera` on hardware is now one value for both robots (the former
  red value); the code reads it through `get_H_ee_camera()` and needs no change.
- **Gripper (Ed #227, 2026-12-11).** The TAs changed `open_gripper` on the robot machines (no
  team change needed) and may shorten `close_gripper`'s 15 s wait; no calls to `arm._gripper`
  or franka_interface internals. The code calls only `open_gripper()` / `close_gripper()`
  (default `--gripper course`), each in a helper thread, and does not wait for an action to
  return while it has a usable width; blind (section 11) it waits at most 2.5 s / 1.8 s.
- **Checked** (mac-m5, offline): the entry run end to end against `selftest`'s world with ROS,
  `core.interfaces` and `core.utils` stubbed, course gripper mode, hardware and sim, readings
  true / missing / half / frozen: one move (start position) and no gripper command before
  ENTER, the match after it. All files parse as Python 3.8 (Ubuntu 20.04). **Not checked:**
  Gazebo (VM unreachable) and the robot.

## 13. Layout of the course repository (2026-12-12)

- **Problem.** The team code sat in `team14_static_v2/` with its own `final.py`, a launcher
  `final.py` and `competition_entry.py` that had to sit beside it, `install.sh`, and FK/IK in
  `team14_static_v2/kinematics/`. None of these names is the course's, so the team could not tell
  what to copy where, and the submission (`labs/` + `lib/`, Ed #224) did not map onto it.
- **Now.** `labs/final/final.py` is the one entry (the course start block in `main()`), the match
  modules sit beside it, FK/IK are in `lib/` under the course's file names, and the offline tools
  are in `tools/` (not submitted). The submission zip is `labs/` and `lib/` as they are in the
  repository. `final.py` puts the repository root on `sys.path` after its own folder, so it uses
  this `lib/` whether or not the course workspace is on `PYTHONPATH`; `core/` comes from the
  course. It detects Gazebo or the robot (`--hardware` is now an optional check). Removed:
  the launcher, `competition_entry.py`, `install.sh` (no install step: run in place), committed
  `__pycache__` files. Imports `kinematics.*` -> `lib.*`.
- **Submission contents (later the same day).** Only what runs goes into `labs/` and `lib/`:
  `lib/` holds the dependency closure of the two imports the match code makes (`FK` from
  `calculateFK`, `IK` from `IK_position_null`, which needs `calcJacobian` and `calcAngDiff`);
  no other lab code is used. This log moved to `docs/` and the Chinese operating notes were
  dropped (English course); `labs/final/README.md` describes the folder. `final.py` checks
  before any motion that `lib/` is not the course template, whose `FK.forward` returns zeros.
- **Checked** (mac-m5): `tools/selftest.py` 49/49; the zip unpacked into a fresh directory and
  run end to end with stubbed ROS, using only the zip's `labs/final/` and `lib/` (checked by
  module paths): start move only before ENTER, then the match. Python 3.8 syntax for all files.

## Results so far (Gazebo, ground truth; red unless marked)

| Run | Code | Score |
|---|---|---|
| `final-match1`, `final-match2` | as shared (`498b53d`) | 1750, 1000 |
| `final-stack1` | static fixes, static only, `width` gripper | 4750 (4 static) |
| `final-match3` | static fixes + untested turntable, 4 static | 4750 (0 turntable attempts) |
| `final-dyn6` | fix 9, turntable only, `width` gripper | 2000 (2 of 2 picks) |
| `final-show1`, `final-show2` | `8881e9e`, 3 static + turntable, `course` gripper | **6500**, **6500** |
| `final-h1` | section 10 (a-k), Gazebo camera | **6500** (turntable cube 16 mm short at the gate, sliding cube, led to 10i) |
| `final-h2` | same, robot-like camera: red mount, shared names | **6500** (22 mm short at the gate, led to 10l) |
| `final-h3` | same, robot-like: blue mount, 20 % narrower, blind below 0.30 m | 3000 (close look 0 of 3, all stacked; no turntable cube) |
| `final-h4` | same, **blue side**, Gazebo camera | 3000 (no turntable cube in its 40 s) |
| `final-h5` | 10a-10l, camera of `final-h3` | **6500** (close look 0 of 3; cube 0.8 mm from the tool at the gate) |
| `final-h7` | 10a-10l, **blue side**, robot-like: blue mount, shared names | **6500** (4.9 mm at the gate) |
| `final-h8` | 10a-10m, camera of `final-h2` | **6500** (cube taken 0.8 s after it came into view, 22.7 mm short at the gate) |
| `final-h9` | 10a-10m, **blue side**, Gazebo camera | **6500** (sliding cube, 26.2 mm past at the gate) |
| `final-h10` | 10a-10m, Gazebo camera | 3000 (first grasp misread as empty, 23 s lost, led to 10n) |
| `final-h11` | 10a-10n, Gazebo camera | 3000 (turntable grasp missed by 30 mm on a 3 s track, led to 10p; idle end, led to 10o) |
| `final-h12` | 10a-10n, **blue side**, camera of `final-h3` | 3000 (no turntable cube in its 40 s) |
| `final-h13` | 10a-10p, Gazebo camera | **6500** (cube at 43 deg yaw, 5.2 mm short at the gate) |
| `final-h14` | 10a-10p, **blue side**, robot-like: blue mount, shared names | **6500** |
| `final-h15` | 10a-10p, robot-like: red mount, shared names | **6500** (cube at -38 deg yaw, 5.2 mm short at the gate) |
| `final-h16` | 10a-10p, Gazebo camera | **6500** (5.4 mm short at the gate) |
| `final-h17` | 10a-10p, `--static-blocks 1 --seconds 80` to make the turntable phase time out | 1750 (10o: second static block placed after the turntable phase; 250 without) |

Video of `final-show2`, cropped and sped up to sim time (x1.83):
`final_project/media/team14_gazebo_match_6500_realtime.mp4` in the MEAM5200 repo.

## Open items

- Rules: ask on Ed whether `exec_gripper_cmd` is allowed (`--gripper width`); until then the
  default `--gripper course` uses only `open_gripper()` / `close_gripper()`.
- The turntable gets about 40 s of a 180 s qualification match after three static blocks: one
  pick and place, and whether a cube with a usable track and a clear path arrives in it is
  chance (3 of the 15 matches on 2026-12-07 had none). `--static-blocks 2` would leave time for
  a second one at the price of the third static block; not tried. With 10o a match without a
  turntable cube should end with the fourth static block on the tower (4750 instead of 3000);
  the fall-back ran in an 80 s test (`final-h17`), not yet at the end of a 180 s match.
- Hardware, last lab slot, in the order of the `final.py` stages: `observe` (block count, names, yaw),
  where the goal platform is (`--goal-y`, fix 10g), `pregrasp` and `pick`, then whether
  `close_gripper()` holds a block through a lift (fix 2), the move-time law and the descent
  profile behind the turntable timing (fix 9). Nothing in section 10 was run on a robot.
- Ed question for the staff: `vision_cb` ignores the new `type` field and cube/rectangle indices
  collide in block names on hardware (fix 6).

## 14. A close that cannot move is a missed grasp, not a dead reading (2026-12-12)

- **Problem.** Robot day, second machine: the arm went down, a pad came down on the cube, the
  fingers did not close and the arm went back up. With a pad resting on the block the fingers
  cannot move, so the width stays at the open width through the close. Section 11 read exactly
  that as "the width does not follow the commands" and switched the whole run to blind mode,
  throwing away a live reading on the first bad grasp.
- **Cause of the offset (offline, not confirmed on a robot).** `tools/selftest.py` world, blue
  robot's camera mount, interface reporting the red mount (course commit 4b5d135 gives both
  teams one `H_ee_camera`): the grasp is 15-20 mm off across the pads and a pad lands on the
  cube; the static phase places nothing. Extrinsic sweep, red robot: an error of 15 mm along
  the camera y axis already puts a pad on the cube; x and z tolerate 15-20 mm.
- **Fix.** `grasp_block` no longer goes blind when the width stays open: it logs
  `close_did_not_move` and the grasp fails as a miss. `recover()` (after lifting) calls
  `check_live`: if the width has never followed a command this run, it closes once in free air.
  Fingers that move mean the reading is live (keep it); still the same width means the reading
  does not follow (go blind, as section 11). An open that stays below 70 mm still goes blind at
  once, since nothing between the fingers stops an open.
- **Cost.** A frozen reading is now found one missed grasp later (selftest `reading frozen`:
  6 grasps for 4 layers instead of 4).
- **Tests.** `selftest.py` `pads` cases (World `pads="block"`: a pad on a block stops the
  fingers): the reading stays in use, at most one probe. 51 of 51 cases pass.

## 15. Camera mount check at the first close look (2026-12-12)

- **Problem.** Course commit 4b5d135 (2026-12-11) gives both robots one `H_ee_camera` (the old
  red value); the old blue value differed by 30 mm in x, 16 mm in y, 16 mm in z. If the blue
  robot's camera did not move, every position it reports is off by about 34 mm. Offline
  (selftest world, blue mount, red value reported): 0 grasps, 0 layers in either team's run.
  Sweep with the red robot: 15 mm along the camera y axis already puts a pad on the cube.
- **Method.** Reversal, as in metrology: at the first close look the tool turns 90 deg about its
  own axis and looks at the same block again. A mount translation error delta shows up as
  `R @ delta` in the first look and `R @ Rz(90) @ delta` in the second, so
  `R.T @ (p1 - p2) = (I - Rz(90)) @ delta` gives delta in x and y (z does not change with the
  turn and is not observable this way; static grasp heights come from the layer grid anyway).
  If the block is lost in the turned view (it is sqrt(2)|delta| off the image center, and the
  image is 448 px tall) the arm looks again 15 cm higher. delta is applied when 8-50 mm (an error under 10 mm does not hurt a grasp, and the
  estimate itself is off by 3-7 mm in the robot-like cameras): the
  detector's `get_H_ee_camera` is replaced by the corrected one for the rest of the run
  (scans, look positions, turntable). A cube keeps the turned rotation for the grasp (the same
  grasp); a rectangle turns back. Runs once (twice if the first try fails).
- **Ambiguous names.** The old vision node gives a rectangle the index of a cube (fix 6), so one
  tag name can be two blocks; the estimate from two different blocks was 12-20 mm of nonsense
  in the robot-like cameras. The check skips a block whose name is reported at two places in
  either view and tries the next one.
- **Results (offline).** Blue robot with the red value: 4 layers, delta estimated
  (-28, 17), (-32, 17), (-33, 9), (-26, 9) mm against a true (-30, 16) mm. Correct mount:
  estimate 1.2 mm, not applied, cost 5-11 s. Shifts of 15-25 mm in x or y: corrected, 4 layers.
  selftest 51 of 51.
- **Match cost (offline, 180 s matches, final.run).** Correct mounts, 5 cameras x 2 teams: 3
  static + 1 turntable cube in all 10, with and without the check. Blue robot with the single
  course mount: 0 blocks without, 2 static with.
- **Not known.** Whether the robots' cameras were re-mounted to match the one value, and how
  far a real tag pose's errors (rotation flips, depth) bias the estimate. `MOUNT_CHECK = False`
  at the top of `static_stack.py` turns it off.

## 16. Turntable height from the camera, checked against the platforms (2026-12-12)

- **Problem.** Ed #232 (2026-12-12, a team, no staff answer yet): the real turntable is well
  below the simulated 0.200 m. The turntable grasp used the nominal height, and detections more
  than 30 mm from it were dropped (`HEIGHT_GATE`). Offline, turntable 20 mm lower: every grasp
  closes above the cube's middle and misses (0 turntable cubes, 5-6 attempts); 40 mm lower:
  no detection passes the gate (0 turntable cubes).
- **Method.** Every ring detection's measured center height is kept (`_heights`). The camera's
  own z error is measured on the platforms: bottom-layer blocks in every platform scan
  (`perception.GROUND`) against the nominal 0.225 m; their median difference is taken off the
  turntable median. The measured height replaces the nominal one, for the gate and the grasp,
  when it is 10 mm or more away, the spread is under 8 mm, there are 20 or more samples, the
  bias is known (3 or more bottom-layer blocks), the grasp stays at or above 0.06 m (the course
  safety layer refuses any move with the gripper below 0.05 m), and it is not above nominal
  plus 50 mm. Printed once: `Turntable cubes measured at z = ...`.
- **Results (offline, full matches, 300 s).** Turntable -20 mm: 0 -> 2 turntable cubes on the
  goal; -40 mm: 0 -> 2; nominal: unchanged (2). Estimates within 1-2 mm of the truth in the
  Gazebo-like and robot-like cameras. Blue robot with the single course mount (camera z 16 mm
  off): nominal turntable kept; -30 mm measured 0.196 m (true 0.195). selftest 51 of 51.
- **Assumes** the static platforms are at the nominal height. If they are not, the turntable
  estimate is off by the same amount (and so are the static grasps, which use the layer grid).

## 17. Tower height with the camera's z error; release on contact; never end holding (2026-12-12)

- **Found in Gazebo** (course VM, red, camera mount reported 30 / -16 / +16 mm off by a test
  wrapper; the mount check of section 15 corrected x, y to within 0.1 mm). The bottom block on
  the goal read 0.209 m instead of 0.225 m (the z part of the mount error, which section 15
  cannot see). `tower()` only took blocks above 0.21 m, so the tower looked empty; the
  fallback to the verified top used its raw height; the rectangle was lowered to 0.266 m
  instead of 0.281 m and pressed into the cube. The move stopped 6 mm above its target, the
  Cartesian check failed twice, and `run_static` returned "holding after failed placement",
  which ends the match: at 78 of 180 s, score 1750.
- **Fix 1.** `perception.level(z)` takes the camera's z error (`ground_bias`, section 16) off
  a measured height; `tower()` uses it for its floor (now 0.19 m) and for the layer it snaps
  to, and so does the verified-top fallback.
- **Fix 2.** The last 35 mm of a placement stopping short straight above the spot (0-35 mm
  above, within 8 mm in x, y) counts as contact: release there (`place_contact`).
- **Fix 3.** If the second placement also fails with the block still held and the tool is
  over the goal platform below 0.45 m, release it there (`dropped_on_goal`) and go on with
  the match. Not when the hold is deliberate (height limit, no time left).
- **Tests.** selftest 51 of 51 (the offline world has no contact, so it cannot show the
  original failure).
- **Gazebo, course VM, 2026-12-12, 180 s matches, ground-truth score from /gazebo/model_states**
  (submission zip run from its own folder; faults injected by a test wrapper, not submitted):

  | Match | Code | Score | Notes |
  |---|---|---|---|
  | red, normal | 69b10d7 | 4750 | 4 static; mount check 0.0 mm, not applied; turntable timing miss |
  | red, mount 30/16/16 mm off | 69b10d7 | 1750 | check found (-30.08, +16.39); ended at 78 s holding (this section) |
  | red, no finger reading | 69b10d7 | 6500 | blind from the first open; 3 static + 1 turntable |
  | red, mount 30/16/16 mm off | af7a33d | 4750 | 4 static |
  | blue, normal | af7a33d | 4750 | turntable controller failed to start (sim), 4 static |
  | red, frozen finger reading | af7a33d | 3000 | one wasted grasp, probe, blind; no time left for the turntable |
  | red, mount off, check disabled | af7a33d | 2250 | pads came down on the rectangle 3 times, match went on |
| red, normal | af7a33d | 6500 | 3 static + 1 turntable; mount check 0.0 mm; a rospy thread traceback after `Run result` at exit (shutdown noise) |


## 18. Ed #229 rectangle turn on hardware; turntable may sit above the simulated one (2026-12-12, 23:00)

- **Ed #229 (staff, 2026-12-11).** On hardware the vision node reports a rectangle turned
  90 deg about the vertical: "if the real block long axis is on world X, the reported long
  axis is on world Y". Teams asked for the node to stay as it is; the course getBlockPose.py
  (upstream 4b5d135) marks its `H_FIX_RECT` "WRONG" and gives a z rotation as the fix.
  `rect_rotation` now turns the reported x axis by 90 deg about z for a `rect*` detection on
  hardware (`static_stack.RECT_HW_TURN = True`; set False if the node is fixed). Gazebo is
  unchanged. The robot-like camera of node 12-11 now reports rectangles turned the same way.
  Offline, 180 s, node 12-11 cameras: without the turn the rectangle is never placed (3 static,
  no turntable cube, red and blue); with it, 3 static + 1 turntable cube in both.
- **Ed #232 (staff answer 2026-12-12 21:19, 22:12).** The turntable was raised on a box of
  about 0.1 m and "sits higher than the table surface". `table_z` accepted measured heights
  only up to 50 mm above nominal; now up to `TABLE_ABOVE` = 150 mm (ring detections up to
  180 mm are recorded). Offline, 300 s, turntable +50 mm and +100 mm, Gazebo-like and node
  12-11 cameras: height measured to the mm, 1-2 turntable cubes placed.
- selftest 51 of 51.
- Gazebo check (course VM, 2026-12-12): the 3 rectangles' true poses from /gazebo/model_states,
  turned 90 deg about z as Ed #229 describes, through the hardware branch: fingers across the
  50 mm side for all 3 with `RECT_HW_TURN = True`, across the 100 mm side with False.
