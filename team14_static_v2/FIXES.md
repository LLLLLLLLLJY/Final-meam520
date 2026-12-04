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

## Results so far (Gazebo, red, ground truth)

| Run | Code | Score |
|---|---|---|
| `final-match1`, `final-match2` | as shared (`498b53d`) | 1750, 1000 |
| `final-stack1` | static fixes, static only, `width` gripper | 4750 (4 static) |
| `final-match3` | static fixes + untested turntable, 4 static | 4750 (0 turntable attempts) |
| `final-dyn6` | fix 9, turntable only, `width` gripper | 2000 (2 of 2 picks) |
| `final-show1`, `final-show2` | `8881e9e`, 3 static + turntable, `course` gripper | **6500**, **6500** |

Video of `final-show2`, cropped and sped up to sim time (x1.83):
`final_project/media/team14_gazebo_match_6500_realtime.mp4` in the MEAM5200 repo.

## Open items

- Rules: ask on Ed whether `exec_gripper_cmd` is allowed (`--gripper width`); until then the
  default `--gripper course` uses only `open_gripper()` / `close_gripper()`.
- More turntable trials for a real success rate (4 of 4 is a small sample), including cubes near
  45 deg yaw and a faster turntable.
- Blue side: everything above was tested as red only. Mirrored poses are computed, not tested.
- Hardware, first lab slot: grasp width with and without a block and whether `close_gripper()`
  holds a block through a lift (fix 2), rectangle pose axis and names from the real vision node
  (fix 6), real camera coverage from the watch pose (fix 5), the move-time law and the descent
  profile behind the turntable timing (fix 9).
- Ed question for the staff: `vision_cb` ignores the new `type` field and cube/rectangle indices
  collide in block names on hardware (fix 6).

## 中文摘要

- 在 Gazebo 里用真值录制测试。队友原版代码跑了两场：1750 分和 1000 分，都只放上 2 个静态块，转盘 0 块。
- 规则：手册 3.2 只允许 `open_gripper()` / `close_gripper()` 控制夹爪。现在默认只用这两个（`--gripper course`），放在后台线程里执行，靠实测手指宽度判断开合完成；`exec_gripper_cmd` 版本留作 `--gripper width`，等 Ed 上确认。
- 静态阶段：出错不再结束比赛；抓取顺序不再受取整噪声影响；长方块按几何识别；每块移动从 12-13 次降到 8 次；换列阈值改为 0.425 m。只跑静态时 4 块叠成一座塔，4750 分。
- 转盘：观察姿态能看到抓取点前后约 ±60°；按课程的移动时间公式预测每一步；手指对齐方块的面，并把下降时机对准方块到达的时刻（斜 45° 的方块只有约 1 秒窗口）；悬停高度降到 9.5 cm，因为关节空间直线下降在笛卡尔空间是弯的；悬停时用相机单独拟合这块方块的速度；看不到合适的方块就原地等。
- 结果：新转盘代码 4 次尝试 4 次抓到。先叠 3 块静态再抓转盘的完整比赛两场都是 6500 分（转盘方块在第 4 层值 3500 分），所以默认改为 `--static-blocks 3`。
- 待办：Ed 上问夹爪调用；更多转盘试验；蓝方未测；第一次上机核对夹爪、视觉和移动时间。
