# Fixes on branch `zhao/sim-fixes`

Changes to the Team 14 final-project code found by running it in the course Gazebo
(`final.launch`, red) with ground-truth recording. Every fix is meant for both Gazebo and the
real Panda; where a hardware behavior is assumed rather than tested, it says so.

Evidence lives in the MEAM5200 repo under `runs/` (one directory per test, with `summary.md`).
Baselines with the code as shared (`498b53d`): `runs/20261130-2221_mac-m5_final-match1`
(1750 points, turntable not spinning) and `runs/20261130-2225_mac-m5_final-match2`
(1000 points, 2 static blocks, 0 dynamic). Scores follow the handout's 25 mm altitude steps.

## 1. Opening the gripper waited 5 s every time

- **Problem.** `ArmController.open_gripper()` commands `0.99 * MAX_WIDTH`. In this interface
  `MAX_WIDTH = 0.2 m` (also stated in the Check-In 2 handout), but the Panda fingers stop at
  80 mm. The command can never complete, so each call waits for the action timeout.
- **Evidence.** Both baselines: every open took exactly 5.0 s; 7 gripper actions = 35 s, 24 % of
  the match. `final_project/tools/gripper_timing.py`: `open_gripper()` 5.00 s even when already
  open, `exec_gripper_cmd(0.08)` 0.00 s.
- **Fix.** `gripper.open_fingers()`: command 79 mm (the physical maximum) and poll the measured
  width until it is at least 70 mm, at most 2 s (Gazebo reports success while the fingers are
  still moving).
- **Hardware.** 79 mm is inside the real hand's range, so the command is valid there too; asking
  for 198 mm on the real hand is out of range.
- **Result.** Single cycle test `runs/20261130-2235_mac-m5_final-cycle1`: opens took 0.9 s and 0.2 s.

## 2. Closing had no force and also waited 5 s

- **Problem.** `close_gripper()` is a position move to `MIN_WIDTH` with no force. On a block the
  fingers stall before the target, so the move cannot complete (5 s timeout in Gazebo). On the
  real hand a stalled move is a failed move and does not hold the block with a set force; the
  course docstring says good grasping needs a force.
- **Fix.** `gripper.grasp_block()`: `exec_gripper_cmd(0.047, 50)` (the grasp action), then wait
  until the width settles. The holding window is now 48.5-56 mm (was 38-65 mm).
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
- **Status: written, not yet run in Gazebo** (the VM went down before the first test).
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
  time. Measure that rate with `final.py dynamic` before changing the default (still 4).
- **Result.** `runs/20261130-2244_mac-m5_final-stack1` (static only, fresh scene): all 4 static
  blocks on one tower in 140 s, ground-truth score **4750**; 33 moves (8.25 per block), about
  33 s per block (was about 50 s); gripper 2.9 s in total (was 35 s). Baseline whole matches:
  1750 and 1000.

## 8. Column switch threshold

- **Problem.** The first column was used while its support was below 0.448 m. The fifth support
  level is 0.45 m, 2 mm away, so measurement noise decided between stacking a sixth block and
  switching columns.
- **Fix.** Switch at 0.425 m, halfway between the 0.40 and 0.45 levels.

## Open items

- Run the rewritten turntable code (fix 5) in Gazebo: `final.py dynamic` on fresh scenes, then
  full matches with `--static-blocks 4` and `3`; pick the default from the measured rates.
- Blue side: everything above was tested as red only. Mirrored poses are computed, not tested.
- Hardware, first lab slot: grasp width with and without a block (fix 2), rectangle pose axis and
  names from the real vision node (fix 6), real camera coverage from the watch pose (fix 5).
- Ed question for the staff: `vision_cb` ignores the new `type` field and cube/rectangle indices
  collide in block names on hardware (fix 6).

## 中文摘要

- 在 Gazebo 里用真值录制跑了队友原版代码两场：1750 分和 1000 分，都只放上 2 个静态块，动态块 0 个。
- 夹爪（第 1、2 条）：原来每次开合都要等满 5 秒超时（一场里占 24% 的时间），而且夹紧时不带力。现在张到 79 mm 并检查张开宽度，夹紧改用 47 mm、50 N 的 grasp 动作；仿真和真机都适用，真机上的宽度需要在第一次上机时核对。
- 静态阶段（第 3、4、6、7、8 条）：出错不再直接结束比赛；去掉了 round(z/0.018) 取整导致的抓取顺序随机；长方块改为按几何关系识别，并按平台分别读取长轴方向（仿真是 x 轴，真机是 z 轴）；每块的移动次数从 12-13 次降到 8 次；换列阈值改为 0.425 m。
- 结果：只跑静态阶段时，4 个静态块全部叠成一座塔，4750 分，用时 140 秒。
- 转盘（第 5 条）：原来的观察位置看不到能抓的方块。新代码换了观察姿态，覆盖抓取点前后约 ±60°，拟合统一的转速，并用实测的移动时间来选目标方块。这部分还没有在仿真里跑过。
- 待定：4 个静态块做完后剩下的时间不够抓一次转盘，要先测出转盘的成功率，再决定是否改成 `--static-blocks 3`。
