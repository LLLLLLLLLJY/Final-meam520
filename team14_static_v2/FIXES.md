# Fixes on branch `zhao/sim-fixes`

Changes to the Team 14 final-project code found by running it in the course Gazebo
(`final.launch`, red) with ground-truth recording. Every fix is meant for both Gazebo and the
real Panda; where a hardware behavior is assumed rather than tested, it says so.

Evidence lives in the MEAM5200 repo under `runs/` (one directory per test, with `summary.md`).
Baselines with the code as shared (`498b53d`): `runs/20261130-2221_mac-m5_final-match1`
(1778 points, turntable not spinning) and `runs/20261130-2225_mac-m5_final-match2`
(1016 points, 2 static blocks, 0 dynamic).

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
