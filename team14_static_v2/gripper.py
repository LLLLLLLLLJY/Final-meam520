"""Gripper commands that behave the same in Gazebo and on the Franka hardware.

Why not ArmController.open_gripper() / close_gripper() (see FIXES.md, fixes 1 and 2):
- open_gripper() commands 0.99 * MAX_WIDTH. The Gazebo gripper reports MAX_WIDTH = 0.2 m while
  its fingers stop at 0.08 m, so the command never completes and every call waits out the
  simulator's 5 s action timeout. The Panda hand opens to 80 mm on the real robot as well, so
  asking for 79 mm is the physical maximum on both, and the real gripper's own MAX_WIDTH clamp
  leaves it unchanged.
- close_gripper() is a position move to MIN_WIDTH with no force. On a block the fingers stall,
  so the move cannot finish (5 s timeout in Gazebo), and on hardware a stalled move is reported
  as a failure and does not hold the block with a set force. The course docstring itself says
  good grasping needs a force. exec_gripper_cmd(width, force) runs the grasp action instead,
  which closes until contact and then holds the force.
"""
import numpy as np

OPEN_WIDTH = 0.079    # m, total finger opening; the Panda hand opens to 80 mm
OPEN_MIN_MM = 70.0    # enough clearance for a 50 mm block plus placement error
# Grasp target just below the 50 mm block. On the Franka hand the grasp action reports success
# for 42-52 mm (default +-5 mm epsilon), so a block counts as grasped and the force is held.
# A controller that stops at the commanded width (the Gazebo gripper is a position controller
# that ignores force) leaves an empty gripper at 47 mm, which HELD_MM rejects; the old 38-65 mm
# window accepted it.
GRASP_WIDTH = 0.047   # m
GRASP_FORCE = 50.0    # N, within the Franka hand's 70 N continuous limit
HELD_MM = (48.5, 56.0)  # finger sum that means a 50 mm block is between the fingers


def width_mm(arm):
    fingers = np.asarray(arm.get_gripper_state().get("position", []))
    return float(fingers.sum() * 1000) if fingers.size == 2 else float("nan")


def holding(width):
    return HELD_MM[0] <= width <= HELD_MM[1]


def open_fingers(arm, rospy, clock, timeout=2.0):
    """Open to the physical maximum and wait until the fingers are actually apart.

    The Gazebo action can report success while the fingers are still moving, so poll the
    measured width (bounded) instead of trusting the action result. Returns the width in mm.
    """
    arm.exec_gripper_cmd(OPEN_WIDTH)
    until = clock() + timeout
    width = width_mm(arm)
    while not (width >= OPEN_MIN_MM) and clock() < until and not rospy.is_shutdown():
        rospy.sleep(0.05)
        width = width_mm(arm)
    return width


def grasp_block(arm, rospy, clock, timeout=1.0):
    """Close on a 50 mm block with a holding force. Returns the settled width in mm.

    The action can return while the fingers are still closing (Gazebo reports success within
    10 mm of the target), so wait until two readings 0.1 s apart agree to 0.3 mm (bounded).
    """
    arm.exec_gripper_cmd(GRASP_WIDTH, GRASP_FORCE)
    until = clock() + timeout
    width = width_mm(arm)
    while clock() < until and not rospy.is_shutdown():
        rospy.sleep(0.1)
        latest = width_mm(arm)
        if abs(latest - width) < 0.3:
            return latest
        width = latest
    return width
