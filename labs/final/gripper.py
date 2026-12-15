"""Gripper commands for Gazebo and the Franka hardware, in two modes (final.py --gripper).

"course" (default): only ArmController.open_gripper() / close_gripper(), the gripper commands
the handout allows (section 3.2: the ONLY robot commands allowed are the safe_* moves and
open_gripper()/close_gripper()). Both calls block until their action ends. In Gazebo that is
always the 5 s action timeout: open_gripper() asks for 0.99 * MAX_WIDTH = 0.198 m while the
fingers stop at 0.08 m, and close_gripper() asks for 0 m, which a block between the fingers
prevents. So each call runs in a helper thread and the measured finger width says when the
fingers are open or closed on the block; the action finishes in the background (FIXES.md 1, 2).

"width": exec_gripper_cmd(0.079) to open and the grasp action exec_gripper_cmd(0.047, 50 N) to
close; no timeouts and a set holding force on hardware, but exec_gripper_cmd is not on the
handout's list. Use it only if the course staff confirm it is allowed.
"""
import threading

import numpy as np

MODE = "course"       # "course" or "width"; set from final.py --gripper

OPEN_WIDTH = 0.079    # m, total finger opening in "width" mode; the Panda hand opens to 80 mm
OPEN_MIN_MM = 70.0    # enough clearance for a 50 mm block plus placement error
# "width" mode grasp target just below the 50 mm block. On the Franka hand the grasp action
# reports success for 42-52 mm (default +-5 mm epsilon), so a block counts as grasped and the
# force is held. A controller that stops at the commanded width (the Gazebo gripper is a
# position controller that ignores force) leaves an empty gripper at 47 mm, which the window
# below rejects.
GRASP_WIDTH = 0.047   # m
GRASP_FORCE = 50.0    # N, within the Franka hand's 70 N continuous limit
# Finger sum that means a 50 mm block is between the fingers. "width" mode: an empty grasp
# stops at 47 mm, so the window starts above it. "course" mode: an empty close goes to 0 mm.
HELD_MM = (48.5, 56.0)
HELD_MM_COURSE = (40.0, 56.0)

_pending = []         # helper threads still waiting for their gripper action

# Width feedback (FIXES.md 11). True: grasp, release and "fingers empty?" decisions use the
# measured finger width. False ("blind"): the width cannot be trusted on this robot, so the
# fingers are taken to be where they were last commanded, each command waits for its gripper
# action instead of a width, every grasp is assumed to hold its block, and only the camera's
# check of the tower (unchanged) decides what counts as placed. A run starts with feedback and
# goes blind for good when the open hand does not read as open, or a reading is NaN or stays
# frozen through a whole finger command. Was: any such reading stopped the match.
FEEDBACK = True
OPEN_MAX_MM = 85.0    # the Panda hand opens to 80 mm; a wider reading is not the finger gap
FROZEN_MM = 0.5       # a reading that moves less than this through a command is not live
_last = "open"        # last finger command sent: "open" or "close"
_live = False         # the width has followed a finger command at least once this run
_stuck = False        # the last close left the width at the open width (blocked, or not live)


def held_mm():
    return HELD_MM_COURSE if MODE == "course" else HELD_MM


def width_mm(arm):
    try:
        fingers = np.asarray(arm.get_gripper_state().get("position", []), dtype=float)
    except (TypeError, ValueError, AttributeError):
        return float("nan")
    return float(fingers.sum() * 1000) if fingers.size == 2 else float("nan")


def holding(width):
    low, high = held_mm()
    return low <= width <= high


def feedback():
    return FEEDBACK


def _note(arm, kind, **data):
    trial = getattr(arm, "trial", None)
    if trial is not None:
        trial.event(kind, **data)


def go_blind(arm, why):
    """Stop using the finger width for the rest of this run."""
    global FEEDBACK
    if FEEDBACK:
        FEEDBACK = False
        print("WARNING: gripper width not usable ({}). Continuing without it: grasps are "
              "assumed, the camera checks every placement.".format(why), flush=True)
        _note(arm, "gripper_blind", why=why, raw=repr(arm.get_gripper_state()))


def fingers(arm):
    """'held' or 'empty': is a block between the fingers?

    With feedback, from the width (a NaN reading ends feedback). Blind, from the last command.
    """
    if FEEDBACK:
        width = width_mm(arm)
        if np.isfinite(width):
            return "held" if holding(width) else "empty"
        go_blind(arm, "no finger positions")
    return "held" if _last == "close" else "empty"


def check_feedback(arm, rospy, clock):
    """Open the fingers at the start of a match and decide whether their width can be used.

    The operator confirms empty fingers at the START prompt, so an open hand that does not read
    as open is a reading problem, not a held block: the match goes on blind instead of stopping
    (it stopped before the first move on the robot, testing day 2026-12-12). Returns the width.
    """
    raw = arm.get_gripper_state()
    width = open_fingers(arm, rospy, clock)
    _note(arm, "gripper_check", raw=repr(raw), opened_mm=width, feedback=FEEDBACK)
    if FEEDBACK and not OPEN_MIN_MM <= width <= OPEN_MAX_MM:
        go_blind(arm, "open hand reads {:.1f} mm".format(width))
    return width


def _wait_action(rospy, clock, until):
    """Blind: wait for the newest gripper action to end (bounded)."""
    thread = _pending[-1] if _pending else None
    while thread is not None and thread.is_alive() and clock() < until and not rospy.is_shutdown():
        rospy.sleep(0.05)


def _in_background(command):
    """Run a blocking gripper call in a helper thread; returns at once."""
    _pending[:] = [t for t in _pending if t.is_alive()]
    thread = threading.Thread(target=command, daemon=True)
    thread.start()
    _pending.append(thread)


def open_fingers(arm, rospy, clock, timeout=2.5):
    """Open and wait until the fingers are actually apart (bounded). Returns the width in mm.

    The Gazebo action can report success while the fingers are still moving, and in "course"
    mode it never completes before its 5 s timeout, so poll the measured width instead.
    """
    global _last
    before = width_mm(arm)
    if MODE == "course":
        _in_background(arm.open_gripper)
    else:
        arm.exec_gripper_cmd(OPEN_WIDTH)
    _last = "open"
    until = clock() + timeout
    if not FEEDBACK:
        _wait_action(rospy, clock, until)
        return width_mm(arm)
    width = width_mm(arm)
    while not (width >= OPEN_MIN_MM) and clock() < until and not rospy.is_shutdown():
        rospy.sleep(0.05)
        width = width_mm(arm)
    if not np.isfinite(width):
        go_blind(arm, "no finger positions after an open")
    elif abs(width - before) >= FROZEN_MM:
        _followed()
    elif width < OPEN_MIN_MM:
        # Nothing between the fingers stops them opening: the reading did not follow.
        go_blind(arm, "width stayed at {:.1f} mm through an open".format(width))
    return width


def _followed():
    global _live
    _live = True


def grasp_block(arm, rospy, clock, timeout=1.5):
    """Close on a 50 mm block. Returns the settled width in mm.

    Waits until two readings 0.1 s apart agree to 0.3 mm (bounded), after at least 0.3 s so the
    fingers have started to move. In "course" mode the close keeps squeezing in the background.
    Two equal readings wider than a held block are not an end state (closing fingers stop on a
    block or shut): the width did not refresh in between, or the fingers paused. Gazebo,
    2026-12-07 (`final-h10`): 57.7 mm read twice 0.4 s after the close request was taken for an
    empty grasp, and the retry cost 23 s.
    """
    global _last
    before = width_mm(arm)
    if MODE == "course":
        _in_background(arm.close_gripper)
        start = clock()
        while clock() < start + 0.3 and not rospy.is_shutdown():
            rospy.sleep(0.05)
    else:
        arm.exec_gripper_cmd(GRASP_WIDTH, GRASP_FORCE)
    _last = "close"
    until = clock() + timeout
    if not FEEDBACK:
        _wait_action(rospy, clock, until)
        return width_mm(arm)
    width = width_mm(arm)
    while clock() < until and not rospy.is_shutdown():
        rospy.sleep(0.1)
        latest = width_mm(arm)
        if abs(latest - width) < 0.3 and latest <= held_mm()[1]:
            if abs(latest - before) >= FROZEN_MM:
                _followed()
            return latest
        width = latest
    if not np.isfinite(width):
        go_blind(arm, "no finger positions after a close")
    elif abs(width - before) >= FROZEN_MM:
        _followed()
    elif width >= OPEN_MIN_MM:
        # Still at the open width: either a pad sits on the block and the fingers cannot move
        # (robot, 2026-12-12), or the reading does not follow. check_live() tells them apart
        # once the arm has lifted; until then this is a missed grasp (FIXES.md 14).
        global _stuck
        _stuck = True
        _note(arm, "close_did_not_move", width_mm=width, reading_live=_live)
    return width


def check_live(arm, rospy, clock):
    """After a close that did not move the fingers, with the arm lifted clear: close once in
    free air. Fingers that move mean the reading is live and the close was blocked by the
    block (a pad on top of it: the grasp position was off); fingers that still read the same
    mean the reading does not follow, and the run goes blind (section 11)."""
    global _stuck
    stuck, _stuck = _stuck, False
    if not (FEEDBACK and stuck) or _live:
        return
    _note(arm, "gripper_probe")
    grasp_block(arm, rospy, clock)
    _stuck = False
    if not _live:
        go_blind(arm, "width did not follow a close in free air")
    open_fingers(arm, rospy, clock)
