"""MEAM 5200 final project, Team 14: the course entry, labs/final/final.py.

Run from labs/final/ in the course workspace: python final.py [stage] [options]
The match code is in the other files of this folder; FK and IK are in lib/, as in the course.
"""
import argparse
import sys
from pathlib import Path

import numpy as np

# lib/ and core/ come from the meam520_labs root (on PYTHONPATH in the course setup); the
# fallback finds this repository's lib/ when it is not.
sys.path.insert(1, str(Path(__file__).resolve().parents[2]))
from lib.calculateFK import FK
from lib.IK_position_null import IK
from static_pick import run_debug
from trial_log import TrackedArm, TrackedDetector, Trial


STAGES = ("match", "match-held", "stack", "stack-held", "cycle", "place-held",
          "dynamic", "observe", "pregrasp", "pick", "observe-goal")


def run(stage, team, arm, detector, rospy, clock, trial, deadline, static_blocks=3):
    from static_stack import run_static, place_dynamic
    from dynamic_pick import pick_dynamic

    if stage in ("observe", "pregrasp", "pick"):
        return run_debug(stage, team, arm, detector, rospy, clock)

    if stage not in ("match", "match-held", "dynamic"):
        return run_static(stage, team, arm, detector, rospy, clock, deadline=deadline)

    results = {"dynamic_placements": [], "dynamic_picks": 0}
    if stage != "dynamic":
        # All static blocks first: they are the most reliable points and form the base, and a
        # dynamic cube (value 20) scores most on top. run_static starts a block only if its
        # measured duration still fits before the match deadline; the turntable gets the rest
        # (FIXES.md 7). Was: static phase capped at deadline - 60 s, which cut the 4th block.
        task = "stack-held" if stage == "match-held" else "stack"
        try:
            result = run_static(task, team, arm, detector, rospy, clock, deadline=deadline,
                                max_blocks=static_blocks)
        except RuntimeError as exc:
            # An error outside a block's own try (a scan pose not reached): the turntable
            # phase still runs when the fingers are known to be empty.
            from gripper import fingers
            result = dict(placed=0, released=0, tower=None, reason="static error: " + str(exc),
                          empty=fingers(arm) == "empty")
        results["static"] = result
        trial.event("static_result", result=result)
        if not result.get("empty", False):
            results["reason"] = "Static phase ended with uncertain gripper state."
            return results
        # An unverified placement no longer stops the match: the next goal scan re-reads the
        # tower before anything else is placed on it (FIXES.md 3).

    from dynamic_pick import move_time
    from static_stack import recover
    from gripper import fingers, width_mm

    fk, ik = FK(), IK()
    # Each attempt watches the turntable, waits for one predicted arrival and places the cube.
    # It needs time for at least the watch move, one arrival and a placement (about 11 moves);
    # a failed attempt with empty fingers is recovered and retried (FIXES.md 3, 5).
    attempts = 0
    while not rospy.is_shutdown() and deadline - clock() >= 11 * move_time(arm) and attempts < 8:
        attempts += 1
        trial.event("dynamic_attempt", attempt=attempts)
        try:
            held = pick_dynamic(arm, detector, fk, ik, rospy, clock, team, deadline)
            if held is None:
                trial.event("dynamic_miss", attempt=attempts)
                if stage == "dynamic":
                    break
                continue
            results["dynamic_picks"] += 1
            trial.event("dynamic_grasp", held=held)
            placement = place_dynamic(arm, detector, fk, ik, rospy, clock, team, held, deadline)
        except RuntimeError as exc:
            width = width_mm(arm)
            state = fingers(arm)
            trial.event("dynamic_error", attempt=attempts, error=str(exc), width_mm=width,
                        fingers=state)
            if state != "empty":
                results["reason"] = "Dynamic attempt ended holding a block: " + str(exc)
                break
            recover(arm, fk, ik, rospy, clock)
            continue
        results["dynamic_placements"].append(placement)
        trial.event("dynamic_place", result=placement)
        if not placement.get("empty", False):
            results["reason"] = "Dynamic placement ended with uncertain gripper state."
            break
        if stage == "dynamic":
            break
    results["dynamic_attempts"] = attempts
    if stage != "dynamic" and "reason" not in results and not rospy.is_shutdown():
        # The turntable phase ends when a pick and place no longer fits. A static block is
        # shorter: with empty fingers, what is left of the match goes to the blocks still on
        # the source platform (run_static starts one only if its measured duration fits).
        try:
            if fingers(arm) == "empty":
                extra = run_static("stack", team, arm, detector, rospy, clock, deadline=deadline,
                                   max_blocks=4)
                results["static_after"] = extra
                trial.event("static_after", result=extra)
        except RuntimeError as exc:
            trial.event("static_after_error", error=str(exc))
    return results


def prepare():
    """Everything before the course start block: arguments, ROS node, arm, camera. No motion."""
    import rospy
    from core.interfaces import ArmController, ObjectDetector

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", nargs="?", choices=STAGES, default="match")
    parser.add_argument("--hardware", action="store_true",
                        help="optional check: stop unless this is the robot (detected anyway)")
    parser.add_argument("--static-blocks", type=int, choices=range(0, 5), default=3,
                        help="static blocks to stack before the turntable phase (0..4, default 3): "
                             "3 take about 100 s and leave one turntable attempt (a cube on level "
                             "4 scores 3500 against 1750 for a 4th static block); 4 take about "
                             "140 s and leave none in a 180 s match")
    parser.add_argument("--gripper", choices=("course", "width"), default="course",
                        help="course (default): only open_gripper()/close_gripper(), as the handout "
                             "(3.2) allows; width: exec_gripper_cmd open width and grasp force, "
                             "only if the course staff confirm it is allowed")
    parser.add_argument("--goal-y", type=float, metavar="M",
                        help="distance (m) of the goal platform center from the robot's x axis. "
                             "Default: 0.169 in Gazebo (final.world); 0.214 on hardware, a place "
                             "inside the platform whether it is centered at 0.169 (final.world) or "
                             "0.259 (handout 1.2). Give the real value once it is known")
    parser.add_argument("--perception", choices=("sim", "robot"), default="sim",
                        help="Gazebo only, for tests: robot = detections degraded to resemble the "
                             "robot's camera (robot_like.py)")
    parser.add_argument("--robot-like", default="", metavar="K=V,...",
                        help="settings for --perception robot: mount=red|blue|sim, zoom, noise, "
                             "latency, drop, share=1, seed")
    parser.add_argument("--seconds", type=int, choices=range(30, 301), metavar="30..300", default=180,
                        help="planning time budget in ROS seconds; default qualification is 180")
    args = parser.parse_args(rospy.myargv()[1:])
    import gripper
    gripper.MODE = args.gripper
    rospy.init_node("team14_final", anonymous=True)
    team = rospy.get_param("team", "")
    if team not in ("red", "blue"):
        raise SystemExit("Start the red or blue final-project environment first.")
    sim = bool(rospy.get_param("/use_sim_time", False))
    if args.hardware and sim:
        raise SystemExit("--hardware given, but this is Gazebo (/use_sim_time is set).")
    if args.perception != "sim" and not sim:
        raise SystemExit("--perception robot is a Gazebo test mode.")
    if args.goal_y is not None and not .14 <= args.goal_y <= .27:
        # 0.169 (final.world) and 0.259 (handout 1.2) are inside; from 0.28 on the red arm
        # cannot reach the goal scan pose.
        raise SystemExit("--goal-y is a distance in meters between 0.14 and 0.27.")
    # lib/ must be the team's: the course template's FK.forward returns zeros (docs/FIXES.md 13).
    joints, T0e = FK().forward(np.zeros(7))
    if not np.any(joints) or np.allclose(T0e, np.eye(4)):
        raise SystemExit("lib/calculateFK.py is the course template (FK returns zeros): "
                         "install the team's lib/ next to labs/.")
    arm_real = ArmController()
    detector_real = ObjectDetector()
    mode = "sim" if sim else "hardware"
    print("Team:", team, "| Environment:", mode, "| Stage:", args.stage, flush=True)
    # The raw reading every grasp decision is built on; a bad one no longer stops the match
    # (gripper.check_feedback), but it is the first thing to look at when grasps go wrong.
    raw = arm_real.get_gripper_state()
    print("Gripper state:", raw, "| finger sum (mm):", round(gripper.width_mm(arm_real), 1),
          flush=True)
    return dict(args=args, arm=arm_real, detector=detector_real, team=team, mode=mode)


def play(match):
    """The match itself, from the moment ENTER was pressed: clock, perception and all moves."""
    import rospy
    from core.utils import time_in_seconds
    args, arm_real, detector_real = match["args"], match["arm"], match["detector"]
    team, mode = match["team"], match["mode"]
    from static_stack import GOAL_Y
    goal_y = GOAL_Y[mode] if args.goal_y is None else args.goal_y
    robot_like = None
    if args.perception == "robot":
        from robot_like import RobotLikeDetector, parse
        detector_real = RobotLikeDetector(detector_real, time_in_seconds, **parse(args.robot_like))
        robot_like = detector_real.settings
    trial = Trial(dict(team=team, stage=args.stage, environment=mode, budget_s=args.seconds,
                       static_blocks=args.static_blocks, gripper=args.gripper, goal_y=goal_y,
                       robot_like=robot_like),
                  time_in_seconds)
    deadline = trial.start + args.seconds
    arm = TrackedArm(arm_real, trial, deadline, rospy)
    # Pose conventions differ between Gazebo and the hardware vision node (rectangle long axis);
    # the robot-like test detector follows the hardware's.
    arm.environment = "hardware" if robot_like else mode
    arm.goal_y = goal_y
    detector = TrackedDetector(detector_real, trial)
    print("Run log:", trial.path, flush=True)
    try:
        details = run(args.stage, team, arm, detector, rospy, time_in_seconds, trial, deadline,
                      args.static_blocks)
    except (Exception, KeyboardInterrupt) as exc:
        trial.finish("stopped", {"error": type(exc).__name__ + ": " + str(exc)})
        raise
    trial.finish("finished", details)
    print("Run result:", details)


def main():
    match = prepare()                   # arguments, ROS node, arm, camera; no motion
    arm, team = match["arm"], match["team"]
    if match["args"].stage.endswith("-held"):
        # Gazebo test scene with cube4_static already lifted: moving would drop it.
        input("Confirm cube4_static is held above its source. Press ENTER to START: ")
        return play(match)

    # Course start code (Ed #224): the only motion allowed before the match starts.
    start_position = np.array([-0.01779206, -0.76012354,  0.01978261, -2.34205014, 0.02984053, 1.54119353, 0.75344866])
    arm.safe_move_to_position(start_position) # on your mark!

    print("\n****************")
    if team == 'blue':
        print("** BLUE TEAM  **")
    else:
        print("**  RED TEAM  **")
    print("****************")
    input("\nWaiting for start... Press ENTER to begin!\n") # get set!
    print("Go!\n") # go!

    play(match)                         # the match: clock, perception and every move


if __name__ == "__main__":
    main()
