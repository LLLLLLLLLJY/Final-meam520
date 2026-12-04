"""Team 14 pick-and-place project. Start from the course final.launch environment."""
import argparse

import numpy as np

from kinematics.calculateFK import FK
from kinematics.IK_position_null import IK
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
        result = run_static(task, team, arm, detector, rospy, clock, deadline=deadline,
                            max_blocks=static_blocks)
        results["static"] = result
        trial.event("static_result", result=result)
        if not result.get("empty", False):
            results["reason"] = "Static phase ended with uncertain gripper state."
            return results
        # An unverified placement no longer stops the match: the next goal scan re-reads the
        # tower before anything else is placed on it (FIXES.md 3).

    from dynamic_pick import move_time
    from static_stack import recover
    from gripper import holding, width_mm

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
            trial.event("dynamic_error", attempt=attempts, error=str(exc), width_mm=width)
            if not np.isfinite(width) or holding(width):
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
    return results


def main(competition=False):
    import rospy
    from core.interfaces import ArmController, ObjectDetector
    from core.utils import time_in_seconds

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", nargs="?", choices=STAGES, default="match")
    parser.add_argument("--hardware", action="store_true", help="use the course hardware in a lab session")
    parser.add_argument("--static-blocks", type=int, choices=range(0, 5), default=3,
                        help="static blocks to stack before the turntable phase (0..4, default 3): "
                             "3 take about 100 s and leave one turntable attempt (a cube on level "
                             "4 scores 3500 against 1750 for a 4th static block); 4 take about "
                             "140 s and leave none in a 180 s match")
    parser.add_argument("--gripper", choices=("course", "width"), default="course",
                        help="course (default): only open_gripper()/close_gripper(), as the handout "
                             "(3.2) allows; width: exec_gripper_cmd open width and grasp force, "
                             "only if the course staff confirm it is allowed")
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
    if not competition and sim == args.hardware:
        raise SystemExit("Mode mismatch: use default in Gazebo, --hardware in the lab.")
    arm_real = ArmController()
    detector_real = ObjectDetector()
    mode = "sim" if sim else "hardware"
    print("Team:", team, "| Environment:", mode, "| Stage:", args.stage, flush=True)
    msg = ("Confirm cube4_static is held above its source and the goal platform is empty."
           if args.stage.endswith("-held") else "Confirm the starting state and empty fingers.")
    input(msg + " Press ENTER to START: ")
    # The clock, perception, scoring decisions and all moves start after ENTER.
    trial = Trial(dict(team=team, stage=args.stage, environment=mode, budget_s=args.seconds,
                       static_blocks=args.static_blocks, gripper=args.gripper),
                  time_in_seconds)
    deadline = trial.start + args.seconds
    arm = TrackedArm(arm_real, trial, deadline, rospy)
    # Pose conventions differ between Gazebo and the hardware vision node (rectangle long axis).
    arm.environment = mode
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


if __name__ == "__main__":
    main()
