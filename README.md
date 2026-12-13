# MEAM 5200 Final Project · Team 14

The Panda stacks blocks on its team's goal platform: the static blocks first, then cubes from
the turntable. A match runs for up to 180 seconds of ROS time.

## Layout (same as the course repository `meam520_labs`)

```
labs/final/final.py        course entry: python final.py (the course start block is in main())
labs/final/static_stack.py static blocks: scan, pick, place, check the tower with the camera
labs/final/static_pick.py  single-step stages (observe, pregrasp, pick) and grasp helpers
labs/final/dynamic_pick.py turntable: track, predict the arrival, intercept
labs/final/perception.py   camera detections -> poses in the robot base frame
labs/final/gripper.py      open/close and the finger-width check (with a fallback without it)
labs/final/trial_log.py    run log under ~/meam520_project_runs/
labs/final/robot_like.py   Gazebo test camera that behaves like the robot's
labs/final/README.md       what each file does
lib/                       FK and IK the code imports (calculateFK, IK_position_null) and the
                           two files IK needs (calcJacobian, calcAngDiff); no other lab code
tools/selftest.py          offline check of the match logic, no ROS (not submitted)
tools/sim_display.py       Gazebo display tuning (not submitted)
docs/FIXES.md              what changed and why (not submitted)
```

The Gradescope submission is a zip of `labs/` and `lib/` exactly as they are here.
`core/` (ArmController, ObjectDetector) comes from the course workspace.

## Run

In the course VM or a lab computer, with the course workspace sourced:

```bash
source ~/meam520_ws/devel_isolated/setup.bash
roslaunch meam520_labs final.launch team:=red      # Gazebo only; team:=blue for the other side
```

In a second terminal, from this repository:

```bash
source ~/meam520_ws/devel_isolated/setup.bash
cd labs/final
python3 final.py
```

`final.py` uses this repository's `lib/`, so nothing has to be copied into the course
workspace. It detects Gazebo or the robot and the team colour, moves to the course start
position, and waits at `Waiting for start... Press ENTER to begin!`. The terminal prints the run
directory; `events.jsonl` holds motion and perception events, `result.json` the outcome.

Offline check (no ROS): `python3 tools/selftest.py`.
