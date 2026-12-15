# Team 14 final project: labs/final

Run from this folder, with the course workspace sourced (`core/` comes from it):

```
python final.py            # full match; detects Gazebo or the robot and the team colour
```

`main()` in `final.py` holds the course start block: it moves to `start_position`, prints the
team banner and waits at `Waiting for start... Press ENTER to begin!`. Nothing else moves before
ENTER. The terminal prints the gripper reading before the start (open fingers: about 80 mm) and
the run log directory (`~/meam520_project_runs/<run>/`, `events.jsonl` and `result.json`).

| File | Role |
|---|---|
| `final.py` | entry, start block, match loop (static blocks, then the turntable) |
| `static_stack.py` | static blocks: scan, pick, place, check the tower with the camera |
| `static_pick.py` | single-step stages (`observe`, `pregrasp`, `pick`) and grasp helpers |
| `dynamic_pick.py` | turntable: track a cube, predict its arrival, intercept |
| `perception.py` | camera detections to poses in the robot base frame |
| `gripper.py` | `open_gripper()` / `close_gripper()` and the finger-width check |
| `trial_log.py` | run log |
| `robot_like.py` | Gazebo test option `--perception robot` (camera degraded like the robot's) |

`../../lib/` holds the forward and inverse kinematics the code imports: `calculateFK.py` (FK),
`IK_position_null.py` (IK), and the two files IK needs, `calcJacobian.py` and `calcAngDiff.py`.

Options: `python final.py --help` (stages for step-by-step tests, `--goal-y`,
`--static-blocks`, `--seconds`).
