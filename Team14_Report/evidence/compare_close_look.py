"""Matched, synthetic unit test of two unmodified pick_static routines.

Usage: python3 compare_close_look.py PATH_TO_OLD_REPO PATH_TO_NEW_REPO > close_look.csv
Requires NumPy. The repositories should be at 06d8985 and 0833dba respectively.
Each version runs in a separate process. The *toy* world and ideal camera for
both come from the newer repository. This never connects to ROS or a robot.
"""
import collections
import csv
import pathlib
import subprocess
import sys

FIELDS = ("version", "side", "seed", "close_view", "source_error_mm", "outcome",
          "target_held", "close_calls", "waypoints", "reason")


def run_impl(which, repo, shared):
    # Modules such as gripper and static_stack come from the selected checkout.
    # The newer tree supplies the test-only modules missing in the old checkout.
    shared = pathlib.Path(shared).resolve()
    root = pathlib.Path(repo).resolve() / ("team14_static_v2" if which == "old" else "labs/final")
    sys.path[:0] = [str(root), str(shared / "tools"), str(shared), str(shared / "labs/final")]
    import gripper
    import static_pick
    import static_stack
    import selftest
    for module in (static_stack, static_pick, gripper):
        assert pathlib.Path(module.__file__).parent == root
    gripper.MODE = "width"  # synchronous mock gripper of selftest.World only

    class Occluded(selftest.Camera):
        def get_detections(self):
            return []

    writer = csv.writer(sys.stdout, lineterminator="\n")
    for side in ("red", "blue"):
        for seed in range(10):
            for visible, bias in [(True, 0), (False, 0), (False, 10),
                                  (False, -10), (False, 16), (False, -16)]:
                if which == "new":
                    # setup resets the mount check and gripper state between trials.
                    world, _ = selftest.setup(side, "gazebo-like", seed=seed)
                else:
                    world = selftest.World(team=side, seed=seed)
                world.q = static_stack.view_pose(side).copy()
                name = "cube4_static"
                source = world.static[name].copy()
                R = static_pick.grasp_rotation(source)
                source[:3, 3] += (bias / 1000) * R[:, 1]
                camera = (selftest.Camera if visible else Occluded)(world)
                kwargs = dict(refine=static_pick.grasp_rotation) if which == "new" else {}
                why, outcome = "", "held"
                try:
                    static_stack.pick_static(world, camera, world.fk, selftest.IK(),
                                             world, world.clock, name, source, R, **kwargs)
                    if world.held != name:
                        outcome = "wrong or empty"
                except RuntimeError as exc:
                    why = str(exc)
                    outcome = "no confirmation" if "not confirmed" in why else "other error"
                except AssertionError as exc:
                    why, outcome = str(exc), "mock sweep violation"
                writer.writerow([which, side, seed, "ideal" if visible else "empty", bias,
                                 outcome, int(world.held == name), len(world.grasps),
                                 sum(k == "descent_waypoint" for k, _ in world.trial.events), why])


if __name__ == "__main__":
    if len(sys.argv) == 5 and sys.argv[1] == "--run":
        run_impl(*sys.argv[2:])
    elif len(sys.argv) == 3:
        writer = csv.writer(sys.stdout, lineterminator="\n")
        writer.writerow(FIELDS)
        for label, path in zip(("old", "new"), sys.argv[1:]):
            output = subprocess.check_output([sys.executable, "-B", __file__, "--run",
                                              label, path, sys.argv[2]], text=True)
            counts = collections.Counter()
            for row in csv.reader(output.splitlines()):
                writer.writerow(row)
                counts[(label, row[3], abs(int(row[4])), row[5])] += 1
            for key, count in counts.items():
                print(*key, count, file=sys.stderr)
    else:
        sys.exit(__doc__)
