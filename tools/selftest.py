"""Offline check of the match logic against a small kinematic world (no ROS, no Gazebo).

    python3 tools/selftest.py      all cases (from the repository root, or anywhere)
    python3 tools/selftest.py -v   also print each run's events

The world has the handout's layout, an arm that reaches every commanded pose after the course
move time, a gripper that holds a block only if it closes on it squarely, and a camera that
reports every block. The camera is then degraded by robot_like.RobotLikeDetector, so the same
match code runs against several cameras: Gazebo-like, the red and blue robots' mounts with
noise and shared names, and cameras narrower than the course calibration says. It answers one
question before a lab slot: does the logic still stack and intercept when the camera is not
Gazebo's? It says nothing about the real arm, gripper or turntable.

The "reading" cases give the match a finger-width reading that is missing, on another scale or
frozen (FIXES.md 11): the match must go on without it and still stack and intercept.
"""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]      # repository root: labs/final/ and lib/
sys.path[:0] = [str(ROOT / "labs" / "final"), str(ROOT)]
import gripper
import static_stack
from lib.calculateFK import FK
from lib.IK_position_null import IK
from perception import SURFACE_Z, flat_yaw, rot_z, yaw_gap
from robot_like import MOUNT, RobotLikeDetector
from trial_log import joint_step

VERBOSE = "-v" in sys.argv
NEUTRAL = np.array([0., 0., 0., -np.pi / 2, 0., np.pi / 2, np.pi / 4])


class Log:
    def __init__(self):
        self.events = []

    def event(self, kind, **data):
        self.events.append((kind, data))
        if VERBOSE:
            print("   ", kind, {k: (np.round(v, 3).tolist() if isinstance(v, (np.ndarray, float)) else v)
                                for k, v in data.items()})

    def last(self, kind):
        return next((d for k, d in reversed(self.events) if k == kind), None)


class World:
    """Blocks, clock, arm and gripper. Also the arm and rospy objects the match code is given."""

    def __init__(self, team="red", omega=.04, seed=0, goal_y=.169, reading="true", pads="raise",
                 table_dz=0.):
        rng = np.random.default_rng(seed)
        self.table_z = .225 + table_dz             # turntable cube centers (Ed #232: lower IRL)
        self.reading = reading
        # pads="block": a pad that comes down on a block stops there and the fingers cannot
        # close (the robot, 2026-12-12) instead of failing the test.
        self.pads, self.blocked, self.pad_hits = pads, False, 0
        self.side = 1 if team == "red" else -1
        self.t, self.q, self.width, self.held = 0., NEUTRAL.copy(), .08, None
        self.fk, self.omega = FK(), omega
        self.trial, self.environment, self.goal_y = Log(), "hardware", goal_y
        self.move_durations, self.move_log, self.grasps = [], [], []
        self.static, self.dynamic = {}, {}
        src = np.array([.562, -self.side * .169])
        spots = [src + [-.07, -.06], src + [.06, -.07], src + [0., .06]]
        yaws = rng.uniform(-np.pi, np.pi, 4)
        self.static["rect3_static"] = self.pose(spots[2], .225, yaws[0])
        self.static["cube4_static"] = self.pose(spots[2] + rot_z(yaws[0])[:2, 0] * .02, .275, yaws[1])
        self.static["cube1_static"] = self.pose(spots[0], .225, yaws[2])
        self.static["cube2_static"] = self.pose(spots[1], .225, yaws[3])
        for i, a in enumerate(np.linspace(0, 2 * np.pi, 6, endpoint=False) + rng.uniform(0, 1)):
            self.dynamic["cube{}_dynamic".format(i + 5)] = (a, rng.uniform(.215, .27), rng.uniform(-.7, .7))

    @staticmethod
    def pose(xy, z, yaw):
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = rot_z(yaw), [xy[0], xy[1], z]
        return T

    def tool(self):
        return self.fk.forward(self.q)[1]

    def blocks(self):
        out = dict(self.static)
        center = np.array([0., self.side * .99])
        for name, (a0, r, yaw) in self.dynamic.items():
            a = a0 + self.omega * self.t
            out[name] = self.pose(center + r * np.array([np.cos(a), np.sin(a)]), self.table_z, a + yaw)
        if self.held:
            T = out[self.held].copy()
            T[:3, 3] = self.tool()[:3, 3] - [0, 0, .003]
            out[self.held] = T
        return out

    # --- rospy -----------------------------------------------------------------------------
    def sleep(self, dt):
        self.t += dt

    def is_shutdown(self):
        return False

    def clock(self):
        return self.t

    # --- arm ---------------------------------------------------------------------------------
    def get_positions(self):
        return self.q.copy()

    def safe_move_to_position(self, q):
        q = np.asarray(q, float).reshape(7)
        step = joint_step(self.q, q)
        duration = max(step, .5) / .15 + .3          # the course move law plus settling
        self.blocked = False
        if self.held is None:
            self.sweep(q)
        self.t += duration
        self.q = q
        self.move_durations = self.move_durations[-9:] + [duration]
        self.move_log = self.move_log[-19:] + [(step, duration)]

    def sweep(self, q):
        """An open pad that comes down onto a resting block is a failed run. In tool axes a pad
        covers 39.5-51.5 mm from the tool axis along the closing direction."""
        if self.width < .07:
            return
        # "block": only where the move ends counts (the real arm stops on the block).
        for a in (np.linspace(0, 1, 15) if self.pads == "raise" else [1.]):
            T = self.fk.forward(self.q + a * (q - self.q))[1]
            for name, B in self.static.items():
                d = T[:3, :3].T @ (B[:3, 3] - T[:3, 3])        # block center in tool axes
                if -.03 < d[2] < .025 and abs(d[0]) < .035 and .0145 < abs(d[1]) < .0765:
                    if self.pads == "block":
                        self.blocked = True
                        self.pad_hits += 1
                        return
                    raise AssertionError("pad lowered onto {} ({:.0f} mm off)".format(name, 1000 * d[1]))

    def get_gripper_state(self):
        if self.reading == "none":             # ArmController without a gripper: {}
            return {}
        if self.reading == "half":             # each finger reads half its travel
            return {"position": [self.width / 4, self.width / 4]}
        if self.reading == "frozen":           # the open width, never updated
            return {"position": [.0395, .0395]}
        return {"position": [self.width / 2, self.width / 2]}

    def exec_gripper_cmd(self, pos, force=None):
        T = self.tool()
        if force is None:                              # open
            if self.held:
                name, B = self.held, self.blocks()[self.held]
                below = [P[2, 3] for n, P in self.static.items()
                         if n != name and np.linalg.norm(P[:2, 3] - B[:2, 3]) < .03]
                B[2, 3] = max(below) + .05 if below else SURFACE_Z + .025
                self.static[name] = B
                self.dynamic.pop(name, None)
                self.held = None
            self.width = .079
            self.t += .2
            return True
        if self.blocked:                               # a pad rests on a block: no motion
            self.t += .25
            return False
        self.t += .25                                  # the pads meet the block mid-close
        near = sorted(self.blocks().items(), key=lambda it: np.linalg.norm(it[1][:3, 3] - T[:3, 3]))
        for name, B in near[:1]:
            d = T[:3, :3].T @ (B[:3, 3] - T[:3, 3])
            if abs(d[2]) > .012 or abs(d[0]) > .020 or abs(d[1]) > .0145:
                self.grasps.append((name, 1000 * d[0], 1000 * d[1], False))
                continue
            if name.startswith("rect"):
                square = abs(B[:3, 0] @ T[:3, 1]) < .26        # closing across the 50 mm side
            else:
                square = abs(yaw_gap(flat_yaw(B[:3, :3]), flat_yaw(T[:3, :3]))) < np.radians(15)
            self.grasps.append((name, 1000 * d[0], 1000 * d[1], square))
            if square:
                self.held, self.width = name, .05
                self.static[name] = B
                return True
        self.width = 0.
        return False


class Camera:
    """Every block, in the frame of a camera at the Gazebo mount."""

    def __init__(self, world):
        self.world = world

    def get_H_ee_camera(self):
        return MOUNT["sim"].copy()

    def get_detections(self):
        w = self.world
        camera = np.linalg.inv(w.tool() @ MOUNT["sim"])
        return [(name, camera @ B) for name, B in w.blocks().items()]


CAMERAS = {
    "gazebo-like": dict(mount="sim", zoom=.785, noise=0., drop=0., latency=0.),
    "red robot": dict(mount="red", noise=1., share=True, seed=1),
    "blue robot": dict(mount="blue", noise=1., share=True, seed=2),
    "blue, 30 % narrower": dict(mount="blue", zoom=1.3, noise=1.5, share=True, seed=3),
    "red, noise x2.5": dict(mount="red", zoom=1.15, noise=2.5, drop=.3, share=True, seed=4),
    "blue, blind below 0.3 m": dict(mount="blue", noise=1., share=True, seed=5, near=.30),
    # The course vision node of 2026-12-11: rectangles named rect*, long axis on x (FIXES.md 12).
    "red, node 12-11": dict(mount="red", noise=1., seed=6, node="1211"),
    "blue, node 12-11": dict(mount="blue", noise=1., seed=7, node="1211"),
}


def setup(team, camera, **world):
    gripper.FEEDBACK, gripper._last = True, "open"     # a fresh run, as at each final.py start
    gripper._live, gripper._stuck = False, False
    static_stack._mount.update(done=False, tries=0)
    import perception, dynamic_pick
    del perception.GROUND[:], dynamic_pick._heights[:]
    dynamic_pick._table["z"] = None
    w = World(team, **world)
    detector = RobotLikeDetector(Camera(w), w.clock, **CAMERAS[camera])
    return w, detector


def test_static(team, camera, goal_y):
    from static_stack import run_static
    w, detector = setup(team, camera, goal_y=goal_y)
    run_static("stack", team, w, detector, w, w.clock, deadline=400., max_blocks=4)
    goal = np.array([.562, w.side * goal_y])
    placed = sorted((P[2, 3], np.linalg.norm(P[:2, 3] - goal) * 1000) for P in w.static.values()
                    if np.linalg.norm(P[:2, 3] - goal) < .06)
    layers = [round((z - .225) / .05) for z, _ in placed]
    off = max([d for _, d in placed], default=0.)
    looks = [d["seen"] for k, d in w.trial.events if k == "close_look"]
    across = max([abs(g[2]) for g in w.grasps], default=0.)
    extra = sum(k in ("descent_waypoint", "extra_source_view") for k, _ in w.trial.events)
    ok = layers == [0, 1, 2, 3] and off < 12 and w.held is None
    return ok, ("tower {} layers, {:.0f} mm off center; close look saw {}/{}; worst grasp {:.0f} mm "
                "off across the pads (14.5 to spare); {} extra moves; {:.0f} s").format(
        len(layers), off, sum(looks), len(looks), across, extra, w.t)


def test_reading(team, camera, reading):
    """Static stack with a bad finger reading: blind mode, all four blocks still stacked."""
    from static_stack import run_static
    w, detector = setup(team, camera, reading=reading)
    run_static("stack", team, w, detector, w, w.clock, deadline=400., max_blocks=4)
    goal = np.array([.562, w.side * .169])
    layers = sorted(round((P[2, 3] - .225) / .05) for P in w.static.values()
                    if np.linalg.norm(P[:2, 3] - goal) < .06)
    blind = w.trial.last("gripper_blind")
    ok = layers == [0, 1, 2, 3] and w.held is None and (blind is not None) == (reading != "true")
    return ok, "tower {} layers; blind: {}; {} grasps ({} squarely); {:.0f} s".format(
        len(layers), blind["why"] if blind else "no", len(w.grasps),
        sum(g[3] for g in w.grasps), w.t)


def test_reading_turntable(team, camera, reading):
    """A turntable pick and placement with a bad finger reading (blind from the start)."""
    from dynamic_pick import pick_dynamic
    from static_stack import place_dynamic
    w, detector = setup(team, camera, reading=reading)
    fk, ik = FK(), IK()
    w.safe_move_to_position(NEUTRAL + 1e-3)
    gripper.check_feedback(w, w, w.clock)
    held, attempts = None, 0
    while held is None and attempts < 3 and w.t < 150:
        attempts += 1
        held = pick_dynamic(w, detector, fk, ik, w, w.clock, team, deadline=400.)
    placed = place_dynamic(w, detector, fk, ik, w, w.clock, team, held, 400.) if held else {}
    goal = np.array([.562, w.side * .169])
    on_goal = [n for n, P in w.static.items() if "dynamic" in n and np.linalg.norm(P[:2, 3] - goal) < .06]
    ok = bool(on_goal) and not gripper.FEEDBACK and placed.get("empty", False)
    return ok, "turntable cube on goal: {}; attempt {}; blind: {}".format(
        on_goal or "none", attempts, not gripper.FEEDBACK)


def test_pads(team, camera, _):
    """The blue robot's camera reported with the red robot's mount (course 4b5d135 uses one
    H_ee_camera for both): the grasp is ~17 mm off and a pad lands on the cube. The fingers
    cannot close there; that must read as a missed grasp, not as a dead width reading."""
    from static_stack import run_static
    gripper.FEEDBACK, gripper._last, gripper._live, gripper._stuck = True, "open", False, False
    static_stack.MOUNT_CHECK = False             # this case is about the fingers, not the mount
    w = World(team, pads="block")
    # This seed puts the error across the pads (a pad on the cube); others put it along them
    # (the fingers close beside the cube). Both are the same ~3 cm camera error.
    detector = RobotLikeDetector(Camera(w), w.clock, mount="blue", noise=1., seed=11, node="1211")
    detector.get_H_ee_camera = lambda: MOUNT["red"].copy()
    run_static("stack", team, w, detector, w, w.clock, deadline=200., max_blocks=4)
    static_stack.MOUNT_CHECK = True
    stuck = sum(k == "close_did_not_move" for k, _ in w.trial.events)
    probes = sum(k == "gripper_probe" for k, _ in w.trial.events)
    ok = w.pad_hits > 0 and stuck > 0 and gripper.FEEDBACK and probes <= 1
    return ok, "pad on a cube {} times; close did not move {} times; probes {}; width still used: {}".format(
        w.pad_hits, stuck, probes, gripper.FEEDBACK)


def test_steps(team, camera, _):
    """The single-step stages used for a first look at a setup: observe, pregrasp, pick."""
    import contextlib
    import io
    from static_pick import run_debug
    out = []
    for stage in ("observe", "pregrasp", "pick"):
        w, detector = setup(team, camera)
        with contextlib.redirect_stdout(None if VERBOSE else io.StringIO()):
            out.append(run_debug(stage, team, w, detector, w, w.clock))
    ok = out[0]["static_seen"] == 4 and out[2]["held"] and w.held == "cube4_static"
    return ok, "observe saw {} blocks; close look saw the block: {}; pick holds {}".format(
        out[0]["static_seen"], out[1]["close_look_seen"], w.held)


def test_dynamic(team, camera, omega):
    """Up to three attempts, as the match loop makes them, within 150 s."""
    from dynamic_pick import pick_dynamic
    w, detector = setup(team, camera, omega=omega)
    fk, ik = FK(), IK()
    w.safe_move_to_position(NEUTRAL + 1e-3)         # one move, so the move time is measured
    held, attempts = None, 0
    while held is None and attempts < 3 and w.t < 150:
        attempts += 1
        held = pick_dynamic(w, detector, fk, ik, w, w.clock, team, deadline=400.)
        if held is None and w.width < .07:
            w.exec_gripper_cmd(.079)
    gate = w.trial.last("turntable_gate") or {}
    choice = w.trial.last("turntable_choice") or {}
    grasp = w.grasps[-1] if w.grasps else None
    ok = held is not None and w.held is not None
    text = "no close" if grasp is None else "{}cube {:+.0f} mm along the pads, {:+.0f} mm across".format(
        "" if ok else "MISSED, ", *grasp[1:3])
    return ok, "{}; attempt {} at {:.0f} s, predicted {:.1f} s ahead, hover saw it: {}, view shifted {:.2f} m".format(
        text, attempts, w.t, choice.get("eta", float("nan")), gate.get("hover_seen"),
        getattr(w, "watch_shift", 0.))


def main():
    gripper.MODE = "width"        # synchronous gripper calls; the logic above them is the same
    failed = 0
    cases = [("static", test_static, team, cam, y) for cam in CAMERAS
             for team, y in (("red", .169), ("blue", .214))]
    cases += [("steps", test_steps, team, cam, "") for cam in ("gazebo-like", "blue, blind below 0.3 m")
              for team in ("red", "blue")]
    cases += [("turntable", test_dynamic, team, cam, om) for cam in CAMERAS
              for team, om in (("red", .04), ("blue", -.04))]
    # A turntable more than twice as fast as Gazebo's: only with the cameras as calibrated.
    cases += [("turntable", test_dynamic, "red", cam, .09) for cam in list(CAMERAS)[:3]]
    # Finger-width readings that stopped the match on the robot, 2026-12-12 (FIXES.md 11).
    cases += [("reading", test_reading, team, cam, r) for r in ("true", "none", "half", "frozen")
              for team, cam in (("red", "red robot"), ("blue", "blue robot"))]
    cases += [("reading-tt", test_reading_turntable, "red", "red robot", r) for r in ("none", "half")]
    # Pads on the cube from a camera mount reported wrong (robot, 2026-12-12; FIXES.md 14).
    cases += [("pads", test_pads, team, "blue robot", "") for team in ("red", "blue")]
    for kind, test, team, cam, value in cases:
        try:
            ok, text = test(team, cam, value)
        except Exception as exc:                       # a crash is a failed case, not a stop
            if VERBOSE:
                raise
            ok, text = False, "{}: {}".format(type(exc).__name__, exc)
        failed += not ok
        print("{:4s} {:9s} {:4s} {:>6} | {:22s} | {}".format(
            "ok" if ok else "FAIL", kind, team, value, cam, text), flush=True)
    print("{} of {} cases failed".format(failed, len(cases)))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
