"""Closed-loop static stacking in the robot base frame.

One static block costs 8 arm moves (each ArmController move takes about 3.6 s regardless of
length, so the count is what matters):
  source view + scan -> pre-grasp + close scan -> grasp pose -> grasp -> lift to transfer height
  -> goal view + scan (also the transfer waypoint) -> 35 mm above the tower top -> place
  -> release -> 70 mm vertical retreat.
A placement is verified by the next goal scan (the next block's transfer, a dynamic placement,
or the final check), so no move is spent only on verification. See FIXES.md 3, 4, 6, 7, 8.
"""
import numpy as np
from kinematics.calculateFK import FK
from kinematics.IK_position_null import IK
from static_pick import VIEW, grasp_rotation, move, solve
from gripper import grasp_block, holding, open_fingers, width_mm

DOWN = np.diag([1., -1., -1.])   # tool z pointing down, fingers closing along base y
UPPER_Z = .25        # block centers: .225 on a platform, .275 when resting on another block
COLUMN_LIMIT = .425  # switch columns at the midpoint between the .40 and .45 support levels
MAX_TRIES = 2        # attempts per static block before skipping it


def note(arm, kind, **data):
    """Write to the run log when the arm is the logging wrapper (TrackedArm)."""
    trial = getattr(arm, "trial", None)
    if trial is not None:
        trial.event(kind, **data)


def scan(arm, detector, fk, rospy, clock, duration=1.1):
    """Median block poses in the base frame over a short stationary window.

    A name whose samples spread over more than 3 cm is dropped: on hardware the course vision
    callback names blocks cube<index>_static/dynamic for both shapes, so a cube and a rectangle
    with the same index arrive under one name, and their median would be a point between them.
    """
    base_camera = fk.forward(arm.get_positions())[1] @ detector.get_H_ee_camera()
    seen = {}
    until = clock() + duration
    while clock() < until and not rospy.is_shutdown():
        for name, p in detector.get_detections():
            p = base_camera @ np.asarray(p)
            if p.shape == (4, 4) and np.isfinite(p).all():
                seen.setdefault(name, []).append(p)
        rospy.sleep(.1)
    result = {}
    for name, samples in seen.items():
        if len(samples) < 2:
            continue
        xyz = np.array([p[:3, 3] for p in samples])
        if np.ptp(xyz, axis=0).max() > .03:
            note(arm, "ambiguous_name", name=name, spread_m=float(np.ptp(xyz, axis=0).max()))
            continue
        pose = samples[-1].copy()
        pose[:3, 3] = np.median(xyz, axis=0)
        result[name] = pose
    return result


def go(arm, fk, ik, xyz, rotation, seed=None):
    q = arm.get_positions() if seed is None else seed
    q = solve(ik, q, rotation, np.asarray(xyz))
    move(arm, q)
    if np.linalg.norm(fk.forward(arm.get_positions())[1][:3, 3] - xyz) > .005:
        raise RuntimeError("Cartesian check failed")


def view_pose(team):
    view = VIEW.copy()
    if team == "blue":
        view[[0, 2, 4]] *= -1
        view[6] = np.pi / 2 - view[6]
    return view


def capture(arm, detector, fk, ik, rospy, clock, team, goal):
    side = 1 if team == "red" else -1
    if goal:
        go(arm, fk, ik, [.562, side * .259, .56], DOWN, view_pose(team))
    else:
        move(arm, view_pose(team))
    return scan(arm, detector, fk, rospy, clock)


def tower(blocks, goal):
    candidates = [(name, p) for name, p in blocks.items()
                  if np.max(abs(p[:2, 3] - goal)) < .10 and .21 < p[2, 3] < .72]
    if not candidates:
        return np.array([*goal, .200])
    _, top = max(candidates, key=lambda item: item[1][2, 3])
    return top[:3, 3] + [0., 0., .025]


class GoalBook:
    """What this run knows about its own goal platform.

    tops: column offset -> (name, center) of the last block verified on top of that column.
    pending: the last released block, verified by the next goal scan.
    """

    def __init__(self):
        self.tops, self.pending = {}, None
        self.released, self.verified = 0, 0

    def update(self, arm, blocks):
        if self.pending is None:
            return
        dx, name, expected = self.pending
        p = blocks.get(name)
        if p is None:
            return  # not visible from here (often hidden by the block in the gripper)
        ok = np.linalg.norm(p[:2, 3] - expected[:2]) < .026 and abs(p[2, 3] - expected[2]) < .018
        if ok:
            self.tops[dx] = (name, p[:3, 3].copy())
            self.verified += 1
        note(arm, "placement_check", name=name, verified=bool(ok), seen=p[:3, 3], expected=expected)
        self.pending = None


def goal_book(arm):
    book = getattr(arm, "goal_book", None)
    if book is None:
        book = arm.goal_book = GoalBook()
    return book


def check_goal(arm, detector, fk, ik, rospy, clock, team):
    """Scan the goal once (resolves the pending placement). Returns the book."""
    book = goal_book(arm)
    book.update(arm, capture(arm, detector, fk, ik, rospy, clock, team, True))
    return book


def place_dynamic(arm, detector, fk, ik, rospy, clock, team, held, deadline=None):
    """Carry the held block to the goal and release it on the tallest column below the limit.

    Used for static and turntable blocks. Raises RuntimeError with the block still held when
    something blocks the placement; returns with empty=True once the fingers have opened.
    """
    if deadline is not None and deadline - clock() < 12:
        raise RuntimeError("Too little time for a placement; keeping the gripper closed.")
    side = 1 if team == "red" else -1
    goal = np.array([.562, side * .259])
    book = goal_book(arm)
    ee = fk.forward(arm.get_positions())[1]
    rotation, current = ee[:3, :3].copy(), ee[:3, 3]
    if abs(current[1]) > .59:  # coming from the turntable side
        go(arm, fk, ik, [max(.14, current[0]), side * .55, max(.34, current[2])], rotation)
        current = fk.forward(arm.get_positions())[1][:3, 3]
    # Lift straight up first so the block clears its neighbours before any sideways motion.
    go(arm, fk, ik, [current[0], current[1], max(.47, current[2] + .07)], rotation)
    if not holding(width_mm(arm)):
        width = width_mm(arm)
        return dict(placed=0, released=0, empty=bool(np.isfinite(width) and width < 48.5),
                    tower=None, reason="block slipped during lift")
    before = capture(arm, detector, fk, ik, rospy, clock, team, True)
    expect_blocks = bool(book.tops) or book.pending is not None
    if expect_blocks and not any(np.max(abs(p[:2, 3] - goal)) < .125 for p in before.values()):
        # The held block can hide the platform centre; look again from the side.
        go(arm, fk, ik, [.475, goal[1], .52], DOWN)
        before.update(scan(arm, detector, fk, rospy, clock))
    book.update(arm, before)
    rotation = fk.forward(arm.get_positions())[1][:3, :3].copy()
    blocks = {k: p for k, p in before.items() if k != held["name"]}
    for dx in (-.050, .050):
        column = goal + [dx, 0.]
        local = {k: p for k, p in blocks.items() if np.linalg.norm(p[:2, 3] - column) < .043}
        support = tower(local, column)
        known = book.tops.get(dx)
        if known is not None and known[0] not in local:
            # Our verified top is not in this scan. A tower does not vanish on its own, so
            # assume it is still there rather than lowering the block into it.
            support = max(support, known[1] + [0., 0., .025], key=lambda s: s[2])
            note(arm, "top_not_seen", column=dx, name=known[0])
        if support[2] < COLUMN_LIMIT:
            break
    else:
        raise RuntimeError("Both goal columns are at the height limit; keeping the gripper closed.")
    dz = held.get("height", .05) / 2 + held.get("grasp_z_offset", .003)
    dest = support + [0., 0., dz + .003]
    # Centre on the supporting face, limiting the correction to 10 mm.
    dest[:2] += np.clip(column - support[:2], -.010, .010)
    for clearance in (.035, .0):
        go(arm, fk, ik, dest + [0., 0., clearance], rotation)
    if deadline is not None and deadline - clock() < 4:
        raise RuntimeError("Placement window expired before release; keeping the gripper closed.")
    opened = open_fingers(arm, rospy, clock)
    if not np.isfinite(opened) or opened < 66:
        raise RuntimeError("Open command not confirmed.")
    book.released += 1
    book.pending = (dx, held["name"], support + [0., 0., held.get("height", .05) / 2])
    note(arm, "released", name=held["name"], column=dx, support=support)
    go(arm, fk, ik, dest + [0., 0., .07], rotation)
    return dict(placed=1, released=1, empty=True, tower=(support + [0., 0., .05]).tolist(),
                reason="released")


def find_rectangles(blocks, source):
    """Names of static rectangles on the source platform.

    By name where the interface says so (Gazebo: rect*), and by geometry everywhere: the
    rectangle is the block directly under the upper cube (handout: the static rectangle always
    carries a cube). Hardware names every block cube<index>_*.
    """
    on_source = {n: p for n, p in blocks.items() if "static" in n.lower()
                 and np.max(np.abs(p[:2, 3] - source)) < .14}
    rects = {n for n in on_source if "rect" in n.lower()}
    for n_up, p_up in on_source.items():
        if p_up[2, 3] <= UPPER_Z:
            continue
        for n, p in on_source.items():
            if n != n_up and p[2, 3] < UPPER_Z and np.linalg.norm(p[:2, 3] - p_up[:2, 3]) < .035:
                rects.add(n)
    return rects


def rect_rotation(pose, environment):
    """Grasp across the 50 mm side of a lying rectangle.

    Which pose axis is the 100 mm side depends on who wrote the pose: the Gazebo spawner uses the
    block's x axis; the hardware vision node (getBlockPose.py, make_rect_offsets) uses its z axis.
    Returns None when that axis is not horizontal (pose not as expected).
    """
    axis = pose[:3, 0] if environment == "sim" else pose[:3, 2]
    if abs(axis[2]) > .3:
        return None
    yaw = np.arctan2(axis[1], axis[0])
    yaw = (yaw + np.pi / 2) % np.pi - np.pi / 2
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, s, 0], [s, -c, 0], [0, 0, -1.]])


def pick_static(arm, detector, fk, ik, rospy, clock, name, pose, rotation):
    """Pre-grasp, close scan, grasp. Returns the held-block record; raises on any failure."""
    xyz = pose[:3, 3].copy()
    go(arm, fk, ik, xyz + [0, 0, .12], rotation)
    observed = scan(arm, detector, fk, rospy, clock).get(name)
    if observed is None or np.linalg.norm(observed[:3, 3] - xyz) > .015:
        raise RuntimeError("Block not confirmed from the pre-grasp view.")
    xyz = observed[:3, 3]
    # One vertical descent of 12 cm: the joint-space path stays within a few mm of vertical,
    # well inside the 14 mm clearance on each side of an open gripper.
    go(arm, fk, ik, xyz + [0, 0, .003], rotation)
    width = grasp_block(arm, rospy, clock)
    if not np.isfinite(width):
        raise RuntimeError("Unknown finger width after grasp.")
    if not holding(width):
        open_fingers(arm, rospy, clock)
        go(arm, fk, ik, xyz + [0, 0, .12], rotation)
        raise RuntimeError("Grasp closed on nothing ({:.1f} mm).".format(width))
    return dict(name=name, height=.05, grasp_z_offset=.003)


def recover(arm, fk, ik, rospy, clock):
    """After a failed step with nothing held: open and back straight up. Never raises."""
    try:
        open_fingers(arm, rospy, clock)
        ee = fk.forward(arm.get_positions())[1]
        if ee[2, 3] < .40:
            go(arm, fk, ik, ee[:3, 3] + [0, 0, .10], ee[:3, :3])
    except RuntimeError as exc:
        note(arm, "recover_failed", error=str(exc))


def run_static(stage, team, arm, detector, rospy, clock, confirm=input, deadline=None,
               max_blocks=4):
    fk, ik = FK(), IK()
    environment = getattr(arm, "environment", "sim")
    hard_deadline = getattr(arm, "deadline", deadline)
    goal = np.array([.562, .259 if team == "red" else -.259])
    source = np.array([.562, -.169 if team == "red" else .169])
    book = goal_book(arm)
    done, tries, rects = set(), {}, set()
    if stage == "observe-goal":
        blocks = capture(arm, detector, fk, ik, rospy, clock, team, True)
        return dict(placed=0, tower=tower(blocks, goal).tolist(), empty=True, reason="observation")
    if stage.endswith("-held"):
        width = width_mm(arm)
        ee = fk.forward(arm.get_positions())[1]
        over_source = np.max(np.abs(ee[:2, 3] - source)) < .14
        if not (holding(width) and over_source and .307 < ee[2, 3] < .38 and ee[2, 2] < -.94):
            return dict(placed=0, empty=False, tower=None,
                        reason="expected lifted upper cube at source not confirmed")
        held = dict(name="cube4_static", height=.05, grasp_z_offset=.003)
        result = place_dynamic(arm, detector, fk, ik, rospy, clock, team, held, hard_deadline)
        if stage == "place-held" or not result["empty"]:
            return result
        done.add(held["name"])
    else:
        width = width_mm(arm)
        if not np.isfinite(width) or holding(width):
            return dict(placed=0, tower=None, empty=False, reason="start requires empty fingers")
        open_fingers(arm, rospy, clock)
    reason = "static phase complete"
    while not rospy.is_shutdown():
        if len(done) >= max_blocks:
            reason = "static block limit reached"
            break
        # Start another block only if one block (8 moves, 3 scans, gripper) still fits, using
        # this run's measured move time (FIXES.md 7).
        durations = getattr(arm, "move_durations", [])
        block_s = 8 * (float(np.median(durations[-5:])) if durations else 3.7) + 5
        if deadline is not None and deadline - clock() < block_s:
            reason = "static time budget used"
            break
        blocks = capture(arm, detector, fk, ik, rospy, clock, team, False)
        rects |= find_rectangles(blocks, source)
        choices = [(n, p) for n, p in blocks.items()
                   if n not in done and tries.get(n, 0) < MAX_TRIES and "static" in n.lower()
                   and np.max(np.abs(p[:2, 3] - source)) < .14 and .204 < p[2, 3] < .31]
        if not choices:
            break
        # A block resting on another one first (it must clear its support), then the
        # rectangle (the widest base), then the rest.
        n, p = max(choices, key=lambda item: (item[1][2, 3] > UPPER_Z, item[0] in rects))
        rotation = grasp_rotation(p)
        if n in rects:
            rotation = rect_rotation(p, environment)
            if rotation is None:
                note(arm, "skip_block", name=n, why="rectangle long axis not horizontal")
                tries[n] = MAX_TRIES
                continue
        note(arm, "static_target", name=n, rectangle=n in rects, xyz=p[:3, 3])
        try:
            held = pick_static(arm, detector, fk, ik, rospy, clock, n, p, rotation)
            result = place_dynamic(arm, detector, fk, ik, rospy, clock, team, held, hard_deadline)
        except RuntimeError as exc:
            tries[n] = tries.get(n, 0) + 1
            width = width_mm(arm)
            note(arm, "static_error", name=n, error=str(exc), width_mm=width, tries=tries[n])
            if hard_deadline is not None and hard_deadline - clock() < 8:
                return dict(placed=book.verified, released=book.released, empty=not holding(width),
                            tower=None, reason="match time over: " + str(exc))
            if not np.isfinite(width):
                return dict(placed=book.verified, released=book.released, empty=False,
                            tower=None, reason="unknown finger width: " + str(exc))
            if holding(width):
                # Still holding the block: one more placement attempt, then give up holding it.
                try:
                    result = place_dynamic(arm, detector, fk, ik, rospy, clock, team,
                                           dict(name=n, height=.05, grasp_z_offset=.003),
                                           hard_deadline)
                except RuntimeError as exc2:
                    return dict(placed=book.verified, released=book.released, empty=False,
                                tower=None, reason="holding after failed placement: " + str(exc2))
            else:
                recover(arm, fk, ik, rospy, clock)
                continue
        if not result["empty"]:
            return dict(result, placed=book.verified, released=book.released)
        if result["released"]:
            done.add(n)
        else:
            tries[n] = tries.get(n, 0) + 1
            note(arm, "static_error", name=n, error=result["reason"], tries=tries[n])
            recover(arm, fk, ik, rospy, clock)
        if stage == "cycle":
            check_goal(arm, detector, fk, ik, rospy, clock, team)
            return dict(result, placed=book.verified, released=book.released)
    return dict(placed=book.verified, released=book.released, tower=None, empty=True,
                reason=reason)
