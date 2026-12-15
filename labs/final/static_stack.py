"""Closed-loop static stacking in the robot base frame.

One static block costs 8 arm moves (each ArmController move takes about 3.6 s regardless of
length, so the count is what matters):
  source view + scan -> close look (camera over the block) -> grasp pose -> grasp -> lift
  -> goal view + scan (also the transfer waypoint) -> 35 mm above the tower top -> place
  -> release -> 70 mm vertical retreat.
A placement is verified by the next goal scan (the next block's transfer, a dynamic placement,
or the final check), so no move is spent only on verification. See FIXES.md 3, 4, 6, 7, 8.

The grasp never depends on seeing the block from close by: the source scan already gives a
grasp position, and the close look only refines it when it does see the block (FIXES.md 10).
Blocks are told apart by where they are, not by name, and heights come from the 50 mm layers.
"""
import numpy as np
from lib.calculateFK import FK
from lib.IK_position_null import IK
from static_pick import VIEW, grasp_rotation, move, solve
from gripper import (check_feedback, check_live, feedback, fingers, grasp_block, holding,
                     open_fingers, width_mm)
from perception import (BLOCK, GROUND, SAME_BLOCK, SURFACE_Z, flat_yaw, layer, level, look_position, nearest,
                        scan, snap_z)

DOWN = np.diag([1., -1., -1.])   # tool z pointing down, fingers closing along base y
UPPER_Z = .25        # block centers: .225 on a platform, .275 when resting on another block
COLUMN_LIMIT = .425  # switch columns at the midpoint between the .40 and .45 support levels
MAX_TRIES = 2        # attempts per static block before skipping it
STATIC_BLOCKS = 4    # blocks on the source platform at the start (handout 1.2)
# Camera distance from a block's top face for the close look. At 0.20 m the 47 mm tag (with its
# white border) fills a quarter of the real camera's narrow image side, so the look still sees
# the block when the source scan was 3 cm off; the tool point is then 14-17 cm above the block
# center, depending on the camera mount.
LOOK_HEIGHT = .20
# Camera mount check (FIXES.md 15): at the first close look the tool turns 90 deg about its own
# axis and looks again. A wrong get_H_ee_camera() translation moves the block by R @ delta in
# the first look and by R @ Rz(90) @ delta in the second, so the difference gives delta (x, y in
# tool axes). Applied between MOUNT_MIN and MOUNT_MAX; smaller is noise, larger is not a mount.
MOUNT_CHECK = True
MOUNT_MIN, MOUNT_MAX = .008, .050
_mount = {"done": False, "tries": 0}
PREGRASP = .12       # tool height above the block center when the close look is unreachable
# Sideways drift allowed on the way down, of the 14.5 mm between an open pad and the block.
DESCENT_CUT = .003
# Camera offsets (m, x and y) tried in turn when the view from above the platform center shows
# nothing to pick although blocks should be left: a camera narrower than expected.
EXTRA_VIEWS = ((-.06, 0.), (.06, 0.), (0., -.06), (0., .06))
# Both scan poses put the camera (not the tool) straight above the platform center, at a height
# from which the real camera's narrow side (39 deg) still covers the whole 250 mm platform:
# from the old fixed pose the robots' cameras missed a 25-40 mm strip of it (FIXES.md 10).
VIEW_CAMERA_Z = .68
SOURCE_Y = .169      # static platform center, |y| in the base frame (handout 1.2, final.world)
GOAL_X = .562
# Goal platform center, |y| in the base frame. The handout (1.2) puts it 0.731 m from the world
# x axis, i.e. 0.259 m from the robot; final.world puts it at 0.169 m, mirroring the static
# platform. Gazebo is built from final.world, so 0.169 is the center there. Which one the lab
# tables follow is not known to us: until someone measures it (final.py --goal-y), 0.214 keeps a
# block at least 55 mm inside the platform under either description.
GOAL_Y = {"sim": .169, "hardware": .214}
# Tower columns as x offsets from the goal center: the middle first, the second one (only when
# the first reaches COLUMN_LIMIT) 35 mm clear of it and 15 mm inside the far edge.
COLUMNS = (0., .085)


def note(arm, kind, **data):
    """Write to the run log when the arm is the logging wrapper (TrackedArm)."""
    trial = getattr(arm, "trial", None)
    if trial is not None:
        trial.event(kind, **data)


def go(arm, fk, ik, xyz, rotation, seed=None):
    q = arm.get_positions() if seed is None else seed
    q = solve(ik, q, rotation, np.asarray(xyz))
    move(arm, q)
    if np.linalg.norm(fk.forward(arm.get_positions())[1][:3, 3] - xyz) > .005:
        raise RuntimeError("Cartesian check failed")


def goal_center(arm, team):
    y = getattr(arm, "goal_y", None)
    if y is None:
        y = GOAL_Y[getattr(arm, "environment", "sim")]
    return np.array([GOAL_X, (1 if team == "red" else -1) * y])


def source_center(team):
    return np.array([.562, (-1 if team == "red" else 1) * SOURCE_Y])


class Spots:
    """Counts kept per place: a block is identified by where it is, not by its name."""

    def __init__(self):
        self.items = []

    def count(self, xyz):
        # Same place: same spot on the platform and same layer (the measured height is the
        # noisiest coordinate, and a cube sits right above its rectangle).
        return sum(n for at, n in self.items if np.linalg.norm(at[:2] - xyz[:2]) < SAME_BLOCK
                   and layer(at[2]) == layer(xyz[2]))

    def add(self, xyz):
        self.items.append((np.array(xyz[:3], float), 1))


def turn(a, b):
    """Angle (rad) between two rotations."""
    return float(np.arccos(np.clip((np.trace(a.T @ b) - 1) / 2, -1., 1.)))


def cut_in(fk, q_from, q_to, xyz, rotation):
    """How far (m) the straight joint-space move q_from -> q_to takes the tool off the vertical
    through xyz, along the fingers' closing axis, while the pads are below the block's top."""
    worst = 0.
    for a in np.linspace(0., 1., 40):
        d = fk.forward(q_from + a * (q_to - q_from))[1][:3, 3] - xyz
        if d[2] < BLOCK / 2:
            worst = max(worst, abs(float(rotation[:3, 1] @ d)))
    return worst


def descend(arm, fk, ik, xyz, rotation):
    """Go down to the grasp position xyz from wherever the arm is.

    A course move is a straight line in joint space, which is not straight in space. The path
    is checked with FK first: if it would bring a pad within reach of the block's side on the
    way down, the arm first goes to a point straight above the block.
    """
    q_now = np.asarray(arm.get_positions(), float).reshape(7)
    q_grasp = solve(ik, q_now, rotation, xyz)
    if cut_in(fk, q_now, q_grasp, xyz, rotation) > DESCENT_CUT:
        go(arm, fk, ik, xyz + [0., 0., BLOCK / 2 + .015], rotation)
        note(arm, "descent_waypoint")
    go(arm, fk, ik, xyz, rotation)


def view_pose(team):
    view = VIEW.copy()
    if team == "blue":
        view[[0, 2, 4]] *= -1
        view[6] = np.pi / 2 - view[6]
    return view


def capture(arm, detector, fk, ik, rospy, clock, team, goal, offset=(0., 0.)):
    """Scan the goal or the source platform with the camera straight above its center (plus
    `offset`)."""
    center = (goal_center(arm, team) if goal else source_center(team)) + offset
    surface = [center[0], center[1], SURFACE_Z - BLOCK / 2]
    go(arm, fk, ik, look_position(detector, DOWN, surface, VIEW_CAMERA_Z - SURFACE_Z), DOWN,
       view_pose(team))
    blocks = scan(arm, detector, fk, rospy, clock)
    GROUND.extend(float(p[2, 3]) for p in blocks.values()
                  if abs(p[2, 3] - (SURFACE_Z + BLOCK / 2)) < BLOCK / 2)
    return blocks


def tower(blocks, goal):
    # Heights with the camera's z error taken off (Gazebo, 2026-12-12, camera mount 16 mm off
    # in z: the bottom block read 0.209 m, under the old 0.21 m floor, so the tower looked
    # empty and the next block was lowered 15 mm into it; FIXES.md 17).
    candidates = [(name, p) for name, p in blocks.items()
                  if np.max(abs(p[:2, 3] - goal)) < .10 and .19 < level(p[2, 3]) < .72]
    if not candidates:
        return np.array([*goal, .200])
    _, top = max(candidates, key=lambda item: item[1][2, 3])
    # The support is a whole number of 50 mm layers above the platform: a measured height is
    # good to about a cm on the robot, and a block set down a cm low presses into the tower.
    return np.array([top[0, 3], top[1, 3], snap_z(level(top[2, 3])) + BLOCK / 2])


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
        # Any block at the expected place verifies the release, whatever it is called (on the
        # robot a cube and a rectangle can share a name).
        at_place = [p for p in blocks.values()
                    if np.linalg.norm(p[:2, 3] - expected[:2]) < .026
                    and abs(p[2, 3] - expected[2]) < .018]
        p = at_place[0] if at_place else blocks.get(name)
        if p is None:
            return  # not visible from here (often hidden by the block in the gripper)
        ok = bool(at_place)
        if ok:
            self.tops[dx] = (name, p[:3, 3].copy())
            self.verified += 1
        note(arm, "placement_check", name=name, verified=ok, seen=p[:3, 3], expected=expected)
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
    goal = goal_center(arm, team)
    book = goal_book(arm)
    ee = fk.forward(arm.get_positions())[1]
    rotation, current = ee[:3, :3].copy(), ee[:3, 3]
    if abs(current[1]) > .59:  # coming from the turntable side
        go(arm, fk, ik, [max(.14, current[0]), side * .55, max(.34, current[2])], rotation)
        current = fk.forward(arm.get_positions())[1][:3, 3]
    # Lift straight up first so the block clears its neighbours before any sideways motion.
    go(arm, fk, ik, [current[0], current[1], max(.47, current[2] + .07)], rotation)
    if fingers(arm) != "held":
        width = width_mm(arm)
        return dict(placed=0, released=0, empty=bool(np.isfinite(width) and width < 48.5),
                    tower=None, reason="block slipped during lift")
    before = capture(arm, detector, fk, ik, rospy, clock, team, True)
    expect_blocks = bool(book.tops) or book.pending is not None
    if expect_blocks and not any(np.max(abs(p[:2, 3] - goal)) < .125 for p in before.values()):
        # The held block can hide the platform centre; look again from the side.
        go(arm, fk, ik, [goal[0] - .087, goal[1], .52], DOWN)
        before.update(scan(arm, detector, fk, rospy, clock))
    book.update(arm, before)
    rotation = fk.forward(arm.get_positions())[1][:3, :3].copy()
    blocks = before      # scan() already left out the block in the gripper
    for dx in COLUMNS:
        column = goal + [dx, 0.]
        local = {k: p for k, p in blocks.items() if np.linalg.norm(p[:2, 3] - column) < .043}
        support = tower(local, column)
        known = book.tops.get(dx)
        if known is not None and not any(np.linalg.norm(p[:3, 3] - known[1]) < .03
                                         for p in local.values()):
            # Our verified top is not in this scan. A tower does not vanish on its own, so
            # assume it is still there rather than lowering the block into it.
            top = np.array([known[1][0], known[1][1], snap_z(level(known[1][2])) + BLOCK / 2])
            support = max(support, top, key=lambda s: s[2])
            note(arm, "top_not_seen", column=dx, name=known[0])
        if support[2] < COLUMN_LIMIT:
            break
    else:
        raise RuntimeError("Both goal columns are at the height limit; keeping the gripper closed.")
    dz = held.get("height", .05) / 2 + held.get("grasp_z_offset", .003)
    dest = support + [0., 0., dz + .003]
    # Centre on the supporting face, limiting the correction to 10 mm.
    dest[:2] += np.clip(column - support[:2], -.010, .010)
    go(arm, fk, ik, dest + [0., 0., .035], rotation)
    try:
        go(arm, fk, ik, dest, rotation)
    except RuntimeError as exc:
        # The last 35 mm down stopped short, straight above the spot: the held block rests on
        # the tower (taller than measured, or the block sits lower in the fingers). A robot
        # places by contact; release here, the next goal scan checks it (FIXES.md 17).
        stop = fk.forward(arm.get_positions())[1][:3, 3] - dest
        if not (0. < stop[2] < .035 and np.linalg.norm(stop[:2]) < .008):
            raise
        note(arm, "place_contact", stop_mm=stop * 1000, error=str(exc))
    if deadline is not None and deadline - clock() < 4:
        raise RuntimeError("Placement window expired before release; keeping the gripper closed.")
    opened = open_fingers(arm, rospy, clock)
    if feedback() and not opened >= 66:
        raise RuntimeError("Open command not confirmed.")
    book.released += 1
    book.pending = (dx, held["name"], support + [0., 0., held.get("height", .05) / 2])
    note(arm, "released", name=held["name"], column=dx, support=support)
    go(arm, fk, ik, dest + [0., 0., .07], rotation)
    return dict(placed=1, released=1, empty=True, tower=(support + [0., 0., .05]).tolist(),
                reason="released")


def find_rectangles(blocks, source):
    """Keys of static rectangles on the source platform.

    By name where the interface says so (Gazebo: rect*), and by geometry everywhere: the
    rectangle is the block directly under the upper cube (handout: the static rectangle always
    carries a cube). Hardware names every block cube<index>_*. A static block is a block on
    the source platform, whatever its name says.
    """
    on_source = {n: p for n, p in blocks.items() if np.max(np.abs(p[:2, 3] - source)) < .14}
    rects = {n for n in on_source if "rect" in n.lower()}
    for n_up, p_up in on_source.items():
        if layer(p_up[2, 3]) != 1:
            continue
        for n, p in on_source.items():
            if n != n_up and layer(p[2, 3]) == 0 and np.linalg.norm(p[:2, 3] - p_up[:2, 3]) < .035:
                rects.add(n)
    return rects


# Ed #229 (staff, 2026-12-11): on hardware the vision node reports a rectangle turned 90 deg
# about the vertical ("if the real block long axis is on world X, the reported long axis is on
# world Y"); the node stays as it is for the competition, and the course getBlockPose.py marks
# its H_FIX_RECT "WRONG" with a z rotation as the fix. Set False if the node gets fixed.
RECT_HW_TURN = True


def rect_rotation(pose, environment, labeled=False):
    """Grasp across the 50 mm side of a lying rectangle.

    Which pose axis is the 100 mm side depends on who wrote the pose: the Gazebo spawner uses the
    block's x axis, and so does the course vision node since 2026-12-11 (upstream 4b5d135,
    getBlockPose.py H_FIX_RECT "long axis is X (matches the sim model)"), which in the same commit
    started naming rectangles rect<i>_* (core/interfaces.py). The node before it named every block
    cube<i>_* and put the long side on z. So: a detection named rect* or from Gazebo -> x; a
    rectangle found only by geometry on hardware -> z (FIXES.md 12).
    Returns None when that axis is not horizontal (pose not as expected).
    """
    axis = pose[:3, 0] if environment == "sim" or labeled else pose[:3, 2]
    if labeled and environment != "sim" and RECT_HW_TURN:
        axis = np.array([-axis[1], axis[0], axis[2]])      # Ed #229: turn 90 deg about z
    if abs(axis[2]) > .3:
        return None
    yaw = np.arctan2(axis[1], axis[0])
    yaw = (yaw + np.pi / 2) % np.pi - np.pi / 2
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, s, 0], [s, -c, 0], [0, 0, -1.]])


def same_name(blocks, key):
    """The blocks reported under the tag name of `key` (scan() adds #2, #3 to a name seen at
    two places: the old vision node gave a rectangle the index of a cube, FIXES.md 6)."""
    base = key.split("#")[0]
    return [p for k, p in blocks.items() if k.split("#")[0] == base]


def check_mount(arm, detector, fk, ik, rospy, clock, xyz, rotation, seen, looked):
    """Second close look with the tool turned 90 deg; corrects the camera mount translation.

    Returns (seen, turned): `seen` with the corrected block pose, and the turned tool rotation
    the arm is now at (None if the check could not run). Never raises."""
    key, first = seen
    if len(same_name(looked, key)) != 1:
        note(arm, "mount_check_ambiguous", name=key)       # try at the next block
        return seen, None
    _mount["tries"] += 1
    _mount["done"] = _mount["tries"] >= 2
    for angle in (np.pi / 2, -np.pi / 2):
        c, s_ = np.cos(angle), np.sin(angle)
        spin = np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1.]])
        turned = np.asarray(rotation) @ spin
        again = None
        # A wrong mount puts the block sqrt(2) |delta| off the image center in the turned view;
        # the image is only 448 px tall, so look again from higher up if it is lost.
        for height in (LOOK_HEIGHT, LOOK_HEIGHT + .15):
            try:
                go(arm, fk, ik, look_position(detector, turned, first[:3, 3], height), turned)
            except RuntimeError as exc:
                note(arm, "mount_check_unreachable", angle=float(np.degrees(angle)), why=str(exc))
                break
            found = same_name(scan(arm, detector, fk, rospy, clock, duration=.6), key)
            if len(found) > 1:
                note(arm, "mount_check_ambiguous", name=key)
                return seen, turned
            again = found[0] if found else None
            if again is not None:
                break
        else:
            note(arm, "mount_check_lost", name=key)
            return seen, turned
        if again is None:
            continue
        _mount["done"] = True
        moved = np.asarray(rotation).T @ (first[:3, 3] - again[:3, 3])   # (I - spin) delta
        delta = np.linalg.solve(np.eye(2) - spin[:2, :2], moved[:2])
        size = float(np.linalg.norm(delta))
        used = MOUNT_MIN <= size <= MOUNT_MAX
        note(arm, "mount_check", name=key, delta_mm=delta * 1000, applied=used)
        if not used:
            return seen, turned
        H = np.array(detector.get_H_ee_camera(), float)
        H[:2, 3] -= delta
        detector.get_H_ee_camera = lambda H=H: H.copy()
        print("Camera mount corrected by ({:+.1f}, {:+.1f}) mm in tool axes.".format(*(delta * 1000)))
        fixed = first.copy()
        fixed[:3, 3] = first[:3, 3] - np.asarray(rotation) @ np.array([delta[0], delta[1], 0.])
        return (key, fixed), turned
    return seen, None


def pick_static(arm, detector, fk, ik, rospy, clock, name, pose, rotation, refine=None):
    """Close look, grasp. Returns the held-block record; raises when the grasp fails.

    The grasp position comes from the source scan, with the height of the block's layer. On the
    way down the camera is put straight above the block for one more look: seen there, the
    block's position (and yaw, through `refine`) replace the scan's; not seen, the scan's stand.
    Was: a look from 12 cm above the block with the tool, not the camera, over it, and no grasp
    unless the block was seen. The robots' cameras sit 3 and 6 cm beside the tool and cover
    39 deg, so from there the block's tag is outside the image (FIXES.md 10).
    """
    xyz = pose[:3, 3].copy()
    xyz[2] = snap_z(xyz[2])
    seen, looked = None, {}
    try:
        go(arm, fk, ik, look_position(detector, rotation, xyz, LOOK_HEIGHT), rotation)
        looked = scan(arm, detector, fk, rospy, clock, duration=.6)
        seen = nearest(looked, xyz, radius=.03)
    except RuntimeError as exc:
        note(arm, "close_look_skipped", name=name, why=str(exc))
        go(arm, fk, ik, xyz + [0, 0, PREGRASP], rotation)
    turned = None
    if seen is not None and MOUNT_CHECK and not _mount["done"]:
        seen, turned = check_mount(arm, detector, fk, ik, rospy, clock, xyz, rotation, seen, looked)
    shift = None
    if seen is not None:
        shift = seen[1][:2, 3] - xyz[:2]
        xyz[:2] = seen[1][:2, 3]
        if refine is not None and flat_yaw(seen[1][:3, :3]) is not None:
            better = refine(seen[1])
            # A cube's yaw is defined modulo 90 deg: a jump is the same grasp, not a correction,
            # unless the scan never showed the block lying flat and its yaw was a guess.
            if better is not None and (flat_yaw(pose[:3, :3]) is None
                                       or turn(rotation, better) < np.radians(20)):
                rotation = better
    note(arm, "close_look", name=name, seen=seen is not None,
         shift_mm=None if shift is None else shift * 1000)
    if turned is not None and flat_yaw(seen[1][:3, :3]) is not None and refine is grasp_rotation:
        rotation = turned          # a cube turned 90 deg is the same grasp: no turn back
    descend(arm, fk, ik, xyz + [0, 0, .003], rotation)
    width = grasp_block(arm, rospy, clock)
    # Blind (gripper.FEEDBACK False): the grasp is assumed; the tower check counts the placement.
    if feedback() and not holding(width):
        open_fingers(arm, rospy, clock)
        go(arm, fk, ik, xyz + [0, 0, .12], rotation)
        raise RuntimeError("Grasp closed on nothing ({:.1f} mm).".format(width))
    return dict(name=name, height=.05, grasp_z_offset=.003)


def drop_on_goal(arm, fk, ik, rospy, clock, team, why):
    """Placement failed twice with the block still held: release it where the arm is if that is
    over the goal platform, rather than end the match holding it (Gazebo, 2026-12-12: the match
    ended at 78 of 180 s). Not when the hold is deliberate (tower at the height limit, no time
    left). Returns True if released."""
    if "height limit" in why or "window expired" in why:
        return False
    ee = fk.forward(arm.get_positions())[1][:3, 3]
    if np.max(np.abs(ee[:2] - goal_center(arm, team))) > .10 or ee[2] > .45:
        return False
    open_fingers(arm, rospy, clock)
    note(arm, "dropped_on_goal", why=why, at=ee)
    return True


def recover(arm, fk, ik, rospy, clock):
    """After a failed step with nothing held: open and back straight up. Never raises."""
    try:
        open_fingers(arm, rospy, clock)
        ee = fk.forward(arm.get_positions())[1]
        if ee[2, 3] < .40:
            go(arm, fk, ik, ee[:3, 3] + [0, 0, .10], ee[:3, :3])
        check_live(arm, rospy, clock)        # after a close that did not move the fingers
    except RuntimeError as exc:
        note(arm, "recover_failed", error=str(exc))


def run_static(stage, team, arm, detector, rospy, clock, confirm=input, deadline=None,
               max_blocks=4):
    fk, ik = FK(), IK()
    environment = getattr(arm, "environment", "sim")
    hard_deadline = getattr(arm, "deadline", deadline)
    goal = goal_center(arm, team)
    source = source_center(team)
    book = goal_book(arm)
    # Blocks are followed by where they are: on the robot a cube and a rectangle can carry the
    # same name, so a name says neither which block it is nor that it was already moved.
    finished, tries, rect_spots = 0, Spots(), Spots()
    removed, searched = 0, False      # blocks taken off the source; extra views already tried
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
        finished += 1
        removed += 1
    else:
        # The operator confirmed empty fingers at START. Was: a width that did not read as
        # empty fingers stopped the match before the first move (robot, 2026-12-12); now it
        # ends width feedback for the run instead (gripper.check_feedback, FIXES.md 11).
        check_feedback(arm, rospy, clock)
    reason = "static phase complete"
    while not rospy.is_shutdown():
        if finished >= max_blocks:
            reason = "static block limit reached"
            break
        # Start another block only if one block (8 moves, 3 scans, gripper) still fits, using
        # this run's measured move time (FIXES.md 7).
        durations = getattr(arm, "move_durations", [])
        block_s = 8 * (float(np.median(durations[-5:])) if durations else 3.7) + 5
        if deadline is not None and deadline - clock() < block_s:
            reason = "static time budget used"
            break
        # The platform starts with 4 blocks (handout 1.2). If the view from above its center
        # shows none to pick while some should be left, look from beside the center too.
        views = [(0., 0.)]
        if removed + len(tries.items) // MAX_TRIES < STATIC_BLOCKS and not searched:
            views += list(EXTRA_VIEWS)
        choices = []
        for offset in views:
            if offset != (0., 0.):
                searched = True
                if deadline is not None and deadline - clock() < block_s:
                    break
                note(arm, "extra_source_view", offset=offset)
            # A view the arm cannot reach (it depends on the camera mount) is tried at half
            # its offset and then left out; the match goes on with the views that work.
            blocks = None
            for scale in (1., .5):
                try:
                    blocks = capture(arm, detector, fk, ik, rospy, clock, team, False,
                                     (scale * offset[0], scale * offset[1]))
                    break
                except RuntimeError as exc:
                    note(arm, "source_view_failed", offset=offset, scale=scale, error=str(exc))
                    if offset == (0., 0.):
                        break
            if blocks is None:
                continue
            for n in find_rectangles(blocks, source):
                if not rect_spots.count(blocks[n][:3, 3]):
                    rect_spots.add(blocks[n][:3, 3])
            choices = [(n, p) for n, p in blocks.items()
                       if tries.count(p[:3, 3]) < MAX_TRIES
                       and np.max(np.abs(p[:2, 3] - source)) < .14
                       and layer(p[2, 3]) <= 1 and abs(p[2, 3] - snap_z(p[2, 3])) < .02]
            if choices:
                break
        if not choices:
            break

        def is_rect(item):
            return "rect" in item[0].lower() or rect_spots.count(item[1][:3, 3]) > 0
        # A block resting on another one first (it must clear its support), then the
        # rectangle (the widest base), then the rest.
        n, p = max(choices, key=lambda item: (layer(item[1][2, 3]), is_rect(item)))
        rect = is_rect((n, p))
        refine = ((lambda q, labeled="rect" in n.lower(): rect_rotation(q, environment, labeled))
                  if rect else grasp_rotation)
        rotation = refine(p)
        if rotation is None:
            note(arm, "skip_block", name=n, why="rectangle long axis not horizontal")
            for _ in range(MAX_TRIES):
                tries.add(p[:3, 3])
            continue
        note(arm, "static_target", name=n, rectangle=rect, xyz=p[:3, 3])
        try:
            held = pick_static(arm, detector, fk, ik, rospy, clock, n, p, rotation, refine)
            removed += 1
            result = place_dynamic(arm, detector, fk, ik, rospy, clock, team, held, hard_deadline)
        except RuntimeError as exc:
            tries.add(p[:3, 3])
            width = width_mm(arm)
            state = fingers(arm)
            note(arm, "static_error", name=n, error=str(exc), width_mm=width, fingers=state,
                 tries=tries.count(p[:3, 3]))
            if hard_deadline is not None and hard_deadline - clock() < 8:
                return dict(placed=book.verified, released=book.released, empty=state != "held",
                            tower=None, reason="match time over: " + str(exc))
            if state == "held":
                # Still holding the block: one more placement attempt, then give up holding it.
                try:
                    result = place_dynamic(arm, detector, fk, ik, rospy, clock, team,
                                           dict(name=n, height=.05, grasp_z_offset=.003),
                                           hard_deadline)
                except RuntimeError as exc2:
                    if not drop_on_goal(arm, fk, ik, rospy, clock, team, str(exc2)):
                        return dict(placed=book.verified, released=book.released, empty=False,
                                    tower=None, reason="holding after failed placement: " + str(exc2))
                    recover(arm, fk, ik, rospy, clock)
                    continue
            else:
                recover(arm, fk, ik, rospy, clock)
                continue
        if not result["empty"]:
            return dict(result, placed=book.verified, released=book.released)
        if result["released"]:
            finished += 1
        else:
            tries.add(p[:3, 3])
            note(arm, "static_error", name=n, error=result["reason"], tries=tries.count(p[:3, 3]))
            recover(arm, fk, ik, rospy, clock)
        if stage == "cycle":
            check_goal(arm, detector, fk, ik, rospy, clock, team)
            return dict(result, placed=book.verified, released=book.released)
    return dict(placed=book.verified, released=book.released, tower=None, empty=True,
                reason=reason)
