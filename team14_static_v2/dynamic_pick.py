"""Turntable picks: watch the upstream arc, predict arrivals, intercept at the near side.

1. Watch. From a raised pose whose camera spans the turntable arc around the intercept point
   (about +-60 deg in Gazebo, both directions), record every dynamic block for about 2 s.
   The blocks ride one rigid turntable, so one angular speed is fitted across all tracks and
   its sign (direction) comes from the data, not from an assumption.
2. Choose. Predict when each cube reaches the intercept (the point of its circle nearest the
   robot) and take the earliest arrival that leaves enough time to get there, using this run's
   own measured move durations.
3. Intercept. Hover above the intercept with the fingers aligned to the cube's predicted faces,
   refine the arrival time from the hover camera, start the descent so the fingers arrive just
   before the cube, and grasp with force when it is centred.
See FIXES.md 5.
"""
import numpy as np
from static_pick import grasp_rotation, move, solve
from gripper import HELD_MM, grasp_block, holding, open_fingers, width_mm

# Watch poses (|y|, z) of the tool point, tried in order until IK succeeds. With the camera's
# wide image axis along base x, (0.70, 0.50) shows the ring from -150 to -30 deg in Gazebo.
WATCH = ((.70, .50), (.66, .46), (.70, .42), (.66, .42))
RING = (.08, .31)          # radii (m) that belong to the turntable
MIN_RADIUS = .212          # inner blocks: rectangles in Gazebo (r ~0.19), near the reach limit
DEFAULT_MOVE_S = 3.7       # used until this run has measured its own moves


def note(arm, kind, **data):
    trial = getattr(arm, "trial", None)
    if trial is not None:
        trial.event(kind, **data)


def move_time(arm):
    durations = getattr(arm, "move_durations", [])
    return float(np.median(durations[-5:])) if durations else DEFAULT_MOVE_S


def watch_rotation(side):
    """Tool z down; tool x toward the turntable (the camera sits 4 cm along it); tool y, the
    camera's wide image axis, along base x, i.e. along the arc near the intercept."""
    return np.array([[0., side, 0.], [side, 0., 0.], [0., 0., -1.]])


def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def observe_tracks(arm, detector, fk, rospy, clock, center, duration):
    camera = fk.forward(arm.get_positions())[1] @ detector.get_H_ee_camera()
    tracks = {}
    stop = clock() + duration
    while clock() < stop and not rospy.is_shutdown():
        t = clock()
        for name, relative in detector.get_detections():
            if "dynamic" not in name.lower():
                continue
            pose = camera @ np.asarray(relative)
            r = np.linalg.norm(pose[:2, 3] - center)
            if not np.isfinite(pose).all() or not RING[0] < r < RING[1]:
                continue
            if not .210 < pose[2, 3] < .244:
                continue
            track = tracks.setdefault(name, [])
            if not track or np.linalg.norm(track[-1][1][:2, 3] - pose[:2, 3]) > .0005:
                track.append((t, pose.copy()))
        rospy.sleep(.08)
    return tracks


def fit_turntable(tracks, center, omega=None):
    """Common angular speed and each block's state.

    Returns (omega, blocks) with blocks[name] = dict(angle at time ref, ref, radius, latest
    pose, noise). With omega given, only the per-block angles are fitted (short windows).
    """
    per_track = {}
    for name, track in tracks.items():
        if len(track) < 4 or track[-1][0] - track[0][0] < .5:
            continue
        t = np.array([v[0] for v in track])
        xy = np.array([v[1][:2, 3] for v in track]) - center
        theta = np.unwrap(np.arctan2(xy[:, 1], xy[:, 0]))
        slope = np.polyfit(t - t[-1], theta, 1)[0]
        per_track[name] = (t, xy, theta, slope)
    if not per_track:
        return omega, {}
    if omega is None:
        omega = float(np.median([v[3] for v in per_track.values()]))
    if abs(omega) < .005:      # a still turntable: nothing to time against
        return omega, {}
    blocks = {}
    for name, (t, xy, theta, _) in per_track.items():
        ref = t[-1]
        angle = float(np.mean(theta - omega * (t - ref)))
        r = float(np.median(np.linalg.norm(xy, axis=1)))
        noise = max(np.max(np.abs(theta - angle - omega * (t - ref))) * r,
                    np.ptp(np.linalg.norm(xy, axis=1)))
        if noise > .008:
            continue
        blocks[name] = dict(angle=angle, ref=float(ref), r=r, latest=tracks[name][-1][1], noise=float(noise))
    return omega, blocks


def eta(block, omega, target, now):
    """Seconds until the block reaches the target angle, going the way the turntable turns."""
    angle_now = block["angle"] + omega * (now - block["ref"])
    return float((np.sign(omega) * (target - angle_now)) % (2 * np.pi) / abs(omega))


def grasp_options(block, omega, target):
    """Face-aligned tool rotations for the cube as it will sit at the intercept.

    Ordered so the fingers close as close to radially as possible: at the intercept the cube
    travels along base x, so with a radial closing axis the two pads sit on either side of its
    path (14 mm clearance each) and cannot land on it however early the descent starts.
    """
    angle_now = block["angle"]
    turn = np.sign(omega) * ((np.sign(omega) * (target - angle_now)) % (2 * np.pi))
    waypoint = np.eye(4)
    waypoint[:3, :3] = rot_z(turn) @ block["latest"][:3, :3]
    base = grasp_rotation(waypoint)
    options = [rot_z(yaw) @ base for yaw in (0., np.pi / 2, -np.pi / 2, np.pi)]
    return sorted(options, key=lambda R: abs(R[0, 1]))   # |closing axis . travel direction|


def watch(arm, ik, side):
    seed = np.array([side * 1.25, -.13, 0, -1.7, 0, 1.58, .78])
    for y, z in WATCH:
        try:
            q = solve(ik, seed, watch_rotation(side), [0., side * y, z])
        except RuntimeError:
            continue
        move(arm, q)
        return q
    raise RuntimeError("No reachable turntable watch pose.")


def pick_dynamic(arm, detector, fk, ik, rospy, clock, team, deadline, place_time=None):
    """Try to take one cube off the turntable. Returns the held-block record or None."""
    width = width_mm(arm)
    if not np.isfinite(width) or holding(width):
        raise RuntimeError("Inspect the gripper before starting a turntable pick.")
    side = 1 if team == "red" else -1
    center = np.array([0., side * .990])
    target = -side * np.pi / 2
    open_fingers(arm, rospy, clock)
    view = watch(arm, ik, side)
    tracks = observe_tracks(arm, detector, fk, rospy, clock, center, 2.0)
    omega, blocks = fit_turntable(tracks, center)
    now = clock()
    t_move = move_time(arm)
    # Watch -> hover and hover -> grasp are one move each; 1.5 s covers IK and the hover check.
    needed = 2 * t_move + 1.5
    place_time = 6 * t_move + 4 if place_time is None else place_time
    note(arm, "turntable_fit", omega=omega, move_s=t_move, needed_s=needed,
         blocks={n: dict(r=b["r"], eta=eta(b, omega, target, now)) for n, b in blocks.items()})
    choices = []
    for name, b in blocks.items():
        if "rect" in name.lower() or b["r"] < MIN_RADIUS:
            continue
        e = eta(b, omega, target, now)
        if e >= needed and now + e + place_time < deadline:
            choices.append((e, name))
    for e, name in sorted(choices):
        b = blocks[name]
        z = float(np.clip(b["latest"][2, 3], .220, .232))
        spot = np.array([0., side * (.990 - b["r"]), z + .003])
        for rotation in grasp_options(b, omega, target):
            try:
                high = solve(ik, view, rotation, spot + [0, 0, .095])
                low = solve(ik, high, rotation, spot)
                break
            except RuntimeError:
                continue
        else:
            note(arm, "turntable_unreachable", name=name, r=b["r"])
            continue
        if eta(b, omega, target, clock()) < needed - .5:
            continue   # spent too long on IK for this one
        return intercept(arm, detector, fk, rospy, clock, center, target, omega, name, b,
                         high, low, rotation, deadline)
    note(arm, "turntable_no_candidate", omega=omega, seen=sorted(tracks), fitted=sorted(blocks))
    return None


def intercept(arm, detector, fk, rospy, clock, center, target, omega, name, b,
              high, low, rotation, deadline):
    move(arm, high)
    gate = clock() + eta(b, omega, target, clock())
    t_move = move_time(arm)
    start_descent = lambda: gate - t_move - .3   # fingers down about 0.3 s before the cube
    # Refine the arrival time with the hover camera while there is time for a short look.
    while clock() < start_descent() - 1.0 and not rospy.is_shutdown():
        update = observe_tracks(arm, detector, fk, rospy, clock, center, .8)
        _, seen = fit_turntable({name: update[name]} if name in update else {}, center, omega)
        if name in seen:
            new_gate = clock() + eta(seen[name], omega, target, clock())
            if abs(new_gate - gate) < 1.5:
                gate = new_gate
        if clock() + 8 >= deadline:
            return None
    note(arm, "turntable_gate", name=name, gate_in_s=gate - clock(), move_s=t_move)
    while clock() < start_descent() and not rospy.is_shutdown():
        rospy.sleep(.02)
    if clock() > start_descent() + .5:
        return None    # too late to arrive before the cube
    move(arm, low)
    if clock() > gate + .6:
        move(arm, high)
        return None
    while clock() < gate - .15 and not rospy.is_shutdown():
        rospy.sleep(.02)
    width = grasp_block(arm, rospy, clock)
    note(arm, "turntable_grasp", name=name, width_mm=width, late_s=clock() - gate)
    if not np.isfinite(width):
        raise RuntimeError("Unknown finger width after turntable grasp.")
    if not holding(width):
        # Narrower than a block means the fingers closed on nothing (about 47 mm where the
        # controller stops at the grasp target, near 0 on a hand that closes fully). Wider
        # than a block (e.g. a cube caught across its diagonal) is the ambiguous case.
        if width > HELD_MM[1]:
            raise RuntimeError("Ambiguous turntable grasp width; inspect before opening.")
        open_fingers(arm, rospy, clock)
        move(arm, high)
        return None
    move(arm, high)
    if not holding(width_mm(arm)):
        raise RuntimeError("Possible slip on lifting from turntable.")
    return dict(name=name, kind="cube", height=.05, rotation=rotation, grasp_z_offset=.003)
