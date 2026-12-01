"""Turntable picks: watch the upstream arc, predict arrivals, wait beside the path, close.

1. Watch. From a raised pose whose camera spans the turntable arc around the intercept point
   (about +-60 deg in Gazebo, both directions), track every dynamic block. The blocks ride one
   rigid turntable, so one angular speed is fitted across all tracks and its sign (direction)
   comes from the data, not from an assumption. The arm stays at the watch pose, tracking,
   until some cube's arrival leaves enough time to get down (FIXES.md 9).
2. Choose. Predict when each cube reaches the intercept (the point of its circle nearest the
   robot) and take the earliest arrival that leaves time for the two moves, each predicted from
   its joint distance and this run's measured move durations (FIXES.md 9).
3. Intercept. Hover above the intercept with the fingers aligned to the cube's faces (the jaws
   do not square a yawed cube: Gazebo, 2026-12-01). An aligned pad stands in the cube's path
   unless the cube's faces are radial, so the descent is timed: the pads are below cube-top
   height for the last PAD_LEAD_S of the descent, and that interval plus the closing is centred
   on the cube's arrival. A cube whose yaw leaves too short a safe interval is skipped. Other
   tracked blocks must not pass under the pads meanwhile.
See FIXES.md 5 and 9.
"""
import numpy as np
from static_pick import move, solve
from gripper import grasp_block, held_mm, holding, open_fingers, width_mm
from trial_log import joint_step

# Watch poses (|y|, z) of the tool point, tried in order until IK succeeds. With the camera's
# wide image axis along base x, (0.70, 0.50) shows the ring from -150 to -30 deg in Gazebo.
WATCH = ((.70, .50), (.66, .46), (.70, .42), (.66, .42))
RING = (.08, .31)          # radii (m) that belong to the turntable
MIN_RADIUS = .212          # inner blocks: rectangles in Gazebo (r ~0.19), near the reach limit
# Hover height above the grasp point (m). The descent is a straight line in joint space, which
# bends in Cartesian space: in its last 35 mm the hand is off the vertical by 2-3 mm from 0.095 m
# but 5.4 mm from 0.15 m (FK of the IK solutions), about twice that in Gazebo with tracking lag
# (2026-12-01: from 0.15 m a pad landed on a cube's top).
HOVERS = (.095, .07)
PAD_LEAD_S = 1.0           # pads below cube-top height until the descent move returns (Gazebo)
CLOSE_S = .5               # closing the fingers onto a cube
# Open pad to cube face is (79 - 50) / 2 = 14.5 mm; less 3 mm path bend, 2 mm radius error and
# 2 mm for the cube's own size and pose error.
GAP = .0075
MIN_MARGIN_S = .3          # timing slack kept on each side of the safe interval
MAX_WAIT_S = 40.           # longest wait at the watch pose for a reachable arrival
# Latest arrival worth committing to. The watch-pose speed is good to a few per cent, so an
# arrival 130 s ahead (a cube that has just passed) is seconds off and blocks the arm for most
# of a match; more cubes enter the watched arc every 20-25 s (FIXES.md 9).
MAX_ETA_S = 35.
DEFAULT_MOVE_S = 3.7       # used until this run has measured its own moves
SHORT_STEP = .5            # joint_step below which a course move takes its minimum duration
SPEED_RATIO = .15          # franka_interface ArmInterface._speed_ratio (course default)
# Open pads, from the tool axis along the closing axis: inner face 39.5 mm (79 mm opening),
# outer face about 52 mm; pad half width along the path about 12 mm.
PAD_OUT, PAD_HALF = .052, .012
BLOCK_RADIUS = {"cube": .036, "rect": .056}   # half diagonal of the block's footprint


def note(arm, kind, **data):
    trial = getattr(arm, "trial", None)
    if trial is not None:
        trial.event(kind, **data)


def move_time(arm):
    """Typical move duration of this run (time budget)."""
    durations = getattr(arm, "move_durations", [])
    return float(np.median(durations[-5:])) if durations else DEFAULT_MOVE_S


def predict_move(arm, q_from, q_to):
    """Duration of one course move from q_from to q_to.

    The course trajectory lasts max_j(max(|dq_j| / v_j, 0.5)) / speed_ratio: every move up to a
    joint step of 0.5 s takes the same minimum time, measured in this run; longer ones add
    (step - 0.5) / speed_ratio. Was: the median of the last moves, which mixed 3.6 s descents
    with 5.7 s wrist turns and started the turntable descent 2 s early (FIXES.md 9).
    """
    short = [d for s, d in getattr(arm, "move_log", [])[-12:] if s <= SHORT_STEP]
    base = float(np.median(short)) if short else DEFAULT_MOVE_S
    return base + max(0., joint_step(q_from, q_to) - SHORT_STEP) / SPEED_RATIO


def watch_rotation(side):
    """Tool z down; tool x toward the turntable (the camera sits 4 cm along it); tool y, the
    camera's wide image axis, along base x, i.e. along the arc near the intercept."""
    return np.array([[0., side, 0.], [side, 0., 0.], [0., 0., -1.]])


def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def face_offset(track, center):
    """Angle (rad, within +-pi/4) of the cube's nearest face normal from the turntable radius
    through the cube. It does not change while the cube rides the turntable."""
    angles = []
    for _, pose in track[-10:]:
        R = pose[:3, :3]
        normal = R[:, int(np.argmin(np.abs(R[2, :])))]      # a horizontal face normal
        radial = pose[:2, 3] - center
        angles.append(np.arctan2(normal[1], normal[0]) - np.arctan2(radial[1], radial[0]))
    # Mean of a quantity defined modulo pi/2.
    return float(np.angle(np.mean(np.exp(4j * np.array(angles)))) / 4)


def safe_window_s(psi, speed, r):
    """Half-width (s) of the interval around the cube's arrival in which open pads aligned to
    its faces can be at cube height: an aligned pad meets a face once the cube is more than
    GAP / |sin psi| along its path from the centre (while the two still overlap)."""
    return float(min(GAP / max(abs(np.sin(psi)), 1e-3) / (abs(speed) * r), 10.))


def timing_margin_s(psi, speed, r):
    """Slack on each side when the pads go below cube-top height PAD_LEAD_S before the descent
    ends and the closing (CLOSE_S) follows; both centred on the arrival."""
    return safe_window_s(psi, speed, r) - (PAD_LEAD_S + CLOSE_S) / 2


def radial_rotations(center, spot):
    """Tool z down with the closing axis (tool y) along the turntable radius at the spot."""
    u = (spot[:2] - center) / np.linalg.norm(spot[:2] - center)
    out = []
    for sign in (1., -1.):
        y = np.array([sign * u[0], sign * u[1], 0.])
        z = np.array([0., 0., -1.])
        out.append(np.column_stack([np.cross(y, z), y, z]))
    return out


def observe_tracks(arm, detector, fk, rospy, clock, center, duration, tracks=None):
    camera = fk.forward(arm.get_positions())[1] @ detector.get_H_ee_camera()
    tracks = {} if tracks is None else tracks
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


def path_conflict(blocks, name, omega, target, r, t_from, t_to):
    """Name of another tracked block that passes under the pads or the held cube between
    t_from and t_to, else None. Path coordinates at the intercept: s along the travel, n along
    the radius from the target's circle."""
    for other, b in blocks.items():
        if other == name:
            continue
        rho = BLOCK_RADIUS["rect" if "rect" in other.lower() else "cube"]
        for t in np.arange(t_from, t_to, .1):
            a = b["angle"] + omega * (t - b["ref"]) - target
            s, n = b["r"] * np.sin(a), b["r"] * np.cos(a) - r
            if abs(s) < PAD_HALF + rho and abs(n) < PAD_OUT + rho:
                return other
    return None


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


def plan_for(ik, arm, view, center, target, omega, block, psi):
    """Hover and grasp configurations for a block, fingers aligned to its faces.

    Of the two aligned rotations, the one with the camera (4 cm along tool x) on the upstream
    side comes first: from the hover it sees the cube coming for 10 s or more, which is what
    times the descent. The other only sees the cube once it has nearly arrived.
    """
    z = float(np.clip(block["latest"][2, 3], .220, .232))
    spot = np.append(center + block["r"] * np.array([np.cos(target), np.sin(target)]), z + .003)
    travel = np.sign(omega) * np.array([-np.sin(target), np.cos(target)])
    rotations = sorted((rot_z(psi) @ R for R in radial_rotations(center, spot)),
                       key=lambda R: float(R[:2, 0] @ travel))
    for hover in HOVERS:
        for rotation in rotations:
            try:
                high = solve(ik, view, rotation, spot + [0., 0., hover])
                low = solve(ik, high, rotation, spot)
            except RuntimeError:
                continue
            return dict(rotation=rotation, high=high, low=low, hover=hover, psi=psi,
                        t_high=predict_move(arm, view, high), t_low=predict_move(arm, high, low),
                        camera_upstream=bool(rotation[:2, 0] @ travel < 0))
    return None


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
    place_time = 6 * move_time(arm) + 4 if place_time is None else place_time
    tracks, plans, reported = {}, {}, set()
    give_up = clock() + MAX_WAIT_S
    window = 2.0
    while not rospy.is_shutdown():
        observe_tracks(arm, detector, fk, rospy, clock, center, window, tracks)
        window = 1.0
        now = clock()
        for name in [n for n, tr in tracks.items() if now - tr[-1][0] > 30]:
            del tracks[name]          # left the view long ago
        omega, blocks = fit_turntable(tracks, center)
        floor = 2 * predict_move(arm, view, view) + .5
        choices = []
        for name, b in blocks.items():
            if "rect" in name.lower() or b["r"] < MIN_RADIUS:
                continue
            e = eta(b, omega, target, now)
            if floor <= e <= MAX_ETA_S and now + e + place_time < deadline:
                choices.append((e, name))
        if blocks and not reported:
            note(arm, "turntable_fit", omega=omega, floor_s=floor,
                 blocks={n: dict(r=b["r"], eta=eta(b, omega, target, now)) for n, b in blocks.items()})
            reported.add("fit")
        for _, name in sorted(choices):
            b = blocks[name]
            psi = face_offset(tracks[name], center)
            if timing_margin_s(psi, omega, b["r"]) < MIN_MARGIN_S:
                if name not in reported:
                    note(arm, "turntable_skewed", name=name, face_deg=np.degrees(psi))
                    reported.add(name)
                continue
            if name not in plans:
                plans[name] = plan_for(ik, arm, view, center, target, omega, b, psi)
            plan = plans[name]
            if plan is None:
                if name not in reported:
                    note(arm, "turntable_unreachable", name=name, r=b["r"])
                    reported.add(name)
                continue
            e = eta(b, omega, target, clock())
            if e < plan["t_high"] + plan["t_low"] + .5:
                continue      # too close now; a later cube may still fit
            gate = clock() + e
            other = path_conflict(blocks, name, omega, target, b["r"],
                                  gate - PAD_LEAD_S - 1., gate + 3.)
            if other is not None:
                if name not in reported:
                    note(arm, "turntable_conflict", name=name, other=other)
                    reported.add(name)
                continue
            note(arm, "turntable_choice", name=name, eta=e, r=b["r"], omega=omega,
                 t_high=plan["t_high"], t_low=plan["t_low"], hover=plan["hover"],
                 face_deg=np.degrees(plan["psi"]), waited_s=MAX_WAIT_S - (give_up - clock()))
            return intercept(arm, detector, fk, rospy, clock, center, target, omega, name, b,
                             plan, deadline)
        if clock() > give_up or deadline - clock() < place_time + floor + 5:
            break
    note(arm, "turntable_no_candidate", omega=omega if tracks else None, seen=sorted(tracks))
    return None


def intercept(arm, detector, fk, rospy, clock, center, target, omega, name, b, plan, deadline):
    move(arm, plan["high"])
    gate = clock() + eta(b, omega, target, clock())
    # Centre the pads' time at cube height (the last PAD_LEAD_S of the descent, then CLOSE_S of
    # closing) on the arrival: the descent ends (PAD_LEAD_S - CLOSE_S) / 2 after the gate.
    end_after = (PAD_LEAD_S - CLOSE_S) / 2
    start_descent = lambda: gate + end_after - plan["t_low"]
    # Track the cube from the hover until just before the descent. Its own angular speed is
    # fitted once the track spans 3 s: the turntable speed drifts by a few per cent within a
    # match and a cube can slip on the surface (Gazebo, 2026-12-01: one cube ran 8 % slow and
    # the common-speed gate was 1.4 s early), so the rigid-turntable speed from the watch pose
    # is only the starting guess (FIXES.md 9).
    local, speed = {}, omega
    while clock() < start_descent() - .6 and not rospy.is_shutdown():
        observe_tracks(arm, detector, fk, rospy, clock, center, .5, local)
        track = local.get(name, [])
        if len(track) >= 4 and track[-1][0] - track[0][0] >= 3.:
            own, _ = fit_turntable({name: track}, center)
            if own is not None and .75 < own / omega < 1.25:
                speed = own
        _, seen = fit_turntable({name: track} if track else {}, center, speed)
        if name in seen:
            # The hover camera tracks this very cube near the intercept: trust it over the
            # watch-pose prediction (was: changes over 3 s were rejected, which kept a gate 3 s
            # late in Gazebo, FIXES.md 9). Only a jump that no speed error explains is ignored.
            new_gate = clock() + eta(seen[name], speed, target, clock())
            if abs(new_gate - gate) < 8.:
                gate = new_gate
        if clock() + 8 >= deadline:
            return None
    track = local.get(name, [])
    note(arm, "turntable_gate", name=name, gate_in_s=gate - clock(), t_low=plan["t_low"],
         speed=speed, omega=omega, track_s=track[-1][0] - track[0][0] if track else 0.,
         margin_s=timing_margin_s(plan["psi"], speed, b["r"]),
         camera_upstream=plan["camera_upstream"])
    while clock() < start_descent() and not rospy.is_shutdown():
        rospy.sleep(.02)
    if clock() > start_descent() + .2:
        return None    # the pads would reach cube height too late in the safe interval
    move(arm, plan["low"])
    note(arm, "turntable_down", name=name, before_gate_s=gate - clock())
    if clock() > gate + safe_window_s(plan["psi"], speed, b["r"]) - CLOSE_S:
        # The cube is more than about 10 mm past the pads' centre: too far off-centre to close.
        open_fingers(arm, rospy, clock)
        move(arm, plan["high"])
        return None
    while clock() < gate - .1 and not rospy.is_shutdown():
        rospy.sleep(.02)
    width = grasp_block(arm, rospy, clock)
    note(arm, "turntable_grasp", name=name, width_mm=width, late_s=clock() - gate)
    if not np.isfinite(width):
        raise RuntimeError("Unknown finger width after turntable grasp.")
    if not holding(width):
        # Narrower than a block means the fingers closed on nothing (about 47 mm where the
        # controller stops at the grasp target, near 0 on a hand that closes fully). Wider
        # than a block (e.g. a cube caught across its diagonal) is the ambiguous case.
        if width > held_mm()[1]:
            raise RuntimeError("Ambiguous turntable grasp width; inspect before opening.")
        open_fingers(arm, rospy, clock)
        move(arm, plan["high"])
        return None
    # place_dynamic lifts the cube clear of the turntable and checks for a slip.
    return dict(name=name, kind="cube", height=.05, rotation=plan["rotation"], grasp_z_offset=.003)
