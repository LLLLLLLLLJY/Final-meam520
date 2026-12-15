"""Turntable picks: watch the upstream arc, predict arrivals, wait beside the path, close.

1. Watch. From a raised pose whose camera looks straight down on the intercept point, track
   every dynamic block. The blocks ride one rigid turntable, so one angular speed is fitted
   across all tracks and its sign (direction) comes from the data, not from an assumption; a
   cube tracked for 3 s or more gets its own speed (FIXES.md 9).
2. Choose, and keep watching. Predict when each cube reaches the intercept (the point of its
   circle nearest the robot) and take the earliest arrival that leaves time for the two moves,
   each predicted from its joint distance and this run's measured move durations. The arm
   stays at the watch pose, refitting, until the last moment that still leaves that time: the
   arrival is then predicted about 10 s ahead from the pose that sees the cube best. Was:
   leave as soon as a cube was chosen (up to 35 s ahead) and correct the arrival from the
   hover. The robots' cameras sit beside the tool and are narrower than Gazebo's, so from the
   hover they see the cube late or not at all (FIXES.md 10).
3. Intercept. Hover above the intercept with the fingers aligned to the cube's faces (the jaws
   do not square a yawed cube: Gazebo, 2026-12-01). An aligned pad stands in the cube's path
   unless the cube's faces are radial, so the descent is timed: the pads are below cube-top
   height for the last PAD_LEAD_S of the descent, and that interval plus the closing is centred
   on the cube's arrival. A cube whose yaw, or whose arrival-time uncertainty, leaves too short
   a safe interval is skipped. Other tracked blocks must not pass under the pads meanwhile.
   A view of the cube from the hover, when there is one, still refines the arrival.
See FIXES.md 5, 9 and 10.
"""
import numpy as np
from static_pick import move, solve
from gripper import feedback, fingers, grasp_block, held_mm, holding, open_fingers, width_mm
from perception import BLOCK, SURFACE_Z, flat_yaw, ground_bias, mean_yaw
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
# The cube keeps moving while the pads come down and close. Best for the grasp is the cube
# at the tool point when the pads meet it, half-way through the closing: then an error in the
# arrival time or in the camera calibration has the same 20 mm of pad to spare on either side.
# Best for clearance is the whole interval centred on the arrival, which leaves the cube
# (PAD_LEAD_S + CLOSE_S) / 2 past the tool when the fingers have closed (7 mm at Gazebo's
# turntable speed). The first is used as far as the cube's yaw leaves room, and the cube is
# never more than MAX_PAST beyond the tool point (close_lag_s).
MAX_PAST = .008
MAX_LATE = .015            # a cube further past the tool point than this is not closed on
# Open pad to cube face is (79 - 50) / 2 = 14.5 mm; less 3 mm path bend, 2 mm radius error and
# 2 mm for the cube's own size and pose error.
GAP = .0075
MIN_MARGIN_S = .3          # timing slack kept on each side of the safe interval
MAX_WAIT_S = 40.           # longest wait at the watch pose for a reachable arrival
DEPART_SLACK_S = 1.5       # spare time at the hover before the descent has to start
OWN_SPEED_S = 3.           # track length from which a cube's own angular speed is used
# A track is fitted over its last 5 s, and over more only while the longer stretch shows the
# same speed and radius. A cube can slide on the turntable for a while (Gazebo, 2026-12-07: one
# drifted 10 mm outward over 11 s and its whole-track speed read 15 % high, the last 5 s within
# 1 %) and the turntable's own speed drifts by a few per cent, so old samples can mislead; with
# a noisy camera and a steady cube, more samples are what makes the arrival time sharp.
FIT_WINDOWS_S = (5., 10., 20.)
SPEED_DOUBT = .05          # a cube's own speed differs from the common one by this (relative)
HOVER_TRUST_S = 2.         # largest arrival-time correction accepted from the hover camera
MAX_SHIFT = .10            # farthest the watch pose moves upstream along the arc (m)
HEIGHT_GATE = .03          # a turntable block's measured center is this close to its true height
# Turntable height (FIXES.md 16). Ed #232 (2026-12-12): a team measured the real turntable well
# below the simulated 0.200 m; staff then raised it on a box of about 0.1 m, so it may now sit
# above it: measured heights up to TABLE_ABOVE over nominal are accepted. The grasp height stays nominal unless the camera, its own z
# error taken off with the platforms' bottom blocks, puts the turntable cubes HEIGHT_SHIFT or
# more away, consistently. Never lower than the course safety layer allows (gripper z 0.05 m).
HEIGHT_SHIFT = .010
MIN_GRASP_Z = .06
TABLE_ABOVE = .15
_heights = []              # measured centers of blocks on the turntable ring, this run
_table = {"z": None}       # last height used, for the log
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
    for _, pose in track[-30:]:
        yaw = flat_yaw(pose[:3, :3])        # None for a pose that is not a block lying flat
        if yaw is not None:
            radial = pose[:2, 3] - center
            angles.append(yaw - np.arctan2(radial[1], radial[0]))
    return mean_yaw(angles) if angles else None


def safe_window_s(psi, speed, r):
    """Half-width (s) of the interval around the cube's arrival in which open pads aligned to
    its faces can be at cube height: an aligned pad meets a face once the cube is more than
    GAP / |sin psi| along its path from the centre (while the two still overlap)."""
    return float(min(GAP / max(abs(np.sin(psi)), 1e-3) / (abs(speed) * r), 10.))


def close_lag_s(psi, speed, r, sigma=0.):
    """Time from the cube's arrival at the tool point to the fingers having closed.

    As short as the safe interval allows: the pads are at cube height for PAD_LEAD_S + CLOSE_S
    in all, and what is not after the arrival is before it, where it has to fit inside the
    safe interval with MIN_MARGIN_S and twice the arrival's standard deviation to spare.
    """
    whole = PAD_LEAD_S + CLOSE_S
    longest = min(whole / 2, MAX_PAST / (abs(speed) * r))
    needed = whole - (safe_window_s(psi, speed, r) - MIN_MARGIN_S - 2 * sigma)
    return float(np.clip(needed, min(CLOSE_S / 2, longest), longest))


def timing_margin_s(psi, speed, r, sigma=0.):
    """Slack left in the safe interval, beyond twice the arrival's standard deviation, when the
    pads go below cube-top height PAD_LEAD_S before the descent ends and the closing (CLOSE_S)
    follows, the fingers having closed close_lag_s() after the arrival."""
    lag = close_lag_s(psi, speed, r, sigma)
    return safe_window_s(psi, speed, r) - max(lag, PAD_LEAD_S + CLOSE_S - lag) - 2 * sigma


def radial_rotations(center, spot):
    """Tool z down with the closing axis (tool y) along the turntable radius at the spot."""
    u = (spot[:2] - center) / np.linalg.norm(spot[:2] - center)
    out = []
    for sign in (1., -1.):
        y = np.array([sign * u[0], sign * u[1], 0.])
        z = np.array([0., 0., -1.])
        out.append(np.column_stack([np.cross(y, z), y, z]))
    return out


def track_key(tracks, name, xy, t):
    """Key of the track that a detection called `name` at xy continues.

    The name alone does not identify a block: the course vision callback gives a cube and a
    rectangle of the same index one name on the robot, so both can arrive under it in a single
    frame. A detection that is not where the name's track just was goes to name#2, name#3.
    """
    key, i = name, 1
    while tracks.get(key):
        t_last, last = tracks[key][-1]
        dt = t - t_last
        if dt > 2.:
            return key                      # seen again after a gap: same key, checked by the fit
        if np.linalg.norm(xy - last[:2, 3]) < .03 + .05 * dt:
            return key
        i += 1
        key = "{}#{}".format(name, i)
    return key


def table_z():
    """Height of a turntable cube's center to grasp at (see HEIGHT_SHIFT)."""
    nominal = SURFACE_Z + BLOCK / 2
    bias = ground_bias()
    z = nominal
    if bias is not None and len(_heights) >= 20:
        recent = np.array(_heights[-300:])
        m = float(np.median(recent)) - bias
        spread = float(np.median(np.abs(recent - np.median(recent))))
        if (abs(m - nominal) >= HEIGHT_SHIFT and spread < .008
                and MIN_GRASP_Z <= m + .003 and m < nominal + TABLE_ABOVE):
            z = m
    if _table["z"] is None or abs(z - _table["z"]) > .002:
        _table["z"] = z
        if z != nominal:
            print("Turntable cubes measured at z = {:.3f} m (nominal {:.3f}).".format(z, nominal))
    return z


def observe_tracks(arm, detector, fk, rospy, clock, center, duration, tracks=None):
    camera = fk.forward(arm.get_positions())[1] @ detector.get_H_ee_camera()
    tracks = {} if tracks is None else tracks
    stop = clock() + duration
    while clock() < stop and not rospy.is_shutdown():
        t = clock()
        for name, relative in detector.get_detections():
            # A turntable block is a block on the turntable, whatever its name says.
            pose = camera @ np.asarray(relative)
            r = np.linalg.norm(pose[:2, 3] - center)
            if not np.isfinite(pose).all() or not RING[0] < r < RING[1]:
                continue
            # Depth is the noisiest part of a tag pose: the gate is wide and the grasp height
            # is the turntable's (table_z), not this block's measured one.
            if 0. < pose[2, 3] < SURFACE_Z + BLOCK / 2 + TABLE_ABOVE + .03:
                _heights.append(float(pose[2, 3]))
            if abs(pose[2, 3] - table_z()) > HEIGHT_GATE:
                continue
            key = track_key(tracks, name, pose[:2, 3], t)
            track = tracks.setdefault(key, [])
            if track and t - track[-1][0] > 2. and np.linalg.norm(
                    track[-1][1][:2, 3] - pose[:2, 3]) > .03 + .05 * (t - track[-1][0]):
                del track[:]                # another pass or another block: start over
            if not track or np.linalg.norm(track[-1][1][:2, 3] - pose[:2, 3]) > .0005:
                track.append((t, pose.copy()))
        rospy.sleep(.08)
    return tracks


def robust_line(t, y):
    """Line through (t, y) that a few wild points do not move.

    Start: the median slope between points half a track apart and the median offset. Then one
    least-squares fit on the points within 3 robust standard deviations of that line.
    Returns (slope, value at t[-1], residual standard deviation, mask of the points kept).
    """
    x = t - t[-1]
    h = max(1, len(t) // 2)
    slope = float(np.median((y[h:] - y[:-h]) / (t[h:] - t[:-h])))
    offset = float(np.median(y - slope * x))
    resid = y - slope * x - offset
    scale = 1.4826 * float(np.median(np.abs(resid)))
    keep = np.abs(resid) <= max(3 * scale, 1e-4)
    if keep.sum() >= 4 and np.ptp(x[keep]) > 0:
        slope, offset = (float(v) for v in np.polyfit(x[keep], y[keep], 1))
        resid = y - slope * x - offset
    return slope, offset, float(np.std(resid[keep])), keep


def slope_spread(t, y, parts=4):
    """Standard error of a fitted slope from leaving out one stretch of the track at a time
    (delete-one-block jackknife). Unlike the residuals' spread it also sees errors that last a
    while: a camera delay that changes, time stamps that lag, a cube that slips for a moment.
    Gazebo, 2026-12-07 (`final-h11`): samples 0.45 s late for one second of a 3 s track made a
    cube read 28 % fast with residuals that looked fine."""
    parts = min(parts, len(t) // 3)
    if parts < 2:
        return np.inf
    edges = np.linspace(t[0], t[-1], parts + 1)
    which = np.clip(np.searchsorted(edges, t, side="right") - 1, 0, parts - 1)
    slopes = []
    for i in range(parts):
        m = which != i
        if m.sum() < 3 or np.ptp(t[m]) <= 0:
            return np.inf
        slopes.append(np.polyfit(t[m], y[m], 1)[0])
    slopes = np.array(slopes)
    return float(np.sqrt((parts - 1) / parts * np.sum((slopes - slopes.mean()) ** 2)))


def fit_recent(t, theta, radii):
    """Line through the most recent stretch of a track that moves at one speed (see
    FIT_WINDOWS_S). Returns None for a track too short to fit."""
    best = None
    for window in FIT_WINDOWS_S:
        m = t >= t[-1] - window
        if m.sum() < 4 or np.ptp(t[m]) < .5:
            break
        slope, offset, sigma, keep = robust_line(t[m], theta[m])
        tk = t[m][keep]
        spread = float(np.sum((tk - tk.mean()) ** 2))
        error = sigma / np.sqrt(spread) if spread > 0 else np.inf
        fit = dict(slope=slope, offset=offset, sigma=sigma, n=int(keep.sum()), mask=m,
                   t_mean=float(tk.mean()), t_spread=spread, r=float(np.median(radii[m])),
                   error=max(error, slope_spread(tk, theta[m][keep])))
        if best is not None and not (
                abs(slope - best["slope"]) <= 2 * (best["error"] + fit["error"])
                and abs(fit["r"] - best["r"]) < .003 and sigma <= 1.5 * best["sigma"] + 1e-4):
            break
        best = fit
        if m.all():
            break
    return best


def fit_turntable(tracks, center, omega=None, prior=None):
    """Common angular speed and each block's state.

    Returns (omega, blocks). blocks[name]: angle at time ref, speed (the block's own once its
    track spans OWN_SPEED_S and agrees with the common one to 25 %, else the common one),
    radius, latest pose, and what the arrival-time uncertainty needs (see eta_sigma):
    omega_error is the relative standard error of the common speed, from the fits behind it.
    With omega given, it is used as the common speed (short windows). prior: (omega, relative
    error) from earlier in the match, used while this call's own estimate is the worse one.
    """
    lines = {}
    for name, track in tracks.items():
        if len(track) < 4:
            continue
        t = np.array([v[0] for v in track])
        xy = np.array([v[1][:2, 3] for v in track]) - center
        theta = np.unwrap(np.arctan2(xy[:, 1], xy[:, 0]))
        radii = np.linalg.norm(xy, axis=1)
        fit = fit_recent(t, theta, radii)
        if fit is not None:
            lines[name] = (t, theta, radii, fit)
    if not lines:
        return omega, {}
    error = 0.
    if omega is None:
        # Longer fits give better slopes; take the median of the longest half.
        spans = sorted(lines, key=lambda n: -lines[n][3]["t_spread"])
        used = [lines[n][3] for n in spans[:max(1, (len(spans) + 1) // 2)]]
        omega = float(np.median([f["slope"] for f in used]))
        error = float(np.median([f["error"] for f in used]) / max(abs(omega), 1e-6))
        if prior is not None and prior[1] < error:
            omega, error = prior
    if abs(omega) < .005:      # a still turntable: nothing to time against
        return omega, {}
    blocks = {}
    for name, (t, theta, radii, fit) in lines.items():
        ref, m = float(t[-1]), fit["mask"]
        own = bool(np.ptp(t[m]) >= OWN_SPEED_S and .75 < fit["slope"] / omega < 1.25)
        speed, offset, sigma = fit["slope"], fit["offset"], fit["sigma"]
        if not own:
            speed = omega
            offset = float(np.median(theta[m] - speed * (t[m] - ref)))
            resid = theta[m] - speed * (t[m] - ref) - offset
            sigma = 1.4826 * float(np.median(np.abs(resid - np.median(resid))))
        r = fit["r"]
        noise = max(sigma * r, 1.4826 * float(np.median(np.abs(radii[m] - r))))
        if noise > .008:
            continue
        blocks[name] = dict(angle=offset, ref=ref, r=r, speed=float(speed), own=own,
                            latest=tracks[name][-1][1], noise=float(noise), sigma=float(sigma),
                            n=fit["n"], t_mean=fit["t_mean"], t_spread=fit["t_spread"],
                            first=float(t[0]), span=float(np.ptp(t)), fitted_s=float(np.ptp(t[m])),
                            omega_error=error, slope_error=fit["error"])
    return omega, blocks


def eta(block, target, now):
    """Seconds until the block reaches the target angle, going the way the turntable turns."""
    speed = block["speed"]
    angle_now = block["angle"] + speed * (now - block["ref"])
    return float((np.sign(speed) * (target - angle_now)) % (2 * np.pi) / abs(speed))


def eta_sigma(block, target, now):
    """Standard deviation (s) of eta(): the fitted line's uncertainty at the arrival time for a
    block with its own speed; otherwise the offset's uncertainty plus, over the time since the
    track's middle, what the common speed is off by: its own standard error and SPEED_DOUBT."""
    ahead = now + eta(block, target, now) - block["t_mean"]
    if block["own"] and block["t_spread"] > 0:
        var = block["sigma"] ** 2 / block["n"] + (block["slope_error"] * ahead) ** 2
    else:
        doubt = np.hypot(SPEED_DOUBT, block.get("omega_error", 0.))
        var = block["sigma"] ** 2 / block["n"] + (doubt * block["speed"] * ahead) ** 2
    return float(np.sqrt(var) / abs(block["speed"]))


def path_conflict(blocks, name, target, r, t_from, t_to):
    """Name of another tracked block that passes under the pads or the held cube between
    t_from and t_to, else None. Path coordinates at the intercept: s along the travel, n along
    the radius from the target's circle."""
    for other, b in blocks.items():
        if other == name:
            continue
        rho = BLOCK_RADIUS["rect" if "rect" in other.lower() else "cube"]
        for t in np.arange(t_from, t_to, .1):
            a = b["angle"] + b["speed"] * (t - b["ref"]) - target
            s, n = b["r"] * np.sin(a), b["r"] * np.cos(a) - r
            if abs(s) < PAD_HALF + rho and abs(n) < PAD_OUT + rho:
                return other
    return None


def watch(arm, ik, side, shift=0.):
    """Move to the watch pose, `shift` m along base x from the one above the intercept."""
    seed = np.array([side * 1.25, -.13, 0, -1.7, 0, 1.58, .78])
    for y, z in WATCH:
        try:
            q = solve(ik, seed, watch_rotation(side), [shift, side * y, z])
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
    z = table_z()                  # the turntable's height, not this block's measured one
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
    if fingers(arm) != "empty":
        raise RuntimeError("Inspect the gripper before starting a turntable pick.")
    side = 1 if team == "red" else -1
    center = np.array([0., side * .990])
    target = -side * np.pi / 2
    open_fingers(arm, rospy, clock)
    shift = getattr(arm, "watch_shift", 0.)
    view = watch(arm, ik, side, shift)
    place_time = 6 * move_time(arm) + 4 if place_time is None else place_time
    tracks, plans, reported = {}, {}, set()
    began = clock()
    give_up = began + MAX_WAIT_S
    window, omega = 2.0, None
    while not rospy.is_shutdown():
        observe_tracks(arm, detector, fk, rospy, clock, center, window, tracks)
        window = 1.0
        now = clock()
        for name in [n for n, tr in tracks.items() if tr and now - tr[-1][0] > 30]:
            del tracks[name]          # left the view long ago
        omega, blocks = fit_turntable(tracks, center, prior=getattr(arm, "turntable_speed", None))
        if blocks:
            # The turntable keeps its speed through a match: the best estimate so far serves
            # the next attempt, whose tracks start short.
            error = max(next(iter(blocks.values()))["omega_error"], .01)
            if error < getattr(arm, "turntable_speed", (0., np.inf))[1]:
                arm.turntable_speed = (omega, error)
        floor = 2 * predict_move(arm, view, view) + .5
        if blocks and "fit" not in reported:
            note(arm, "turntable_fit", omega=omega, floor_s=floor, shift=shift,
                 blocks={n: dict(r=b["r"], eta=eta(b, target, now)) for n, b in blocks.items()})
            reported.add("fit")
        pending, late = None, None
        for e, name in sorted((eta(b, target, now), n) for n, b in blocks.items()):
            b = blocks[name]
            if "rect" in name.lower() or b["r"] < MIN_RADIUS:
                continue
            if e > MAX_ETA_S or now + e + place_time >= deadline:
                continue
            psi = face_offset(tracks[name], center)
            if psi is None:
                continue              # no frame yet showed this block lying flat
            # The arrival has to fit the safe interval with twice its standard deviation to
            # spare while the match leaves time for another pick and place after this one, and
            # with once when it does not: then a cube passed over is a cube not scored.
            sigma = eta_sigma(b, target, now)
            last = deadline - (now + e + place_time) < place_time + 2 * floor
            if last:
                sigma /= 2
            if timing_margin_s(psi, b["speed"], b["r"], sigma) < MIN_MARGIN_S - 1e-9:
                if (name, "skewed") not in reported:
                    note(arm, "turntable_skewed", name=name, face_deg=np.degrees(psi),
                         sigma_s=sigma, last_chance=bool(last))
                    reported.add((name, "skewed"))
                continue
            old = plans.get(name)
            if old is None or abs(old[0] - psi) > np.radians(3) or abs(old[1] - b["r"]) > .003:
                plans[name] = old = (psi, b["r"], plan_for(ik, arm, view, center, target,
                                                           b["speed"], b, psi))
            plan = old[2]
            if plan is None:
                if (name, "unreachable") not in reported:
                    note(arm, "turntable_unreachable", name=name, r=b["r"])
                    reported.add((name, "unreachable"))
                continue
            lead = plan["t_high"] + plan["t_low"] + DEPART_SLACK_S
            if e < lead - DEPART_SLACK_S + .5:
                # Too close now; a later cube may still fit. A cube that only came into view
                # this late says the view starts too close to the intercept for this
                # turntable speed and this camera.
                if (name, "late") not in reported:
                    note(arm, "turntable_late", name=name, eta=e, needs=lead - DEPART_SLACK_S + .5,
                         tracked_s=b["span"])
                    reported.add((name, "late"))
                if b["first"] > began + 1.5:
                    short = lead + 1.5 - (e + now - b["first"])
                    if short > 0 and (late is None or short > late[0]):
                        late = (short, abs(b["speed"]) * b["r"])
                continue
            other = path_conflict(blocks, name, target, b["r"],
                                  now + e - PAD_LEAD_S - 1., now + e + 3.)
            if other is not None:
                if (name, "conflict") not in reported:
                    note(arm, "turntable_conflict", name=name, other=other)
                    reported.add((name, "conflict"))
                continue
            plan = dict(plan, sigma=sigma)
            pending = (name, b, plan, e, lead, sigma, last)
            break
        if pending is not None:
            name, b, plan, e, lead, sigma, last = pending
            if e - lead > .25:
                # Stay where the camera sees the cube until the moves have to start: every
                # second here shortens the prediction and lengthens the track behind it.
                window = float(np.clip(e - lead - .1, .2, 1.))
                give_up = max(give_up, now + e - lead + 2.)
                continue
            note(arm, "turntable_choice", name=name, eta=e, sigma_s=sigma, last_chance=bool(last),
                 omega_error=b["omega_error"], r=b["r"], omega=omega,
                 speed=b["speed"], own_speed=b["own"], track_s=b["span"], fitted_s=b["fitted_s"],
                 t_high=plan["t_high"], t_low=plan["t_low"], hover=plan["hover"],
                 face_deg=np.degrees(plan["psi"]), waited_s=clock() - began)
            return intercept(arm, detector, fk, rospy, clock, center, target, name, b, plan,
                             deadline)
        if late is not None and abs(shift) < MAX_SHIFT - .005:
            # Look further upstream by the distance the cube covers in the missing time.
            upstream = -np.sign(omega) * -np.sin(target)
            new = shift + upstream * min(MAX_SHIFT - abs(shift), late[0] * late[1] + .02)
            try:
                view = watch(arm, ik, side, new)
            except RuntimeError:
                shift = float(np.sign(shift or 1.) * MAX_SHIFT)     # stop trying
                view = watch(arm, ik, side, getattr(arm, "watch_shift", 0.))
            else:
                shift = arm.watch_shift = float(new)
                note(arm, "watch_shifted", shift=shift, late_s=late[0])
            tracks, plans = {}, {}
            began, window = clock(), 2.0
            continue
        if clock() > give_up or deadline - clock() < place_time + floor + 5:
            break
    note(arm, "turntable_no_candidate", omega=omega if tracks else None, seen=sorted(tracks))
    return None


def intercept(arm, detector, fk, rospy, clock, center, target, name, b, plan, deadline):
    move(arm, plan["high"])
    if eta(b, target, clock()) > np.pi / abs(b["speed"]):
        # The move took so long that the cube has passed; its next arrival is a turn away.
        note(arm, "turntable_passed", name=name)
        return None
    gate = first_gate = clock() + eta(b, target, clock())
    speed = b["speed"]
    # The pads are at cube height for the last PAD_LEAD_S of the descent and the CLOSE_S of
    # closing; the fingers have closed close_lag_s() after the arrival, so the descent ends
    # that long minus CLOSE_S after the gate (before it on a fast turntable).
    lag = close_lag_s(plan["psi"], speed, b["r"], plan.get("sigma", 0.))
    start_descent = lambda: gate + lag - CLOSE_S - plan["t_low"]
    # The arrival was predicted at the watch pose and stands on its own. If the hover camera
    # also sees a block on this cube's circle arriving within HOVER_TRUST_S of it, that block
    # is the cube and its arrival, seen from beside the gripper, replaces the prediction. The
    # cube is recognised by where it is: its name may be shared (FIXES.md 10).
    local, track = {}, []
    while clock() < start_descent() - .6 and not rospy.is_shutdown():
        observe_tracks(arm, detector, fk, rospy, clock, center, .5, local)
        _, seen = fit_turntable(local, center, speed)
        now = clock()
        near = [(abs(now + eta(c, target, now) - gate), key) for key, c in seen.items()
                if abs(c["r"] - b["r"]) < .015]
        if near and min(near)[0] < HOVER_TRUST_S:
            key = min(near)[1]
            gate = now + eta(seen[key], target, now)
            speed, track = seen[key]["speed"], local[key]
        if clock() + 8 >= deadline:
            return None
    note(arm, "turntable_gate", name=name, gate_in_s=gate - clock(), t_low=plan["t_low"],
         speed=speed, hover_seen=bool(track), hover_shift_s=gate - first_gate,
         track_s=track[-1][0] - track[0][0] if track else 0.,
         margin_s=timing_margin_s(plan["psi"], speed, b["r"], plan.get("sigma", 0.)), lag_s=lag,
         camera_upstream=plan["camera_upstream"])
    while clock() < start_descent() and not rospy.is_shutdown():
        rospy.sleep(.02)
    if clock() > start_descent() + .2:
        return None    # the pads would reach cube height too late in the safe interval
    move(arm, plan["low"])
    note(arm, "turntable_down", name=name, before_gate_s=gate - clock())
    if clock() + CLOSE_S > gate + min(MAX_LATE / (abs(speed) * b["r"]),
                                      safe_window_s(plan["psi"], speed, b["r"])):
        # The descent came back late: by the time the fingers have closed the cube is too far
        # past the tool point, or (a yawed cube) a pad is in its way.
        open_fingers(arm, rospy, clock)
        move(arm, plan["high"])
        return None
    while clock() < gate + lag - CLOSE_S and not rospy.is_shutdown():
        rospy.sleep(.02)
    width = grasp_block(arm, rospy, clock)
    note(arm, "turntable_grasp", name=name, width_mm=width, late_s=clock() - gate)
    # Blind (gripper.FEEDBACK False): the grasp is assumed; the tower check counts the placement.
    if feedback() and not holding(width):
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
