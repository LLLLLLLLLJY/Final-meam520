"""Block estimates built on what holds in Gazebo and on the robot alike (FIXES.md 10).

The simulated camera is noise-free, wide (78 x 49 deg) and names every block uniquely. The real
one is narrower (65 x 39 deg, course calibration_camera*.yaml), noisy "particularly in the
orientation" (handout 3.3), and the course vision callback gives a cube and a rectangle of the
same index one name. So nothing here trusts a single frame, a block name, a measured height or
a full measured orientation:

- a block is a cluster of detections in space; the name is only a label;
- its height is the layer it rests in (surfaces at 0.200 m, blocks 50 mm), not the measured z;
- its orientation is one yaw angle, defined modulo 90 deg, averaged over the frames whose pose
  is a block resting on a face;
- a detection at the tool point is the block in the gripper.
"""
import numpy as np

SURFACE_Z = .200     # top of the platforms and of the turntable in the base frame (handout 2)
# Camera height check (FIXES.md 16): heights of bottom-layer blocks on the platforms as the
# camera measures them. Their median minus the nominal height is the camera's own z error, to
# be taken off a measured turntable height.
GROUND = []


def ground_bias():
    """Camera z error from the platforms' bottom-layer blocks, or None before 3 are seen."""
    if len(GROUND) < 3:
        return None
    return float(np.median(GROUND)) - (SURFACE_Z + BLOCK / 2)


def level(z):
    """A measured block height with the camera's own z error (ground_bias) taken off."""
    bias = ground_bias()
    return z if bias is None else z - bias
BLOCK = .050         # block edge; a rectangle is 2 x 1 x 1 of these
SETTLE_S = .15       # camera latency after a move has returned (the course move already pauses)
SAME_BLOCK = .025    # detections of one block agree to this (m); block centers are >= 50 mm apart
HELD_RADIUS = .045   # a detection this close to the tool point is the held block


def layer(z):
    """Index of the 50 mm layer of a block center at height z (0 = resting on the surface)."""
    return int(max(0, round((z - SURFACE_Z - BLOCK / 2) / BLOCK)))


def snap_z(z):
    """Height of the center of a block in the layer nearest z."""
    return SURFACE_Z + BLOCK / 2 + BLOCK * layer(z)


def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def flat_yaw(R):
    """Yaw in [-45, 45) deg (rad) of a block resting on any face, or None when no block axis is
    within about 25 deg of vertical (a pose the vision system got wrong)."""
    up = np.abs(np.asarray(R)[2, :3])
    if up.max() < .9:
        return None
    axis = np.asarray(R)[:3, int(np.argmin(up))]
    return float((np.arctan2(axis[1], axis[0]) + np.pi / 4) % (np.pi / 2) - np.pi / 4)


def mean_yaw(yaws):
    """Mean of angles defined modulo 90 deg."""
    return float(np.angle(np.mean(np.exp(4j * np.asarray(yaws, float)))) / 4)


def yaw_gap(a, b):
    """Difference of two angles defined modulo 90 deg, in [-45, 45) deg (rad)."""
    return float((a - b + np.pi / 4) % (np.pi / 2) - np.pi / 4)


def summarize(samples):
    """One pose from several detections of a resting block.

    Position: the median. Rotation: a detected one (it keeps the block's axis convention, which
    the rectangle grasp needs) turned about the vertical to the mean yaw of the flat frames.
    Returns (pose, flat) with flat False when no frame showed a block resting on a face.
    """
    xyz = np.median([p[:3, 3] for p in samples], axis=0)
    flat = [(flat_yaw(p[:3, :3]), p) for p in samples]
    flat = [(y, p) for y, p in flat if y is not None]
    if flat:
        mean = mean_yaw([y for y, _ in flat])
        yaw, best = min(flat, key=lambda item: abs(yaw_gap(item[0], mean)))
        rotation = rot_z(yaw_gap(mean, yaw)) @ best[:3, :3]
    else:
        rotation = samples[-1][:3, :3]
    pose = np.eye(4)
    pose[:3, :3], pose[:3, 3] = rotation, xyz
    return pose, bool(flat)


def group(polls, min_share=.3):
    """Blocks seen over several polls of the detector.

    polls: one list of (name, pose in the base frame) per poll. Detections are clustered in
    space per name; a cluster seen in fewer than min_share of the polls (and fewer than two)
    is dropped: a frame left over from before the move, a tag at the image edge. The largest
    cluster of a name keeps it; further ones get name#2, name#3 (two blocks under one name).
    Returns {key: pose}.
    """
    clusters = {}
    for frame in polls:
        for name, pose in frame:
            for members in clusters.setdefault(name, []):
                center = np.mean([p[:3, 3] for p in members], axis=0)
                if np.linalg.norm(pose[:3, 3] - center) < SAME_BLOCK:
                    members.append(pose)
                    break
            else:
                clusters[name].append([pose])
    need = max(2, int(np.ceil(min_share * len(polls))))
    blocks = {}
    for name, found in clusters.items():
        found = sorted((m for m in found if len(m) >= need), key=len, reverse=True)
        for i, members in enumerate(found):
            blocks[name if i == 0 else "{}#{}".format(name, i + 1)] = summarize(members)[0]
    return blocks


def scan(arm, detector, fk, rospy, clock, duration=.9, settle=SETTLE_S):
    """Blocks in the base frame from a stationary arm: {key: pose}, see group().

    The block in the gripper (a detection at the tool point) is left out.
    """
    base_ee = fk.forward(arm.get_positions())[1]
    base_camera = base_ee @ detector.get_H_ee_camera()
    rospy.sleep(settle)
    polls = []
    until = clock() + duration
    while clock() < until and not rospy.is_shutdown():
        frame = []
        for name, p in detector.get_detections():
            p = base_camera @ np.asarray(p)
            if (p.shape == (4, 4) and np.isfinite(p).all()
                    and np.linalg.norm(p[:3, 3] - base_ee[:3, 3]) > HELD_RADIUS):
                frame.append((name, p))
        polls.append(frame)
        rospy.sleep(.1)
    return group(polls)


def nearest(blocks, xyz, radius=.02):
    """(key, pose) of the block nearest xyz within `radius` in xy and in the same layer, or None."""
    best = None
    for key, p in blocks.items():
        d = float(np.linalg.norm(p[:2, 3] - xyz[:2]))
        if d < radius and layer(p[2, 3]) == layer(xyz[2]) and (best is None or d < best[0]):
            best = (d, key, p)
    return None if best is None else best[1:]


def look_position(detector, rotation, xyz, height):
    """Tool position, for a tool held with `rotation`, that puts the camera `height` from the
    top face of a block centered at xyz, with its optical axis through the middle of that face.

    The camera sits a few cm beside and above the tool point and that offset differs between
    Gazebo and the two robots, so it is read from get_H_ee_camera() (FIXES.md 10).
    """
    H = detector.get_H_ee_camera()
    axis = np.asarray(rotation) @ H[:3, 2]                  # optical axis in the base frame
    camera = np.asarray(xyz, float) + [0., 0., BLOCK / 2] - height * axis
    return camera - np.asarray(rotation) @ H[:3, 3]
