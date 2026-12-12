"""Shared arm helpers and single-step static checks (observe, pregrasp, pick)."""
import numpy as np
from kinematics.calculateFK import FK
from kinematics.IK_position_null import IK
from gripper import holding, open_fingers, width_mm


VIEW = np.array([-0.1036, -0.0450, -0.2051, -1.7048, -0.0092, 1.6607, 0.4778])


def grasp_rotation(block):
    axis = block[:3, np.argmin(np.abs(block[2, :3]))]
    yaw = (np.arctan2(axis[1], axis[0]) + np.pi / 4) % (np.pi / 2) - np.pi / 4
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, s, 0], [s, -c, 0], [0, 0, -1]])


def solve(ik, seed, rotation, position):
    target = np.eye(4)
    target[:3, :3] = rotation
    target[:3, 3] = position
    q, _, ok, message = ik.inverse(target, seed, alpha=0.5)
    if not ok:
        raise RuntimeError("IK: " + str(message))
    return q


def move(arm, q):
    arm.safe_move_to_position(q)
    measured = np.asarray(arm.get_positions()).reshape(7)
    if not np.isfinite(measured).all() or np.max(np.abs(measured - q)) > 0.02:
        raise RuntimeError("Commanded pose was not reached.")
    return measured


def run_debug(stage, team, arm, detector, rospy, clock):
    """Single steps of a static pick, for a first look at a new setup (final.py observe,
    pregrasp, pick). They use the same scan, close look and grasp as the match.

    observe: scan the source platform and print what is there.
    pregrasp: also go to the close look above the block the match would take first and report
        whether the camera sees it there and how far its position moves.
    pick: also grasp that block and lift it 6 cm.
    """
    from static_stack import (LOOK_HEIGHT, capture, find_rectangles, go, look_position,
                              pick_static, rect_rotation, source_center)
    from perception import flat_yaw, layer, nearest, scan, snap_z
    fk, ik = FK(), IK()
    source = source_center(team)
    blocks = capture(arm, detector, fk, ik, rospy, clock, team, False)
    rects = find_rectangles(blocks, source)
    for key, pose in sorted(blocks.items()):
        yaw = flat_yaw(pose[:3, :3])
        print("{:18s} xyz (m) {}  layer {}  yaw {}{}".format(
            key, np.round(pose[:3, 3], 3), layer(pose[2, 3]),
            "tilted pose" if yaw is None else "{:+.0f} deg".format(np.degrees(yaw)),
            "  rectangle" if key in rects else ""), flush=True)
    choices = [(n, p) for n, p in blocks.items()
               if np.max(np.abs(p[:2, 3] - source)) < .14 and layer(p[2, 3]) <= 1]
    print("Blocks on the source platform:", len(choices), "of 4 expected at the start.", flush=True)
    if stage == "observe" or not choices:
        return {"static_seen": len(choices)}
    name, pose = max(choices, key=lambda item: (layer(item[1][2, 3]), item[0] in rects))
    environment = getattr(arm, "environment", "sim")
    refine = ((lambda q: rect_rotation(q, environment, "rect" in name.lower()))
              if name in rects else grasp_rotation)
    rotation = refine(pose)
    if rotation is None:
        raise RuntimeError("Rectangle pose not as expected (long axis not horizontal).")
    print("Target:", name, np.round(pose[:3, 3], 3), flush=True)
    open_fingers(arm, rospy, clock)
    if stage == "pregrasp":
        xyz = pose[:3, 3].copy()
        xyz[2] = snap_z(xyz[2])
        try:
            go(arm, fk, ik, look_position(detector, rotation, xyz, LOOK_HEIGHT), rotation)
        except RuntimeError as exc:
            print("Close look pose not reached ({}); the match grasps from the source scan."
                  .format(exc), flush=True)
            return {"name": name, "close_look_seen": False, "shift_mm": None}
        seen = nearest(scan(arm, detector, fk, rospy, clock, duration=.6), xyz, radius=.03)
        shift = None if seen is None else (seen[1][:2, 3] - xyz[:2]) * 1000
        print("Close look: block", "seen, position moved (mm) {}".format(np.round(shift, 1))
              if seen is not None else "NOT seen; the match grasps from the source scan", flush=True)
        return {"name": name, "close_look_seen": seen is not None, "shift_mm": shift}
    pick_static(arm, detector, fk, ik, rospy, clock, name, pose, rotation, refine)
    ee = fk.forward(arm.get_positions())[1]
    go(arm, fk, ik, ee[:3, 3] + [0., 0., .06], ee[:3, :3])
    rospy.sleep(.5)
    width = width_mm(arm)
    print("Width after lift (mm):", round(width, 1), "- holding" if holding(width) else "- NOT holding")
    return {"name": name, "postlift_width_mm": width, "held": bool(holding(width))}


if __name__ == "__main__":
    from final import main
    main()
