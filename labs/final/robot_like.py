"""Test only: make Gazebo's block detections look like the robot's (final.py --perception robot).

Gazebo reports every block whose box is mostly inside a 78 x 49 deg image, exactly, under a
unique name. The course files describe a different camera on the robots, and this wrapper
re-creates each difference so the match code can be tried against it before a lab slot:

- Mount: get_H_ee_camera() of the red or blue robot (core/interfaces.py). Detections are
  re-expressed for a camera at that mount, so code that reads the mount is exercised.
- Field of view: the course calibration (config/calibration_camera1.yaml: 800 x 448 px,
  f = 629 px, about 65 x 39 deg), times `zoom` to try a narrower one. A block is reported only
  while one of its tags is whole inside the image and turned toward the camera, as AprilTag
  detection needs; not when most of its box is.
- Noise: a few mm sideways, more in depth, a few degrees in orientation, now and then a tag
  pose flipped by tens of degrees (handout 3.3: "noisy, particularly the orientation"), a
  missing frame here and there, and a fixed calibration error of the mount.
- Names and axes: every block is cube<index>_static/dynamic (vision_cb ignores the type); with
  `share` a rectangle takes the index of a cube in the same frame, the collision the robot can
  produce. A cube's frame can have any face up; a rectangle's long side is its z axis
  (getBlockPose.py), not x as in Gazebo.
- Delay: frames are `latency` s old.
- `near`: nothing closer than this to the camera is reported (m). What our teammate saw at the
  robot on the first lab slot: the block leaves the picture as the gripper comes close.

None of the numbers is measured on the robot; they are there to be varied. The match code must
not depend on them, and this file is never used on hardware.
"""
import itertools
import zlib

import numpy as np

MOUNT = {
    "sim": np.array([[0, -1, 0, .04243], [1, 0, 0, 0], [0, 0, 1, -.083], [0, 0, 0, 1.]]),
    "red": np.array([[0, -1, 0, 3.00e-2], [1, 0, 0, 0.14e-2], [0, 0, 1, -5.224e-2], [0, 0, 0, 1.]]),
    "blue": np.array([[0, -1, 0, 6.008e-2], [1, 0, 0, -1.5e-2], [0, 0, 1, -6.837e-2], [0, 0, 0, 1.]]),
}
IMAGE = (800, 448)
FOCAL, CENTER = (629.6, 628.4), (406.1, 244.6)
TAG = .0472                 # 37.73 mm tag plus its white border (tags.yaml, tag36h11)
RECT_AXES = np.array([[0., 0., 1.], [1., 0., 0.], [0., 1., 0.]])   # robot z axis = Gazebo x axis
# The course vision node since 2026-12-11 (upstream 4b5d135) relabels a rectangle's frame by
# H_FIX_RECT (long axis back on x) and names it rect<i>_*: node="1211" below.
H_FIX_RECT = np.array([[0., 1., 0.], [0., 0., 1.], [1., 0., 0.]])
CUBE_TURNS = [np.array(m, float) for m in
              (np.eye(3)[list(p)] * np.array(s)[:, None]
               for p in itertools.permutations(range(3)) for s in itertools.product((1, -1), repeat=3))
              if np.linalg.det(m) > 0]


def small_rotation(vector):
    angle = np.linalg.norm(vector)
    if angle < 1e-12:
        return np.eye(3)
    k = vector / angle
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * K @ K


class RobotLikeDetector:
    def __init__(self, detector, clock, mount="red", zoom=1., noise=1., latency=.12, drop=.1,
                 share=False, seed=0, near=0., node="1122"):
        self.detector, self.clock = detector, clock
        self.mount, self.zoom, self.noise = MOUNT[mount], float(zoom), float(noise)
        self.latency, self.drop, self.share, self.seed = float(latency), float(drop), bool(share), int(seed)
        self.rng = np.random.default_rng(seed)
        self.near = float(near)
        self.node = str(node)       # "1122": all blocks named cube*, rect long axis z; "1211": see H_FIX_RECT
        self.settings = dict(mount=mount, zoom=zoom, noise=noise, latency=latency, drop=drop,
                             share=share, seed=seed, near=near, node=node)
        # Fixed calibration error of the mount: about half a degree and 3 mm at noise 1.
        self.bias = np.eye(4)
        self.bias[:3, :3] = small_rotation(self.rng.normal(0, np.radians(.35), 3) * self.noise)
        self.bias[:3, 3] = self.rng.normal(0, .002, 3) * self.noise
        self.frames = []

    def get_H_ee_camera(self):
        return self.mount.copy()

    # --- what the camera would see -------------------------------------------------------

    def tags(self, rect):
        """(center, outward normal) of each tag in the Gazebo block frame."""
        out = []
        for axis in range(3):
            for sign in (1., -1.):
                normal = np.zeros(3)
                normal[axis] = sign
                center = normal * .025
                if rect:
                    # End caps at +-50 mm; ring-face tags on one half of the long side.
                    center = normal * (.05 if axis == 0 else .025) + (0 if axis == 0 else np.array([.025, 0, 0]))
                out.append((center, normal))
        return out

    def visible(self, pose, rect):
        fx, fy = FOCAL[0] * self.zoom, FOCAL[1] * self.zoom
        for center, normal in self.tags(rect):
            c = pose[:3, :3] @ center + pose[:3, 3]
            n = pose[:3, :3] @ normal
            if c[2] <= max(.03, self.near) or -(n @ c) / np.linalg.norm(c) < .3:   # too close, edge-on
                continue
            u = np.cross(normal, [1., 0, 0] if abs(normal[0]) < .9 else [0, 1., 0])
            u /= np.linalg.norm(u)
            v = np.cross(normal, u)
            inside = True
            for a, b in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
                p = pose[:3, :3] @ (center + TAG / 2 * (a * u + b * v)) + pose[:3, 3]
                px, py = fx * p[0] / p[2] + CENTER[0], fy * p[1] / p[2] + CENTER[1]
                inside = inside and p[2] > 0 and 0 <= px < IMAGE[0] and 0 <= py < IMAGE[1]
            if inside and fx * TAG / c[2] > 20:
                return True
        return False

    def degrade(self, name, pose, taken):
        rect = name.startswith("rect")
        pose = np.linalg.inv(self.mount) @ MOUNT["sim"] @ np.asarray(pose)    # for this mount
        if not self.visible(pose, rect) or self.rng.random() < self.drop:
            return None
        key = zlib.crc32(name.encode()) + self.seed
        turn = CUBE_TURNS[key % len(CUBE_TURNS)]
        if rect:
            turn = RECT_AXES @ H_FIX_RECT if self.node == "1211" else RECT_AXES
        depth = pose[2, 3]
        noisy = np.eye(4)
        wobble = self.rng.normal(0, np.radians(1.5), 3) * self.noise
        if self.rng.random() < .04 * self.noise:        # a flipped tag pose
            wobble[:2] += self.rng.choice([-1, 1]) * self.rng.uniform(.3, .6, 2)
        tilt = small_rotation(wobble)
        noisy[:3, :3] = tilt @ pose[:3, :3] @ turn
        # A tilted tag pose swings the block center, 25 mm behind the tag, with it.
        swing = (tilt - np.eye(3)) @ np.array([0., 0., .025])
        noisy[:3, 3] = pose[:3, 3] + swing + self.noise * self.rng.normal(
            0, [.002 * depth / .3, .002 * depth / .3, .012 * depth])
        kind = "static" if "static" in name else "dynamic"
        index = "".join(ch for ch in name.split("_")[0] if ch.isdigit())
        if self.node == "1211":
            if rect:
                # Ed #229: the robots' node reports a rectangle turned 90 deg about the vertical.
                noisy[:3, :3] = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]]) @ noisy[:3, :3]
            return "{}{}_{}".format("rect" if rect else "cube", index, kind), self.bias @ noisy
        if rect and self.share and taken.get(kind):
            index = taken[kind]
        return "cube{}_{}".format(index, kind), self.bias @ noisy

    def get_detections(self):
        now = self.clock()
        raw = list(self.detector.get_detections())
        taken = {}
        for name, _ in raw:
            if name.startswith("cube"):
                kind = "static" if "static" in name else "dynamic"
                taken.setdefault(kind, "".join(ch for ch in name.split("_")[0] if ch.isdigit()))
        frame = [d for d in (self.degrade(n, p, taken) for n, p in raw) if d is not None]
        self.frames = [f for f in self.frames if now - f[0] < 2.] + [(now, frame)]
        old = [f for f in self.frames if f[0] <= now - self.latency]
        return list(old[-1][1]) if old else []


def parse(text):
    """'mount=blue,zoom=1.3,share=1' -> keyword arguments for RobotLikeDetector."""
    kinds = dict(mount=str, zoom=float, noise=float, latency=float, drop=float, near=float,
                 share=lambda v: v not in ("0", "false", ""), seed=int, node=str)
    out = {}
    for item in filter(None, (text or "").split(",")):
        key, _, value = item.partition("=")
        out[key.strip()] = kinds[key.strip()](value.strip())
    return out
