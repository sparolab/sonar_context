"""Aracati 2017 bag -> pose_gt.txt and polar images of two samplings (run inside the image of Dockerfile.slam).

    python3 aracati_extract.py <bag> <out folder>

The fan images are resampled to range bins x beams with the geometry of applications/slam (130 deg, 750 x 300,
apex at the bottom centre), as fan_to_polar() of the C++ library does.
"""
import sys
from pathlib import Path

import cv2
import numpy as np
import rosbag

FOV, BINS, BEAMS = 130.0, 750, 300
STEP = 1.0      # m, keyframe spacing (default of the sonar-context command)
UNIFORM = 898   # images of the uniform sampling


def polar_maps(height, width):
    half = np.radians(FOV / 2)
    reach = min(height, (width / 2) / np.sin(half))
    rho = (np.arange(BINS) + 0.5) / BINS * reach
    theta = -half + (np.arange(BEAMS) + 0.5) / BEAMS * 2 * half
    x = width / 2 + rho[:, None] * np.sin(theta)
    y = height - rho[:, None] * np.cos(theta)
    return x.astype(np.float32), y.astype(np.float32)


def main():
    bag, out = rosbag.Bag(sys.argv[1]), Path(sys.argv[2])
    out.mkdir(parents=True, exist_ok=True)
    gt = []
    for _, m, t in bag.read_messages(["/pose_gt"]):
        p, q = m.pose.position, m.pose.orientation
        gt.append([m.header.stamp.to_sec(), t.to_sec(), p.x, p.y, p.z, q.x, q.y, q.z, q.w])
    gt = np.array(gt)
    np.savetxt(out / "pose_gt.txt", gt, fmt="%.9f")
    stamps = np.array([m.header.stamp.to_sec() for _, m, _ in bag.read_messages(["/son/compressed"])])
    xy = np.stack([np.interp(stamps, gt[:, 0], gt[:, i]) for i in (2, 3)], axis=1)
    by_distance = [0]
    for i in range(1, len(xy)):
        if np.linalg.norm(xy[i] - xy[by_distance[-1]]) >= STEP:
            by_distance.append(i)
    samplings = {"1m": by_distance, "uniform": np.linspace(0, len(xy) - 1, UNIFORM).round().astype(int).tolist()}
    wanted = set(sum(samplings.values(), []))
    polar, maps = {}, None
    for i, (_, m, _) in enumerate(bag.read_messages(["/son/compressed"])):
        if i in wanted:
            fan = cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_GRAYSCALE)
            if maps is None:
                maps = polar_maps(*fan.shape)
                print("fan image", fan.shape, m.format)
            polar[i] = cv2.remap(fan, maps[0], maps[1], cv2.INTER_LINEAR)
    print(len(stamps), "images,", len(gt), "ground-truth poses,", round(stamps[-1] - stamps[0], 1), "s")
    for name, idx in samplings.items():
        np.savez_compressed(out / f"polar_{name}.npz", polar=np.stack([polar[i] for i in idx]), xy=xy[idx],
                            stamps=stamps[idx])
        print(name, len(idx), "images")


if __name__ == "__main__":
    main()
