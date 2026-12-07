"""Depth projection shared by live and recorded semantic mapping."""

import cv2
import numpy as np

OPTICAL = "camera_color_optical_frame"
DYNAMIC_LABELS = {"person", "cat", "dog"}
MIN_DEPTH_M, MAX_DEPTH_M = 0.4, 4.0


def object_point(box, depth, camera):
    x1, y1, x2, y2 = box
    # Sample the inner 70% of the box and give the middle more influence.
    if x2 - x1 < 6 or y2 - y1 < 6:
        return None
    u, v = np.meshgrid(
        np.rint(np.linspace(x1 + 0.15 * (x2 - x1), x2 - 0.15 * (x2 - x1), 25)).astype(int),
        np.rint(np.linspace(y1 + 0.15 * (y2 - y1), y2 - 0.15 * (y2 - y1), 25)).astype(int),
    )
    u = np.clip(u, 0, depth.shape[1] - 1)
    v = np.clip(v, 0, depth.shape[0] - 1)
    z = depth[v, u].astype(float) * 0.001
    center_x, center_y = (x1 + x2) / 2, (y1 + y2) / 2
    radius = ((u - center_x) / (x2 - x1)) ** 2 + ((v - center_y) / (y2 - y1)) ** 2
    valid = (MIN_DEPTH_M <= z) & (z <= MAX_DEPTH_M)
    if np.count_nonzero(valid) < 30:
        return None
    u, v, z, radius = u[valid], v[valid], z[valid], radius[valid]
    bins = np.floor(z / 0.06).astype(int)
    counts = np.bincount(bins, weights=np.exp(-20 * radius))
    support = np.convolve(counts, np.ones(3), mode="same")
    peaks = np.flatnonzero((support >= 0.55 * support.max()) &
                          (support >= np.r_[0, support[:-1]]) &
                          (support >= np.r_[support[1:], 0]))
    seed = (peaks[0] + 0.5) * 0.06
    keep = abs(z - seed) <= max(0.09, 0.04 * seed)
    if np.count_nonzero(keep) < 20:
        return None
    pixels = np.column_stack((u[keep], v[keep])).astype(np.float64)
    rays = cv2.undistortPoints(pixels.reshape(-1, 1, 2), camera[0], camera[1]).reshape(-1, 2)
    depths = z[keep]
    points = np.column_stack((rays * depths[:, None], depths))
    median = np.median(points, axis=0)
    return median, len(depths), float(np.median(abs(depths - median[2])))
