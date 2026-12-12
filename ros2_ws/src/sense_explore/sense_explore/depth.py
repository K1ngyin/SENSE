"""Independent near-field braking check using the Astra optical transform."""
import numpy as np

from chassis_driver.autonomous_explore import DepthProjection, sensor_pose
from .planner import arcs


class DepthGuard:
    def __init__(self):
        self.intrinsics = None
        self.nearby = False
        self.all_zero = False
        self.routes = arcs(np.linspace(0., 0.55, 23))
        # Look past the Astra near blind zone at several heights above the floor.
        self.probes = np.stack(np.meshgrid([0.58, 0.72, 0.9],
                                           [-0.21, -0.105, 0., 0.105, 0.21],
                                           [0.07, 0.14, 0.22], indexing='ij'), axis=-1)

    def allowed(self, image, info, transform, speed):
        if (info.width, info.height, info.header.frame_id) != (
                image.width, image.height, image.header.frame_id):
            raise ValueError('depth calibration mismatch')
        key = (info.width, info.height, info.distortion_model, tuple(info.k), tuple(info.d))
        if key != self.intrinsics:
            self.camera = DepthProjection(info)
            self.intrinsics = key
        depth = self.camera.image_in_meters(image)
        rot, offset = sensor_pose(transform)
        # An arriving all-zero image is distinct from a stale or missing frame.
        self.all_zero = not depth.any()
        if self.all_zero:
            self.nearby = False
            return np.zeros(len(self.routes), dtype=bool)
        samples = depth[self.camera.rows, self.camera.columns]
        self.nearby = np.count_nonzero((samples > 0.) & (samples <= 1.05)) >= 20
        visible = self.camera.visible(self.probes, depth, rot, offset).any(axis=2)
        covered = visible[:, 2] & (visible.sum(axis=1) >= 4)
        if not covered.any():
            return np.zeros(5, dtype=bool)

        points = self.camera.points_in_base(depth, rot, offset)
        x, y, z = points.T
        obstacles = points[(x > 0) & (x < 1.05) & (np.abs(y) < 1.)
                           & (z >= 0.035) & (z <= 0.36), :2]
        brake = 0.15 + speed * 0.65 + speed ** 2 / 0.30
        if brake >= 0.55:
            return np.zeros(5, dtype=bool)
        result = []
        for arc in self.routes:
            side = 4 if arc.curvature > 0 else 0
            observed = arc.curvature == 0 or (covered & visible[:, side]).any()
            result.append(observed and arc.clearance(obstacles) > brake)
        return np.array(result, dtype=bool)
