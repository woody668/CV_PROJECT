"""Classify near-field returns by radius. Keep the template for historical regression."""
import json
import math
from pathlib import Path
import numpy as np


BODY_RADIUS = 0.36


class Proximity:
    def __init__(self):
        from scipy.spatial import cKDTree

        # Template from field 20:53 recordings in the LiDAR IMU frame, requiring 2 cm voxels with at least 8 hits.
        data = json.loads(Path(__file__).with_name("mid360_returns.json").read_text())
        self.fixed = cKDTree(np.asarray(data["cells"]) * data["grid_m"])

    def match(self, samples, reference=None, shifted=None):
        distances = self.fixed.query(samples)[0]
        # Distant returns after head motion need a cluster match in the chassis frame.
        if shifted is not None:
            distances[shifted] = np.inf
        if (reference is not None and len(samples) >= 50
                and np.count_nonzero(distances >= .03) >= 3):
            # Use one pose per frame and never learn unknown returns as part of the body.
            corrected = self.fixed.query(reference)[0]
            if (np.percentile(corrected, 90) < .02
                    and np.count_nonzero(corrected >= .03) < np.count_nonzero(distances >= .03)):
                return corrected < np.where(shifted, .02, .03)
        return distances < .03

    def inspect(self, delta, rotation, basis, mount=None, yaw=None, shift=0j):
        """Filter returns from the vehicle footprint before obstacle detection.

        The lidar is mounted on the rotating head, so self-returns change with
        head angle. Points inside the vehicle footprint are removed directly
        instead of being classified by a fixed-return template.
        """
        xyz = delta @ basis.T
        raw_radius = np.hypot(xyz[:, 0], xyz[:, 1])
        radius = raw_radius
        if shift:
            xyz[:, 0] += shift.real
            xyz[:, 1] += shift.imag
            radius = np.hypot(xyz[:, 0], xyz[:, 1])
        near = (np.minimum(raw_radius, radius) < .85) & (xyz[:, 2] > -1.50) & (xyz[:, 2] < .35)
        outside = near & (radius >= BODY_RADIUS)
        keep = np.ones(len(delta), dtype=bool)
        # The footprint filter can also suppress genuine objects close to the chassis.
        keep[near & ~outside] = False
        if np.count_nonzero(outside) >= 3:
            return keep, float(np.partition(raw_radius[outside], 2)[2])
        return keep, None
