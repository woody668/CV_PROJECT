"""实机近场：原始点云检查周围障碍，固定回波只在地形分析输入中标记。"""
import json
import math
from pathlib import Path
import numpy as np


BODY_RADIUS = 0.36


class Proximity:
    def __init__(self):
        from scipy.spatial import cKDTree

        # 固定模板来自实机 20:53 录包：以雷达 IMU 为参考，2 cm 体素至少观测 8 次。
        data = json.loads(Path(__file__).with_name("mid360_returns.json").read_text())
        self.fixed = cKDTree(np.asarray(data["cells"]) * data["grid_m"])

    def match(self, samples, reference=None, shifted=None):
        distances = self.fixed.query(samples)[0]
        # 转头后离实际雷达较远的点，只能由车身固定坐标下的整簇匹配解释。
        if shifted is not None:
            distances[shifted] = np.inf
        if (reference is not None and len(samples) >= 50
                and np.count_nonzero(distances >= .03) >= 3):
            # 全帧取同一个姿态，不逐点搜索角度，也不把陌生点加入模板。
            corrected = self.fixed.query(reference)[0]
            if (np.percentile(corrected, 90) < .02
                    and np.count_nonzero(corrected >= .03) < np.count_nonzero(distances >= .03)):
                return corrected < np.where(shifted, .02, .03)
        return distances < .03

    def inspect(self, delta, rotation, basis, mount=None, yaw=None, shift=0j):
        # 近障覆盖实际雷达和头摆正时的两个圆。车身范围固定在底盘上，不随摆头平移。
        # 0.50 m 车身半对角线 + 0.20 m 安装偏移余量 + 0.15 m 低速停车余量。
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
        if np.count_nonzero(outside) >= 3:
            return keep, float(np.partition(raw_radius[outside], 2)[2])
        inner = near & ~outside
        if inner.any():
            reference = None
            if yaw is not None:
                c, s = math.cos(yaw), math.sin(yaw)
                body = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
                reference = xyz[inner] @ body @ mount
            keep[inner] = ~self.match(delta[inner] @ rotation, reference, raw_radius[inner] >= BODY_RADIUS)
        unknown = keep & near
        if np.count_nonzero(unknown) >= 3:
            return keep, float(np.partition(raw_radius[unknown], 2)[2])
        return keep, None
