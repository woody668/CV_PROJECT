"""用扫描时刻的底盘反馈估计车头方向，雷达自身朝向单独保留。"""
from collections import deque
import math

MAX_DIRECTION_ERROR = math.radians(20)


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class ChassisHeading:
    def __init__(self, sensor_x=0.0, sensor_y=0.0, initial_head_yaw=0.0,
                 head_offset_x=0.0, head_offset_y=0.0):
        self.offset = None
        self.anchor = None
        self.lever = complex(sensor_x, sensor_y)
        self.initial_head_yaw = initial_head_yaw
        self.head_lever = complex(head_offset_x, head_offset_y)
        self.samples = deque(maxlen=64)
        self.observations = []

    def feedback(self, stamp, theta, linear, angular):
        position = 0j
        if self.samples:
            prev, angle, speed, _, position = self.samples[-1]
            if stamp <= prev:
                return
            v0 = speed * complex(math.cos(angle), math.sin(angle))
            v1 = linear * complex(math.cos(theta), math.sin(theta))
            position += (stamp - prev) * (v0 + v1) / 2
        self.samples.append((stamp, theta, linear, angular, position))

    def at(self, stamp):
        # PoseSpeed 没有采样时间戳，取 ROS 接收时刻。FAST-LIO 处理期间可能又收到了数帧反馈。
        history = tuple(self.samples)
        if not history or stamp < history[0][0]:
            return None
        if stamp >= history[-1][0]:
            return history[-1][1:]
        for i in range(len(history) - 1, 0, -1):
            t0, yaw0, v0, w0, p0 = history[i - 1]
            if t0 <= stamp:
                t1, yaw1, v1, w1, p1 = history[i]
                f = (stamp - t0) / (t1 - t0)
                return (wrap(yaw0 + f * wrap(yaw1 - yaw0)), v0 + f * (v1 - v0),
                        w0 + f * (w1 - w0), p0 + f * (p1 - p0))

    def sensor_position(self, x, y, yaw, relative):
        # ADEV 的静态外参定义在头朝正前的姿态。扣掉头部绕竖轴转动引起的平移。
        head = yaw + relative
        delta = complex(math.cos(head) - math.cos(yaw), math.sin(head) - math.sin(yaw))
        return complex(x, y) - self.head_lever * delta

    def update(self, pose, theta, position):
        x, y, lidar_yaw = pose
        self.observations.append((complex(x, y), lidar_yaw, theta, position))
        if self.offset is None:
            # sensor_mount 扣除了固定安装角；起始头部转角与底盘航向分开。
            self.offset = wrap(lidar_yaw - self.initial_head_yaw - theta)
        yaw = wrap(theta + self.offset)
        relative = wrap(lidar_yaw - yaw)
        # 先把雷达轨迹换算到车体旋转中心，再与底盘速度积分比较。
        sensor = self.sensor_position(x, y, yaw, relative)
        center = sensor - self.lever * complex(math.cos(yaw), math.sin(yaw))
        expected = position * complex(math.cos(self.offset), math.sin(self.offset))
        error = None
        if self.anchor is None:
            self.anchor = center, expected
        else:
            actual, predicted = center - self.anchor[0], expected - self.anchor[1]
            if max(abs(actual), abs(predicted)) >= 0.30:
                if min(abs(actual), abs(predicted)) < 0.05:
                    raise ValueError("雷达位移与底盘速度积分不一致")
                diff = actual * predicted.conjugate()
                error = math.atan2(diff.imag, diff.real)
                self.anchor = center, expected
        return yaw, relative, error

    def mount_report(self):
        """停车后复算安装关系。只作诊断，当前轮控制和障碍过滤均不使用拟合结果。"""
        import numpy as np

        rows = tuple(self.observations)
        report = {"samples": len(rows), "initial_head_deg": None, "head_offset_xy_m": None}
        if len(rows) < 5:
            return report

        # 水平面写成复数。L = C + A·P + B·exp(iθ) + H·exp(iψ)。
        # P 是底盘速度积分，θ 是底盘反馈角，ψ 是雷达朝向。C 吸收两幅地图的平移；
        # A 的相位给出地图间偏角，B 吸收底盘到转轴的偏移，H 是转轴到雷达的偏移。
        lidar, psi, theta, travel = (np.asarray(col) for col in zip(*rows))
        design = np.column_stack((travel, np.exp(1j * theta), np.exp(1j * psi)))
        design -= design.mean(axis=0)
        lidar -= lidar.mean()
        coeff = np.linalg.lstsq(design, lidar, rcond=1e-6)[0]
        report["fit_rms_m"] = round(float(np.sqrt(np.mean(abs(lidar - design @ coeff)**2))), 5)

        # 每项扣掉其余两项能解释的运动。整车转动和头部同步时，无法分辨两个杆臂。
        def independent_rms(column):
            feature = design[:, column]
            other = np.delete(design, column, axis=1)
            residual = feature - other @ np.linalg.lstsq(other, feature, rcond=1e-6)[0]
            return float(np.sqrt(np.mean(abs(residual)**2)))

        # 仅决定报告中哪些数值可辨识。直行能估方向；独立摆头才能估转轴偏移。
        if independent_rms(0) >= .10 and abs(coeff[0]) > 0:
            offset = math.atan2(coeff[0].imag, coeff[0].real)
            report["initial_head_deg"] = round(math.degrees(wrap(psi[0] - theta[0] - offset)), 2)
            report["distance_scale"] = round(float(abs(coeff[0])), 4)
        if independent_rms(2) >= .10:
            report["head_offset_xy_m"] = [round(float(x), 4) for x in (coeff[2].real, coeff[2].imag)]
        return report
