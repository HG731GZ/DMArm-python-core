"""机械臂 MIT 重力补偿和 PV 预设位目标换算。"""

import numpy as np

from .Robot_UR import Robot_UR


def six_values(name, values):
    result = np.asarray(values, dtype=float)
    if result.shape != (6,) or not np.isfinite(result).all():
        raise ValueError(f"{name} 须按 J1～J6 填写六个有限值")
    return result


class ArmController:
    def __init__(self, home, gravity_gain, gravity_axes, *, arm_models):
        self.home = six_values("预设角", home)
        self.arm_models = arm_models
        self.gravity_gain = six_values("重力补偿倍率", gravity_gain)
        self.gravity_axes = six_values("重力补偿轴", gravity_axes)
        self.gravity_on = False

    def motor_home(self, motors):
        """按原 UR 主端的传动比把预设 DH 角换成电机目标角。"""
        targets = self.motor_targets(self.home)
        for node, target in targets.items():
            if abs(target) > motors[node].max_position:
                raise ValueError(f"J{node} 目标超出电机位置量程")
        return targets

    @staticmethod
    def motor_targets(angles):
        return dict(enumerate(angles / Robot_UR.ratio, 1))

    def gravity_commands(self, feedback, pendant_connected):
        angles = Robot_UR.motor2dh([f.position for f in feedback])
        return self.arm_models.motor_gravity(angles, pendant_connected) * self.gravity_gain * self.gravity_axes
