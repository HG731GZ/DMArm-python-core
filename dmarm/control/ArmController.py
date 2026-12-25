"""机械臂 MIT 重力补偿和 PV 预设位目标换算。"""

import numpy as np

from .Robot_UR import Robot_UR


def six_values(name, values):
    result = np.asarray(values, dtype=float)
    if result.shape != (6,) or not np.isfinite(result).all():
        raise ValueError(f"{name} 须按 J1～J6 填写六个有限值")
    return result


class ArmController:
    def __init__(self, home, gravity_gain, gravity_axes, *, arm_model):
        self.home = six_values("预设角", home)
        self.arm_model = arm_model
        self.gravity_gain = six_values("重力补偿倍率", gravity_gain)
        self.gravity_axes = six_values("重力补偿轴", gravity_axes)
        self.gravity_on = False

    def motor_home(self, motors):
        """按原 UR 主端的传动比把预设 DH 角换成电机目标角。"""
        return self.checked_motor_targets(self.home, motors)

    def checked_motor_targets(self, angles, motors):
        """将六轴 DH 目标角（rad）换算为电机角，并逐轴核对位置量程。"""
        targets = self.motor_targets(angles)
        for node, target in targets.items():
            if abs(target) > motors[node].max_position:
                raise ValueError(f"J{node} 目标超出电机位置量程")
        return targets

    @staticmethod
    def motor_targets(angles):
        return dict(enumerate(angles / Robot_UR.ratio, 1))

    def gravity_commands(self, feedback):
        angles = Robot_UR.motor2dh([f.position for f in feedback])
        return self.motor_gravity(angles)

    def motor_gravity(self, angles):
        """由六轴 DH 角（rad）计算应用补偿倍率和轴开关后的电机重力矩（N·m）。"""
        return self.arm_model.motor_gravity(angles) * self.gravity_gain * self.gravity_axes
